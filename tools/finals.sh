#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
export PATH="$ROOT/.bin:$HOME/edgeai_hzc333/bin:$HOME/.pixi/bin:$PATH"
unset CONDA_OVERRIDE_CUDA || true

TEAM_ID="${TEAM_ID:-Team4}"
TEAM_DOMAIN="${TEAM_DOMAIN:-42}"
ARENA_FILE="${ARENA_FILE:-arenas/final_arena.yaml}"
PARKED_ROBOTS="${PARKED_ROBOTS:-robot_3,robot_4}"
RECOVERY_DIR="/root/competition_recovery/${TEAM_ID}/stage_2"
SUB_DIR="/root/competition_submissions/${TEAM_ID}"

_run_ros() {
  TEAM_DOMAIN="$TEAM_DOMAIN" pixi run --frozen bash -c '
    set -euo pipefail
    if [ -f ros_env.sh ]; then
      set +u
      source ros_env.sh
      set -u
    else
      set +u
      source install/setup.bash
      set -u
      export ROS_DOMAIN_ID="${TEAM_DOMAIN:-42}"
      export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
      export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
      iface="$(ip route show default | awk '\''{for (i=1; i<NF; i++) if ($i=="dev") {print $(i+1); exit}}'\'')"
      if [ -n "$iface" ]; then
        export CYCLONEDDS_URI="file://$PWD/config/real_robot/cyclonedds_team.xml,<CycloneDDS><Domain><General><Interfaces><NetworkInterface name=\"$iface\"/></Interfaces></General></Domain></CycloneDDS>"
      else
        export CYCLONEDDS_URI="file://$PWD/config/real_robot/cyclonedds_team.xml"
      fi
      export ROS_LOG_DIR="$PWD/log/ros"
      mkdir -p "$ROS_LOG_DIR"
    fi
    exec "$@"
  ' _ "$@"
}

_run_py() {
  pixi run --frozen python3 "$@"
}

_get_run_id() {
  if [ -n "${RUN_ID:-}" ]; then
    echo "$RUN_ID"
    return 0
  fi
  if [ -f "runs/active_run.txt" ]; then
    local rid
    rid="$(tr -d ' \t\r\n' < runs/active_run.txt)"
    if [ -n "$rid" ]; then
      echo "$rid"
      return 0
    fi
  fi
  echo "ERROR: RUN_ID not set and runs/active_run.txt not found." >&2
  echo "Start edge first: ./tools/finals.sh edge" >&2
  exit 1
}

_status_phase() {
  local rid="$1"
  _run_ros python3 tools/competition_operator.py --run-id "$rid" status \
    | python3 -c 'import json,sys; print(json.load(sys.stdin)["phase"])'
}

_usage() {
  cat <<EOF
=== Team4 Finals Cheat Sheet (TEAM_ID=${TEAM_ID}, PARKED=${PARKED_ROBOTS:-none}) ===
Deploy (fresh git clone on Edge & each robot):
  ./tools/finals.sh install            # pixi install --frozen + pixi run --frozen build

Pre-match:
  ./tools/finals.sh llm                # Start the local LLM on the Edge GPU in the background
  ./tools/finals.sh llm-stop           # Stop it (after the match, or to restart)
  ./tools/finals.sh check              # Check Edge submission folder R/W + LLM /health
  ./tools/finals.sh edge [RUN_ID]      # Start Edge container (prints RUN_ID)
  ./tools/finals.sh robot <1|2|3|4> <RUN_ID>
                                       # Start robot_1..4 (Dopey=1,Bashful=2,Grumpy=3,Happy=4)
  ./tools/finals.sh status             # Show current phase & estop status
  Tip: If a robot is offline (e.g. Dopey), run with PARKED_ROBOTS=robot_4 (or "" for 2 bots).

Stage 1 (6 min):
  ./tools/finals.sh s1-start           # Start exploration
  ./tools/finals.sh s1-end             # Handover (if running) + finalize + export stage_1

Recovery (ONLY if Stage 1 failed/incomplete & approved by organizer):
  ./tools/finals.sh recover [Jingwei]  # Load reference map.yaml + targets.csv

Stage 2 (8 min):
  ./tools/finals.sh s2-start           # Start autonomous rescue (task2a)
  ./tools/finals.sh s2-end             # Freeze (if running) + export stage_2

Stage 3 (8 min):
  ./tools/finals.sh s3-start           # Start LLM rescue (task2b)
  ./tools/finals.sh watch              # Echo /edge/mission_intake in another terminal
  ./tools/finals.sh say "<instruction>"# Submit verbatim English instruction safely
  ./tools/finals.sh s3-end             # Finish + export stage_3

Emergency / Fallback:
  ./tools/finals.sh stop               # Trigger ESTOP immediately
  ./tools/finals.sh force-export <1|2|3>
                                       # Offline export (--no-call) even if partial/crashed
EOF
}

cmd="${1:-help}"
if [ "$#" -gt 0 ]; then
  shift
fi

case "$cmd" in
  install)
    if [ -n "${PIXI_CACHE_DIR:-}" ]; then
      cache_dir="$PIXI_CACHE_DIR"
    elif [ -d "$HOME/edgeai_hzc333/cache/pkgs" ]; then
      cache_dir="$HOME/edgeai_hzc333/cache"
    else
      cache_dir="${ROOT}/.pixi-cache"
      mkdir -p "$cache_dir"
    fi
    echo "Installing frozen Pixi environment (PIXI_CACHE_DIR=${cache_dir})..."
    PIXI_CACHE_DIR="$cache_dir" RATTLER_CACHE_DIR="$cache_dir" pixi install --frozen
    echo "Building ROS 2 workspace..."
    pixi run --frozen build
    ;;

  llm)
    # Starts the model in the background (it keeps running after SSH closes)
    # and waits until it answers; the log is log/llm.log.
    if curl -fsS --max-time 2 http://127.0.0.1:18085/health >/dev/null 2>&1; then
      echo "LLM already running: OK"
      exit 0
    fi
    mkdir -p "$ROOT/log"
    nohup "$ROOT/tools/finals.sh" llm-fg > "$ROOT/log/llm.log" 2>&1 &
    echo "Starting LLM (checks and loads 9 GB, about 1-3 minutes)..."
    for _ in $(seq 1 120); do
      sleep 3
      if curl -fsS --max-time 2 http://127.0.0.1:18085/health >/dev/null 2>&1; then
        echo "LLM ready: OK"
        exit 0
      fi
      if ! kill -0 $! 2>/dev/null; then break; fi
    done
    echo "ERROR: LLM did not start. Last lines of log/llm.log:" >&2
    tail -n 20 "$ROOT/log/llm.log" >&2
    exit 1
    ;;

  llm-stop)
    pkill -f 'llama-server -m .*--port 18085' && echo "LLM stopped" || echo "LLM was not running"
    ;;

  llm-fg)
    # Our weights and CUDA llama-server on the Edge (L4) container live in the
    # deploy tree below; env vars override it.
    deploy="$HOME/edgeai_hzc333/r1_probe_06a"
    model_dir="${EDGEAI_MODEL_DIR:-}"
    if [ -z "$model_dir" ]; then
      for d in "$deploy/models" "$HOME/edgeai_models"; do
        if [ -f "$d/Qwen3-14B-Q4_K_M.gguf" ]; then model_dir="$d"; break; fi
      done
    fi
    server="${EDGEAI_LLAMA_SERVER:-}"
    if [ -z "$server" ]; then
      for s in "$deploy/build-cuda/bin/llama-server" "$HOME/llama.cpp-a7a98e0/build/bin/llama-server"; do
        if [ -x "$s" ]; then server="$s"; break; fi
      done
    fi
    if [ -z "$model_dir" ] || [ -z "$server" ]; then
      echo "ERROR: model weights or llama-server not found; set EDGEAI_MODEL_DIR / EDGEAI_LLAMA_SERVER" >&2
      exit 1
    fi
    # The CUDA build links against the libraries of the pixi env it was built in.
    lib="$(dirname "$server")/../../.pixi/envs/default/lib"
    echo "Model dir   : $model_dir"
    echo "llama-server: $server"
    _run_ros env EDGEAI_MODEL_DIR="$model_dir" EDGEAI_LLAMA_SERVER="$server" \
      EDGEAI_MODEL="${EDGEAI_MODEL:-E}" EDGEAI_N_GPU_LAYERS="${EDGEAI_N_GPU_LAYERS:-99}" \
      LD_LIBRARY_PATH="$lib" python3 -m edgeai_mission_interpreter.model_server
    ;;

  check)
    echo "Checking submission permissions for ${TEAM_ID}..."
    _run_ros python3 tools/competition_operator.py check-submission-dir --team "$TEAM_ID"
    echo "Checking LLM endpoint http://127.0.0.1:18085/health ..."
    if curl -fsS --max-time 2 http://127.0.0.1:18085/health; then
      echo ""
      echo "LLM health: OK"
    else
      echo ""
      echo "WARNING: LLM /health unreachable right now (needed before Stage 3)." >&2
    fi
    ;;

  edge)
    rid="${1:-run-$(date -u +%Y%m%dT%H%M%SZ)-$(head -c4 /dev/urandom | od -An -tx1 | tr -d ' \n')}"
    echo "============================================================"
    echo "  TEAM_ID      : $TEAM_ID"
    echo "  PARKED_ROBOTS: ${PARKED_ROBOTS:-none}"
    echo "  RUN_ID       : $rid"
    echo "  Robots       : ./tools/finals.sh robot <1|2|3|4> $rid"
    echo "============================================================"
    extra_args=()
    if [ -n "$PARKED_ROBOTS" ]; then
      extra_args+=("parked_robots:=${PARKED_ROBOTS}")
    fi
    _run_ros ros2 launch edgeai_system_manager task1.launch.py \
      simulation:=false side:=edge "run_id:=${rid}" \
      scenario:=midterm rescue:=frozen "${extra_args[@]}" \
      "arena_file:=${ARENA_FILE}" record_bag:=false
    ;;

  robot)
    if [ "$#" -lt 2 ]; then
      echo "Usage: ./tools/finals.sh robot <1|2|3|4> <RUN_ID>" >&2
      exit 2
    fi
    n="$1"
    rid="$2"
    case "$n" in
      1|2|3|4) robot_id="robot_${n}" ;;
      robot_1|robot_2|robot_3|robot_4) robot_id="$n" ;;
      *) echo "Invalid robot number: $n (expected 1..4)" >&2; exit 2 ;;
    esac
    extra_args=()
    if [ -n "$PARKED_ROBOTS" ]; then
      extra_args+=("parked_robots:=${PARKED_ROBOTS}")
    fi
    _run_ros ros2 launch edgeai_system_manager task1.launch.py \
      simulation:=false side:=robots "robot:=${robot_id}" hardware:=organizer \
      "run_id:=${rid}" scenario:=midterm rescue:=frozen "${extra_args[@]}" \
      "arena_file:=${ARENA_FILE}"
    ;;

  status)
    rid="$(_get_run_id)"
    _run_ros python3 tools/competition_operator.py --run-id "$rid" status
    ;;

  s1-start)
    rid="$(_get_run_id)"
    _run_ros python3 tools/competition_operator.py --run-id "$rid" start
    ;;

  s1-end)
    rid="$(_get_run_id)"
    phase="$(_status_phase "$rid" || true)"
    if [ "$phase" = "1" ]; then
      echo "Phase is 1 (explorers still active); sending handover..."
      _run_ros python3 tools/competition_operator.py --run-id "$rid" handover
    fi
    echo "Waiting for frozen snapshots & running finalize..."
    _run_ros python3 tools/competition_operator.py --run-id "$rid" finalize
    echo "Exporting Stage 1 to ${SUB_DIR}/stage_1/ ..."
    _run_ros python3 tools/competition_operator.py --run-id "$rid" \
      export --stage 1 --team "$TEAM_ID" --replace
    ls -lh "${SUB_DIR}/stage_1/"
    ;;

  recover)
    rid="$(_get_run_id)"
    approved_by="${1:-Jingwei}"
    _run_ros python3 tools/competition_operator.py --run-id "$rid" \
      recover-map --map "${RECOVERY_DIR}/map.yaml" --approved-by "$approved_by"
    _run_ros python3 tools/competition_operator.py --run-id "$rid" \
      recover-targets --table "${RECOVERY_DIR}/targets.csv" --approved-by "$approved_by"
    ;;

  s2-start)
    rid="$(_get_run_id)"
    _run_ros python3 tools/competition_operator.py --run-id "$rid" task2a
    ;;

  s2-end)
    rid="$(_get_run_id)"
    phase="$(_status_phase "$rid" || true)"
    if [ "$phase" = "3" ]; then
      echo "Phase is 3 (rescue still active); sending freeze..."
      _run_ros python3 tools/competition_operator.py --run-id "$rid" freeze
    fi
    echo "Exporting Stage 2 to ${SUB_DIR}/stage_2/ ..."
    _run_ros python3 tools/competition_operator.py --run-id "$rid" \
      export --stage 2 --team "$TEAM_ID" --replace
    ls -lh "${SUB_DIR}/stage_2/"
    ;;

  s3-start)
    rid="$(_get_run_id)"
    _run_ros python3 tools/competition_operator.py --run-id "$rid" task2b
    ;;

  watch)
    _run_ros ros2 topic echo /edge/mission_intake
    ;;

  say)
    if [ "$#" -lt 1 ]; then
      echo "Usage: ./tools/finals.sh say \"<English instruction>\"" >&2
      exit 2
    fi
    rid="$(_get_run_id)"
    instruction="$*"
    _run_ros env EDGEAI_SUBMIT_RUN_ID="$rid" EDGEAI_SUBMIT_TEXT="$instruction" python3 - <<'PY'
import json
import os
import rclpy
from rclpy.node import Node
from edgeai_robot_interfaces.srv import SubmitMission

rclpy.init()
node = Node("finals_submit_mission")
client = node.create_client(SubmitMission, "/edge/submit_mission")
if not client.wait_for_service(timeout_sec=5.0):
    node.destroy_node()
    rclpy.try_shutdown()
    raise SystemExit("ERROR: /edge/submit_mission service unavailable")

req = SubmitMission.Request()
req.run_id = os.environ["EDGEAI_SUBMIT_RUN_ID"]
req.original_instruction = os.environ["EDGEAI_SUBMIT_TEXT"]
future = client.call_async(req)
rclpy.spin_until_future_complete(node, future, timeout_sec=75.0)
resp = future.result()
node.destroy_node()
rclpy.try_shutdown()
if resp is None:
    raise SystemExit("ERROR: /edge/submit_mission timed out")
out = {
    "accepted": bool(resp.accepted),
    "mission_id": getattr(resp, "mission_id", ""),
    "message": getattr(resp, "message", ""),
}
print(json.dumps(out, ensure_ascii=False))
if not resp.accepted:
    raise SystemExit(1)
PY
    ;;

  s3-end)
    rid="$(_get_run_id)"
    phase="$(_status_phase "$rid" || true)"
    if [ "$phase" != "6" ]; then
      _run_ros python3 tools/competition_operator.py --run-id "$rid" finish
    fi
    echo "Exporting Stage 3 to ${SUB_DIR}/stage_3/ ..."
    _run_ros python3 tools/competition_operator.py --run-id "$rid" \
      export --stage 3 --team "$TEAM_ID" --replace
    ls -lh "${SUB_DIR}/stage_3/"
    ;;

  stop)
    rid="$(_get_run_id)"
    _run_ros python3 tools/competition_operator.py --run-id "$rid" estop
    ;;

  force-export)
    if [ "$#" -lt 1 ]; then
      echo "Usage: ./tools/finals.sh force-export <1|2|3>" >&2
      exit 2
    fi
    rid="$(_get_run_id)"
    stage="$1"
    _run_ros python3 tools/competition_operator.py --run-id "$rid" \
      export --stage "$stage" --team "$TEAM_ID" --no-call --replace
    ls -lh "${SUB_DIR}/stage_${stage}/"
    ;;

  help|-h|--help)
    _usage
    ;;

  *)
    echo "Unknown command: $cmd" >&2
    _usage >&2
    exit 2
    ;;
esac
