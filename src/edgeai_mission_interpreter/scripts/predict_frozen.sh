#!/usr/bin/env bash
# Frozen scoring entry point (card 05b, prompt en-v5 since card 05d, mode model_veto since 10a). Starts a fresh server for
# each case file. Model and GPU layers come from EDGEAI_MODEL / EDGEAI_N_GPU_LAYERS (default C, the
# 14B, with 0 GPU layers: set EDGEAI_N_GPU_LAYERS=99 on the GPU, or EDGEAI_MODEL=B for the 7B on a
# CPU); everything else is fixed here.
set -euo pipefail
flags=()
if [[ ${1:-} == --scoring-window ]]; then
    flags+=(--scoring-window)
    shift
fi
if [[ $# != 2 ]]; then
    echo "usage: $0 [--scoring-window] CASES.yaml OUTPUT.jsonl" >&2
    exit 2
fi
cases=$(realpath -e -- "$1")
output=$(realpath -ms -- "$2")
if [[ -e $output || -L $output ]]; then
    echo "output exists; choose a new path" >&2
    exit 2
fi
pkg=$(cd -- "$(dirname -- "$0")/.." && pwd)
export EDGEAI_MODEL=${EDGEAI_MODEL:-C} EDGEAI_N_GPU_LAYERS=${EDGEAI_N_GPU_LAYERS:-0}
export EDGEAI_MODEL_MODE=model_veto EDGEAI_PROMPT_VERSION=en-v5
export EDGEAI_MODEL_THREADS=8 EDGEAI_CACHE_PROMPT=true PYTHONDONTWRITEBYTECODE=1
export no_proxy=127.0.0.1,localhost NO_PROXY=127.0.0.1,localhost
export EDGEAI_MODEL_DIR=${EDGEAI_MODEL_DIR:-$HOME/Downloads/edgeai-05a}
export EDGEAI_LLAMA_SERVER=${EDGEAI_LLAMA_SERVER:-$HOME/edgeai_llm_models/build/bin/llama-server}
python_bin=${EDGEAI_PYTHON:-$HOME/edgeai_robot_ws/.pixi/envs/default/bin/python}

exec unshare --user --map-root-user --net bash -s -- "$pkg" "$python_bin" "$cases" "$output" "${flags[@]}" <<'OFFLINE'
set -euo pipefail
cd -- "$1"
py=$2 cases=$3 output=$4
shift 4
ip link set lo up
ip -br address
umask 077
mkdir -p -- "$(dirname -- "$output")"
work=$(mktemp -d -- "$(dirname -- "$output")/.card05b.XXXXXXXX")
server=
cleanup() {
    if [[ -n $server ]]; then
        kill "$server" 2>/dev/null || true
        wait "$server" 2>/dev/null || true
    fi
    rm -rf -- "$work"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
"$py" -m edgeai_mission_interpreter.model_server >"$work/server.log" 2>&1 &
server=$!
for ((attempt=0; ; attempt++)); do
    if ! kill -0 "$server" 2>/dev/null; then
        cat "$work/server.log" >&2
        exit 1
    fi
    if curl --noproxy '*' -fs --max-time 1 http://127.0.0.1:18085/health >/dev/null; then
        break
    fi
    if (( attempt >= 299 )); then
        echo "local model server did not become ready" >&2
        exit 1
    fi
    sleep 1
done
head -n 2 "$work/server.log"
"$py" scripts/predict_cases.py "$cases" "$work/predictions.jsonl" --mode model_veto "$@" >"$work/progress.log"
kill -0 "$server"
ln -T -- "$work/predictions.jsonl" "$output"
ln -T -- "$work/predictions.jsonl.meta.json" "$output.meta.json"
echo "predictions: $(wc -l < "$output")"
OFFLINE
