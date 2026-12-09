# 实机测试日操作单（12 月 12 日、13 日）

两天各一个 4 小时时段，在组织方的 3 m × 3 m 测试场地上用共用机器人。这份操作单按时间排好每一步的命令和通过标准；背景和参数说明见 `real_robot_deploy.md`（部署）和 `real_robot_checklist.md`（要测量和决定的事项）。登录账号、密码、边缘节点和 L4 的地址都按组织方的说明现场输入，**不写进仓库**。

- **12 日（第一天）**：装好环境，单台车从接入到单车 Task 1 全部打通，录一份 SLAM 输入包。
- **13 日（第二天）**：多车整套联调（Task 1、交接、Task 2A），Stage 3 接真模型，导出三个阶段的提交包。

每一步通过了再做下一步。时间是估计值，某一步卡住超过计划时间的一倍，就记下现象、跳到下一项能独立做的步骤，留到第二天或回来离线查。

## 0. 出发前（11 日之前）

问组织方（邮件或现场群）：

- 车上的 `~/edgeai_robot_ws`（本仓库的克隆和约 6 GB 的 Pixi 环境）能不能在 12 日和 13 日之间保留；车上磁盘还剩多少。
- 车的 CPU 架构（本仓库的环境只有 `linux-64`）；我们的时段能用几台车、哪几台。
- 组织方的速度适配器在 `/cmd_vel` 停发后会不会自己停车。

笔记本（边缘侧）：

- [ ] `git pull` 到 final/main 最新，`pixi run build`、`pixi run test` 通过。
- [ ] 能开带网络共享的 Wi-Fi 热点；热点连上后笔记本自己还能上网（车上 `pixi install` 要下载）。
- [ ] 用密钥能 SSH 到 L4 容器；和负责模型的队员约好 13 日时段内 L4 上的 Qwen3-14B 服务（第 3 节）。
- [ ] 本操作单、`real_robot_deploy.md`、`real_robot_checklist.md` 能离线打开。

带去现场：卷尺、量角器或手机水平仪（量相机位置和俯仰角）、胶带（标起点和 2 m 直线）、记录本。物理急停或能马上抬起车的人手。

## 1. 每个终端的环境（两天都一样）

笔记本和每台车上，本仓库的每个终端先执行（团队域 42，不能是 0、2、3、5）：

```bash
cd ~/edgeai_robot_ws && pixi shell
source install/setup.bash
export ROS_DOMAIN_ID=42 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
export CYCLONEDDS_URI=file://$HOME/edgeai_robot_ws/config/real_robot/cyclonedds_team.xml
```

车号对照（`config/real_robot/robots.yaml`）：robot_1 Grumpy（域 5）、robot_2 Bashful（0）、robot_3 Dopey（3）、robot_4 Happy（2）。组织方的硬件栈（R1 终端）由组织方或按他们的指南启动，我们不改它。

结束或重启前：各终端 Ctrl+C，`pgrep -af edgeai_robot_ws` 没有输出再继续；有残留就按 PID 停掉（特别是 `slam_runner`、`slam_toolbox`）。不用 `killall python`、`pkill ros2`，不碰组织方的 R1、R2 进程。

## 2. 第一天（12 日）：单车打通

### 2.1 装环境（0:00–0:45，两台车同时装）

在每台要用的车上：

```bash
uname -m                     # 必须是 x86_64
df -h ~                      # 至少留 10 GB
git clone https://github.com/hzc333/edgeai_robot_ws_final.git ~/edgeai_robot_ws
cd ~/edgeai_robot_ws && pixi install && pixi run build
```

通过：`build` 13 个包都完成。装不上（架构不对、下载太慢、磁盘不够）时用 `real_robot_deploy.md` 第 4 节末尾的备用方案：桥和软件栈都在笔记本上跑，每台车一个终端，只适合一两台车、短时间测试。

等下载的时候，在笔记本上开好第 1 节的终端，确认笔记本 `ros2 topic list` 能用。

### 2.2 接入一台车（0:45–1:15，robot_1）

车上终端 A：

```bash
ros2 launch edgeai_robot_bringup real_robot.launch.py robot_id:=robot_1
```

车上终端 B：

```bash
python tools/robot_preflight.py --robot robot_1
```

通过：

- 桥对 `/odom`、`/lidar/scan`、图像都打出 `receiving`，没有 5 s 收不到的警告；
- preflight 全部通过（车静止）；
- 笔记本上 `ros2 topic hz /robot_1/odom` 有数据（团队域跨机器能通；不通时按 `cyclonedds_team.xml` 里的注释加 `Peers`，地址不提交）。

把桥日志里组织方的静态 TF 抄下来，和 URDF 对：LiDAR、相机的位置，`base_link` 是否在两轮轴中点。差得多就记下，2.4 节量相机时一起处理。

### 2.3 低速手动开车和停车（1:15–1:45）

车放在空地上，有人守着。终端 A 的桥继续运行，车上终端 C 启动只有看门狗和 `robot_agent` 的软件栈（不启动 Nav2，开发模式，不需要边缘节点）：

```bash
ros2 launch edgeai_robot_bringup robot_stack.launch.py robot_id:=robot_1 use_sim_time:=false \
  nav_mode:=none run_mode:=development require_competition_state:=false \
  max_linear_cap_mps:=0.1 max_angular_cap_radps:=0.3
```

终端 B 手动发速度（Ctrl+C 停发后看门狗 0.5 s 内发零速）：

```bash
ros2 topic pub -r 10 /robot_1/cmd_vel_manual geometry_msgs/msg/Twist '{linear: {x: 0.05}}'
ros2 topic pub -r 10 /robot_1/cmd_vel_manual geometry_msgs/msg/Twist '{angular: {z: 0.3}}'
```

通过：

- 前进是车头方向，`angular.z` 正值是逆时针（从上往下看）；`/robot_1/odom` 的方向和实际一致；
- 发 0.2 m/s 时看门狗限到 0.1 m/s；
- **停车测试**：一边发速度，一边在终端 C 按 Ctrl+C 停掉看门狗，车要停；再重新起看门狗，发速度时停掉终端 A 的桥，车也要停。车不停就立刻抬车或按急停，记下来告诉组织方，后面所有运动都保持低速限速。

顺便开一段 2 m 直线、原地转一圈，记下 `/robot_1/odom` 和实际的偏差（组织方的轮径、轮距是名义值）。

### 2.4 相机和标记（1:45–2:15）

1. 量相机安装位置（从 `base_footprint`，即两轮轴中点的地面投影，量到相机）和俯仰角，写进 `config/real_robot/robot_1_camera.yaml`：

   ```yaml
   camera_x: 0.090
   camera_y: 0.0175
   camera_z: 0.105
   camera_pitch: 0.0
   ```

   重启终端 A 的桥，重新跑 preflight。
2. 把一个标记放在 0.5–2 m 处，认字典和 ID：

   ```bash
   python tools/marker_probe.py --robot robot_1 --marker-size 0.16
   ```

   通过：字典是 `DICT_4X4_50`，ID 和组织方的表一致（1–10 = S1、C1、S2、S3、S4、C2、C3、S5、S6、C4）。不一致就改 `config/arenas/test_arena.yaml`。
3. 用 `detector:=true` 重启终端 A，在 1 m 和 2 m 处各看一个标记，量一下标记的实际位置，和检测输出比较。

### 2.5 录 SLAM 输入包（2:15–2:45）

终端 A 的桥和终端 C 的看门狗继续运行（不要启动 SLAM 或 AMCL）。笔记本上录包（激光和里程计走 Wi-Fi，录一台车没问题）：

```bash
ros2 bag record --storage mcap -o runs/robot1-slam-input-1212 \
  /robot_1/scan /robot_1/odom /tf /tf_static
```

用 `cmd_vel_manual` 低速沿场地绕两圈，经过每个标记附近，回到起点。录完 `ros2 bag info` 核对四个话题都有消息。这份包之后在笔记本上离线反复建图调参（`src/edgeai_exploration/README.md` 的「录包和离线建图」）。

### 2.6 单车整套 Task 1（2:45–3:40）

摆车：robot_1 放在起点 `midterm_robot_1`（场地坐标 (0.5, 0.5)，原点在场地左下角，车头朝 +y）。场地的起始区不同时，先改 `config/arenas/test_arena.yaml` 里的 `localization.start_poses`，所有机器用同一份文件。

停掉第 2.2–2.5 节的终端（整套启动会自己起桥和软件栈）。所有机器用同一个 `run_id`：

```bash
run_id=run-$(date -u +%Y%m%dT%H%M%SZ)-$(openssl rand -hex 4); echo $run_id
```

笔记本（边缘侧）：

```bash
EDGEAI_MODEL_MODE=stacked ros2 launch edgeai_system_manager task1.launch.py simulation:=false side:=edge \
  scenario:=midterm rescue:=frozen run_id:=$run_id run_mode:=development \
  arena_file:=arenas/test_arena.yaml
```

robot_1（`run_id` 抄笔记本上的值）：

```bash
ros2 launch edgeai_system_manager task1.launch.py simulation:=false side:=robots robot:=robot_1 \
  scenario:=midterm rescue:=frozen run_id:=$run_id run_mode:=development \
  arena_file:=arenas/test_arena.yaml max_linear_cap_mps:=0.1 max_angular_cap_radps:=0.3
```

笔记本另一个终端推进阶段：

```bash
python tools/competition_operator.py status --run-id $run_id
python tools/competition_operator.py start --run-id $run_id
```

通过：

- SLAM 地图出来，墙是直的；
- 探索自己选点走，碰撞监视器在障碍前停车；
- 看到的标记变成目标；系统进入 HANDOVER 后 `finalize`，再 `export --stage 1`，生成 `map.pgm`、`targets.csv`、`robots.csv`：

```bash
python tools/competition_operator.py finalize --run-id $run_id
python tools/competition_operator.py export --stage 1 --run-id $run_id
```

时间不够跑完 6 分钟就用 `handover` 提前结束探索，重点看建图、探索和检测有没有工作。

### 2.7 收尾（3:40–4:00）

- 相机文件、`test_arena.yaml` 的改动在笔记本上提交（推送前确认）；
- 把车上的 `runs/<run_id>/`（检测记录）拷回笔记本：`scp -r <车>:edgeai_robot_ws/runs/<run_id> runs/`；
- 记下：odom 偏差、停车测试结果、TF 差异、检测距离、SLAM 问题，晚上据此改 `nav2_real.yaml` 和 SLAM 参数，并用录包离线验证；
- 第 1 节的方法停掉所有进程，车停稳后交还。

## 3. 第二天（13 日）：多车联调和 Stage 3

开始前（前一天晚上）：前一天的改动已推到 final/main，每台车上 `git pull && pixi run build`；L4 上的 Qwen3-14B 服务时段已约好。

### 3.1 所有车接入（0:00–0:30）

每台车照 2.2 节起桥和 preflight（`robot_id` 换成该车），没量过相机的车照 2.4 节量好写文件。照 2.3 节在低速下做一次停车测试。

### 3.2 双车 Task 1、交接、Task 2A（0:30–2:00）

robot_1、robot_2 摆在 `midterm_robot_1`、`midterm_robot_2`；有第 3、4 台车时摆在 `start_robot_3`、`start_robot_4`（(1.9, 0.5)、(2.6, 0.5)），两条启动命令都加 `parked_robots:=robot_3,robot_4`。

照 2.6 节启动边缘侧和每台车（每台车一个 `side:=robots robot:=robot_N`，都加同样的 `arena_file` 和 `run_id`；前一两次保留限速，正常后去掉或调到 0.2 m/s）。阶段命令依次：

```bash
python tools/competition_operator.py start --run-id $run_id
# 等 status 显示 HANDOVER（探索到时或完成；要提前结束用 handover）
python tools/competition_operator.py finalize --run-id $run_id
python tools/competition_operator.py export --stage 1 --run-id $run_id
python tools/competition_operator.py task2a --run-id $run_id
# 目标都完成后自动进入 FROZEN；到时间还没完成就用 freeze
python tools/competition_operator.py export --stage 2 --run-id $run_id
```

通过：

- 交接后每台车在冻结地图上定位收敛（AMCL）；
- Task 2A 每个 S 目标一台车、C 目标两台车停进救援区并停留 10 s；
- 车之间不相撞，被挡住的车会让路或重试；
- Stage 1、Stage 2 提交包都生成。

### 3.3 Stage 3：接 L4 上的模型（2:00–3:00）

L4 上由负责模型的队员启动 llama-server（`src/edgeai_mission_interpreter/README.md` 的「本地模型」，默认模型 E，日志 `sha256 ok for 1 file(s)`、`offloaded` 全部层）。笔记本开隧道，把本机 18085 端口（解释器固定连 `http://127.0.0.1:18085`）接到 L4 上的服务端口：

```bash
ssh -N -o ServerAliveInterval=15 -L 18085:127.0.0.1:<L4 上的端口> <L4 的登录>
curl -s http://127.0.0.1:18085/health     # 另开终端，返回 ok
```

这次边缘侧启动**不设** `EDGEAI_MODEL_MODE`（默认 `model_veto`，每条指令先交模型）。Task 2A 冻结后：

```bash
python tools/competition_operator.py task2b --run-id $run_id
```

逐条提交指令，等上一条的车动起来或停下再发下一条：

```bash
ros2 service call /edge/submit_mission edgeai_robot_interfaces/srv/SubmitMission \
  "{run_id: '$run_id', original_instruction: 'Send Grumpy to rescue target S2.'}"
```

建议的指令（场地上要有对应的目标）：

| 指令 | 预期 |
|---|---|
| Additional assistance is required at target S1. Send an available robot to assist with the rescue operation. | S1 增加一台车 |
| A new victim has been reported at coordinates (1.5, 1.5). Send robot_2 to rescue the victim. | 建虚拟目标 (1.5, 1.5)，robot_2 去 |
| Two robots are now required for the victim at (1.5, 1.5). | 再派一台到 (1.5, 1.5) |
| A new victim has been reported one meter east of target S1. Send an available robot to rescue the victim. | 虚拟目标在 S1 的 +x 方向 1 m；**核对场地上的「东」是不是 +x** |
| Send Grumpy to rescue target S2. | 只派 robot_1 |
| Send an available robot to target C9. | 拒绝，车不动 |

每条看 `/edge/mission_intake` 的结果（`ros2 topic echo /edge/mission_intake`）：outcome 3 是接受，1 是拒绝，从提交到结果的秒数记下来。全部发完：

```bash
python tools/competition_operator.py finish --run-id $run_id
python tools/competition_operator.py export --stage 3 --run-id $run_id
```

通过：每条指令的结果和预期一致，单条 4–6 s 左右；Stage 3 提交包里有 `instructions.json`、`llm_outputs.json`。L4 连不上时改用 `EDGEAI_MODEL_MODE=stacked` 重启边缘侧，只测链路。

### 3.4 断网和急停（3:00–3:30）

用新的 `run_id` 照 2.6 节再起一次（一台车、低速），`start` 让车开始探索：

- 车在动的时候关掉笔记本热点（或让车离开 Wi-Fi）：看门狗 1 s 收不到边缘心跳就停车。恢复网络，确认车的状态和日志。
- 软件急停：`python tools/competition_operator.py estop --run-id $run_id`，所有车停，且不会自动恢复（急停是锁存的，这次运行到此结束，要继续测就换新的 `run_id` 重新启动）。

### 3.5 收尾（3:30–4:00）

照 2.7 节：拷回每台车的 `runs/<run_id>/` 和笔记本上的 `runs/<run_id>/submission/`，记下问题，停掉所有进程，交还车辆。

## 4. 现场问题对照

| 现象 | 先查 |
|---|---|
| 桥 5 s 收不到 `/odom` 或 `/lidar/scan` | 组织方硬件栈是否在运行；`robots.yaml` 里这台车的域号；桥是否和硬件栈在同一台车上 |
| 笔记本看不到 `/robot_N/...` 话题 | 四个环境变量（第 1 节）；热点是否转发组播，不转发就在 `cyclonedds_team.xml` 里加 `Peers` |
| preflight 的时钟检查失败 | 车和笔记本的时间差；组织方的系统设置不能改，偏差大时告诉组织方 |
| 软件栈一直不启动 | 门控在等地图和 TF（最多 600 s）：边缘侧是否启动、`run_id` 是否一致 |
| 新的 SLAM 起不来 | 上次留下的 `slam_runner`、`slam_toolbox`，按 PID 停掉 |
| 车不动 | 看门狗日志里关门的原因（`edge_connection_lost`、`phase_*`、`estop`）；限速是否太低让电机进了死区 |
| 检测不到标记 | `marker_probe` 的字典和 ID；相机文件的位置和俯仰角；标记在 0.75 m 以内可能看不全 |
| 解释器每条都失败 | 隧道和 `curl .../health`；不需要模型时设 `EDGEAI_MODEL_MODE=stacked` |
