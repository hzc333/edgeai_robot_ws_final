# EdgeAI 多机器人自主探索与救援

面向 KTH EdgeAI Robotics Challenge 的 ROS 2 Jazzy 工作空间。仓库包含多机器人仿真、导航、SLAM 地图管理、ArUco 目标感知、比赛阶段管理和救援协调，并保留中期检查场地作为示例场景。两台差速驱动机器人在 Gazebo Harmonic 中走完整条流程：

> 自主探索建图 → 视觉检测目标 → robot_1 回起点 → 冻结地图和 Task 1 结果 → 两台机器人重新定位 → 双机自动救援 → 冻结 → 结束并审计

整个流程无需人工驾驶。操作员只负责切换比赛阶段，这一步也可以交给演练脚本自动完成。本仓库是面向最终任务继续开发的起点，当前状态和缺口见 1.3 节。

```bash
pixi install --locked && pixi run build   # 安装依赖并构建
pixi run midterm-gui                      # 运行完整中期流程（打开 Gazebo 和 RViz）
pixi run midterm-demo                     # 中期检查现场演示：按回车开始，结束后保留窗口供查验（见 5.4）
```

---

## 目录

1. [项目简介](#1-项目简介)
2. [系统架构](#2-系统架构)
3. [系统要求](#3-系统要求)
4. [安装与构建](#4-安装与构建)
5. [运行中期全流程](#5-运行中期全流程)
6. [中期流程与场地说明](#6-中期流程与场地说明)
7. [其他运行方式](#7-其他运行方式)
8. [自动化测试](#8-自动化测试)
9. [复现与问题反馈](#9-复现与问题反馈)
10. [常见问题排查](#10-常见问题排查)
11. [已知限制](#11-已知限制)
12. [仓库结构](#12-仓库结构)
13. [文档索引](#13-文档索引)
14. [更新记录](#14-更新记录)

---

## 1. 项目简介

### 1.1 中期检查任务

5 m × 5 m 场地里有两个 ArUco 目标：**S1**（ID 1，普通目标，单机救援）和 **C1**（ID 2，协同目标，双机救援）。要求在 13 分钟内完成：

- **Part 1**：robot_1 从起始区出发，自主探索并实时 SLAM 建图，检测到 S1 和 C1，并记录 ID、类型、相对位置和时间。这期间 robot_2 停在起始区。
- **Part 2**：两台机器人在地图上定位，按目标类型自动分配机器人。判定条件：S1 有 1 台、C1 有 2 台机器人同时位于目标半径内（S1 0.5 m，C1 0.7 m），连续停留 10 秒（仿真时间）。全程不能碰撞。

完整比赛规则草案见 [docs/reference/](docs/reference/)。

### 1.2 主要功能

| 模块 | 功能 | ROS 包 |
|---|---|---|
| 机器人平台 | 仿真模型（LiDAR、RGB-D 相机、IMU）、多机器人启动、`robot_agent`（状态、导航和救援动作）、速度安全看门狗 | `edgeai_robot_description`、`edgeai_robot_bringup` |
| 定位与导航 | 每台机器人的 Nav2（RPP 控制器、碰撞监视器）、AMCL 和重新定位服务、对方机器人足迹避让 | `edgeai_robot_navigation` |
| 探索与比赛控制 | SLAM Toolbox 地图管理、前沿探索、摄像头覆盖补看、比赛阶段状态机、地图冻结、重新定位编排、事件日志、录包与审计 | `edgeai_exploration`、`edgeai_system_manager` |
| 视觉感知 | ArUco 检测与 RGB-D 位姿估计、多机器人目标融合、Task 1 目标快照、检测证据（带标注截图） | `edgeai_target_perception` |
| 救援协调 | 任务分配、双机协同、10 s 连续停留判定、Gazebo 物理接触检测插件、救援证据 | `edgeai_task_coordinator` |
| 公共设施 | 共享 msg/srv/action、配置解析、QoS 工具、Mock 节点 | `edgeai_robot_interfaces`、`edgeai_common`、`edgeai_system_tests` |

模块之间只通过 `edgeai_robot_interfaces` 中的话题、服务和动作通信。各包的详细说明写在各自的 `src/<包名>/README.md`。

### 1.3 当前状态（仿真）

已实现：多机器人仿真和命名空间、每台机器人的 Nav2/AMCL 与重新定位、SLAM 地图管理（含 SLAM Toolbox 半格偏移和边缘丢失的修正）、前沿探索、摄像头覆盖补看（探索后再去看摄像头没看过的墙面）与回起点、ArUco 检测与多机器人目标融合、比赛阶段状态机与冻结、事件日志与审计、中期 S1/C1 的双机救援协调、按 Task 1 冻结目标列表的通用救援协调（Task 2A 和 Task 2B，`rescue:=frozen`）、物理接触检测、碰撞监视器停车后的自动脱困、演练和查验工具、随机练习场地和 Task 1 打分。

面向最终任务的主要缺口：

- **Task 1 用时**：在随机练习场地上不依赖已知标记位置也能找到标记，但用时接近开发用的 Task 1 时限，大部分时间花在摄像头覆盖补看阶段。改动后用随机练习场地（5.5 节）在多个种子上比较。
- **多机救援**：通用救援协调从 Task 1 冻结的目标列表按几何规则生成救援区和停车位，支持多目标，和中期 S1/C1 一样由 `task1.launch.py` 启动（`rescue:=frozen`，见 7 节）；两台机器人的完整流程在随机练习场地上验证过，3～4 台机器人一起救援还没有完整演练。救援区几何、到位容差和停留时间仍是开发值，等组织方公布。
- **Task 2B**：任务解释器、计划验证器和分配器随 `rescue:=frozen` 一起启动，Task 2A 冻结后按指令执行；解释器还是规则基线（[docs/task2b_local_ros2.md](docs/task2b_local_ros2.md)），本地 LLM 尚未接入。
- **边缘节点和网络**：节点放置已定（[ADR-0004](docs/decisions/0004-edge-node-deployment.md)）。组织方的共用实机每台在自己的 ROS 域，本系统经 `organizer_bridge` 接入，跨机器用 CycloneDDS 团队域（组播只用于发现，ADR-0004 的 2026-12-08 修订）；Zenoh 方案在本机模拟的网络上跑通，在组织方的测试容器上（经 SSH 转发）跑通了两机 Task 1，现在只用于这类模拟和容器测试。真实热点和决赛网络上的通信、断网尚未验证。
- **真实机器人和真实传感器**尚未验证；接入步骤和要重标的参数见 [docs/real_robot_checklist.md](docs/real_robot_checklist.md)。

---

## 2. 系统架构

```text
                   ┌──────────────────────── 边缘端（/edge） ─────────────────────────┐
                   │  system_manager ── /competition/state（阶段、急停、地图版本）      │
                   │      │  relocalize / 冻结 / 审计                                  │
                   │  map_manager ── /map（SLAM 地图 → 冻结地图）                      │
                   │  exploration_coordinator ── 探索目标、回起点                      │
                   │  target_fusion ── /edge/targets（Task 1 目标与冻结快照）          │
                   │  task_allocator / rescue_verifier ── S1、C1 救援派发与停留判定    │
                   └────────▲───────────────────────────────▲─────────────────────────┘
       execute_navigation_goal / execute_rescue_task       target_observations
                            │                               │
   ┌──────────── /robot_N（每台机器人） ──────────────────────┴──────────────┐
   │  robot_agent → Nav2（规划、RPP、碰撞监视器）→ safety_watchdog → cmd_vel │
   │  AMCL / localization（relocalize 服务）   peer_footprints（避让对方）    │
   │  target_detector（ArUco + 深度）          scan / odom / camera / imu    │
   └────────────────────────────────▲────────────────────────────────────────┘
                                    │ ros_gz_bridge
                      Gazebo Harmonic：中期场地、两台机器人、物理接触检测插件
```

- 每台机器人的话题和坐标系都带 `robot_N` 前缀（[ADR-0002](docs/decisions/0002-multi-robot-tf-and-naming.md)）。`map` 是共享的场地坐标系。
- `/robot_N/cmd_vel` 只由安全看门狗发布：阶段不允许、急停或输入超时时一律输出零速度（[ADR-0003](docs/decisions/0003-velocity-safety-chain.md)）。
- 接口、QoS、状态机和持久化格式的完整定义见 [docs/system_architecture_and_interfaces.md](docs/system_architecture_and_interfaces.md)。

---

## 3. 系统要求

| 项目 | 要求 |
|---|---|
| 操作系统 | **Ubuntu 24.04 x86-64**（在 24.04.5 上开发验证；Ubuntu 22.04 上的 Pixi 环境也运行过） |
| CPU / 内存 | 建议 8 核以上、16 GB 内存。两台机器人加 Gazebo 很吃 CPU，打开 Gazebo 和 RViz 窗口时更明显 |
| 显卡 | 需要能正常运行 OpenGL 的桌面环境。即使无界面运行，Gazebo 的相机传感器也要渲染 |
| 磁盘 | Pixi 环境约 **6 GB**，构建产物约 70 MB，每轮演练输出约 80 MB（在 `runs/` 下） |
| 网络 | 首次 `pixi install` 需要下载 ROS 2 Jazzy、Gazebo Harmonic、Nav2 等 |

**不需要**事先安装系统 ROS 或 Gazebo：所有依赖（ROS 2 Jazzy、Gazebo Harmonic、Nav2、SLAM Toolbox、OpenCV 4.12、C++ 编译器等）都由 [Pixi](https://pixi.sh) 按 `pixi.lock` 安装到仓库内的 `.pixi/`，不影响系统的其他环境。

---

## 4. 安装与构建

### 4.1 安装 Pixi（每台电脑一次）

```bash
curl -fsSL https://pixi.sh/install.sh | bash
```

安装后重新打开终端（安装脚本会把 `~/.pixi/bin` 加进 `~/.bashrc`），确认可用：

```bash
pixi --version
```

开发使用的是 pixi 0.83.0；更新的版本一般也可以。

### 4.2 获取代码并安装依赖

```bash
git clone <仓库地址> edgeai_robot_ws
cd edgeai_robot_ws
pixi install --locked
```

`--locked` 会严格按 `pixi.lock` 安装，保证每台电脑的版本完全一致。首次安装需要几分钟到十几分钟。

### 4.3 构建

```bash
pixi run build
```

这会执行 `colcon build --symlink-install`，构建全部 10 个包，包括 Gazebo 物理接触检测插件（C++，用 Pixi 自带的编译器）。

### 4.4 检查环境（推荐）

```bash
pixi run check-env
pixi run validate
```

`check-env` 检查 ROS 包、OpenCV 版本、DDS 等是否和标准环境一致；`validate` 检查共享接口、Schema 和配置文件。两者都应该是 0 错误。

### 4.5 注意事项

- **所有命令都在仓库根目录执行。** 演练脚本用当前目录查找 `schemas/` 和 `config/`。
- **`~/.bashrc` 里有 `source /opt/ros/...` 也没关系。** Pixi 激活时 `tools/pixi_activate.sh` 会自动去掉系统 ROS 的路径；但不要在同一个终端里先 `pixi shell`、再手动 `source /opt/ros/jazzy/setup.bash`。
- `config/` 目录在运行时直接读取，修改后不需要重新构建；修改 `src/` 下的配置、launch 或世界文件后，要重新 `pixi run build`，否则运行时用的还是 `install/` 里的旧文件。
- 如果曾经用系统 ROS 构建过，先删除 `build/ install/ log/` 再用 Pixi 重新构建。

---

## 5. 运行中期全流程

### 5.1 一条命令运行

```bash
# 无界面（推荐用于计时和统计成功率）
pixi run midterm

# 打开 Gazebo 和 RViz（便于观察和展示）
pixi run midterm-gui

# 现场演示（带窗口，按回车才开始，结束后窗口不关，见 5.4）
pixi run midterm-demo
```

这三个任务等价于：

```bash
pixi run bash -c 'source install/setup.bash && python tools/midterm_rehearsal.py [--gui] [--wait-start --keep-open]'
```

需要额外参数时用这条完整命令：

| 参数 | 默认值 | 作用 |
|---|---|---|
| `--gui` | 关 | 打开 Gazebo 和 RViz |
| `--domain` | 77 | 隔离用的 `ROS_DOMAIN_ID` |
| `--runs-root` | `runs/midterm-rehearsal` | 输出目录 |
| `--task1-timeout` | 780 | Task 1 超时（墙钟秒） |
| `--rescue-timeout` | 420 | Task 2A 超时（墙钟秒） |
| `--wait-start` | 关 | 系统准备好后等待按回车再开始 TASK1（13 分钟计时从这里开始） |
| `--keep-open` | 关 | 结束后保持 Gazebo 和 RViz 运行，按 Ctrl+C 才关闭 |
| `--debug-on-fail` | 关 | 失败时在关闭前抓取 robot_2 的 AMCL 和 TF 现场证据 |

**运行前请确认：**

1. 关掉其他占 CPU 的程序。
2. 没有残留的仿真进程：`pgrep -af "gz sim"` 没有输出。有残留时见第 10 节。

一轮的时长取决于电脑性能和仿真速度。脚本只扮演“操作员”：开始 TASK1、在 HANDOVER 后定稿 Task 1、进入 TASK2A、结束后进入 FINISHED 并审计。其余全部由系统自主完成。按 Ctrl+C 可以中止，脚本会自动关闭仿真。

### 5.2 终端输出

脚本每一步打印一行 JSON，正常的一轮大致是：

```text
{"step": "ready; starting TASK1 (autonomous exploration)"}
{"step": "TASK1 ended", "reason": "...", "seconds": ...}
{"step": "Task 1 targets", "targets": {"S1": {"xy": [...], "error_m": ...}, "C1": {...}}}
{"step": "TASK2A: rescue", "handover_seconds": ...}
{"step": "rescue", "status": "...", "target": "S1"}
...
{"step": "FROZEN", "rescue_done": true, "seconds": ..., "total_seconds": ...}
passed=True; report in .../runs/midterm-rehearsal/<run_id>.rehearsal.json
```

**成功的标准：** 最后一行是 `passed=True`（退出码 0）。这要求同时满足：两个目标都检测到、救援协调报告 `DONE`、审计通过。

### 5.3 输出文件

都在 `runs/midterm-rehearsal/` 下（`runs/` 不进 git）：

| 路径 | 内容 |
|---|---|
| `<run_id>.rehearsal.json` | **本轮结果摘要**：`success`、各阶段耗时 `times_s`、检测结果和误差 `task1_targets`、救援状态序列 `rescue_status_sequence`，失败时还有 `error`、`robots`、`rescue_last_status` |
| `<run_id>.launch.log` | 所有节点的完整日志，排查失败时用 |
| `<run_id>/task1/` | 冻结的 SLAM 地图（`map.pgm`、`map.yaml`）和 Task 1 目标列表 `targets.json` |
| `<run_id>/detections/<run_id>/` | 检测证据：`detections.jsonl`（每次检测的 ID、类型、相机坐标系位置、时间）、带标注的截图 `*.png`、`summary.json` |
| `<run_id>/rescue/<id>/` | 救援证据：`events.jsonl`、`distances.jsonl`（每台机器人到目标中心的距离历史）、`snapshot.json` |
| `<run_id>/events.jsonl`、`manifest.json` | 阶段事件和运行清单 |
| `<run_id>/system/` | 参数、源码快照、SLAM 日志、rosbag 录包等 |
| `<run_id>.verification/` | 查验图：`map.png`（保存的地图、救援半径、官方和检测到的目标位置）、`distances.png`（机器人到目标的距离曲线和 10 s 停留区间） |

每轮结束时脚本会自动打印**查验汇总**并生成上面两张图。也可以对任意一轮单独运行（包括别人发来的运行目录）：

```bash
pixi run python tools/midterm_report.py runs/midterm-rehearsal/<run_id> [--open]
```

汇总内容对应任务说明第 6 节：用时、Part 1 地图、S1/C1 检测证据（ID、类型、相机坐标系下的相对位置、仿真时间、标注截图）、S1 连续 10 s 停留记录、C1 两台机器人同时连续 10 s 停留记录、完成标志和碰撞状态，最后逐项给出 PASS/FAIL。

### 5.4 现场演示

1. **提前准备**（不计时）：确认 `pixi run build` 是最新的、`pgrep -af "gz sim"` 没有残留进程、关掉其他占 CPU 的程序。
2. 运行 `pixi run midterm-demo`，等终端出现 `press Enter to start TASK1`。此时 Gazebo、RViz 和所有节点都已启动，机器人在起始区，地图是空的——启动时间不计入 13 分钟。
3. 评委示意开始时**按回车**：robot_1 开始自主探索，13 分钟计时开始。之后全程无需任何操作，Part 1 → Part 2 的切换也是自动的。
4. 流程结束后终端打印查验汇总，`<run_id>.verification/` 里生成两张图；Gazebo 和 RViz **保持打开**，可以在 RViz 里展示地图，在 Gazebo 里展示两台机器人在 C1 区域的停放位置，再打开检测截图和 `distances.png`。
5. 查验结束后按 **Ctrl+C**，脚本关闭仿真。

### 5.5 随机练习场地（Task 1）

最终比赛的场地事先不公开（规则 3.1：约 5 m × 5 m，有房间、走廊、墙、简单障碍物、目标和起始区），所以 Task 1 要在没人调过参数的场地上练。`tools/generate_practice_arena.py` 按随机种子生成场地：用递归分割划出房间，每道墙留一个 0.8–1.0 m 的门，再放 1–3 个障碍物；标记立在支架上，一半背靠墙，一半独立摆放，朝向随机。坐标系和起始区与中期场地相同（原点在左下角，起始区 x 0–1.4 m、y 0–1.0 m），机器人起点不用改。生成时会检查：机器人（按足迹外扩）从起始区能到达每个房间，也能到达每个标记正前方 0.7 m 的观察点；第 3、4 台机器人的交接位置（5.6 节）周围留出 0.41 m 的空圆，能原地转向。

```bash
pixi run practice-arena --seed 7                         # 生成到 runs/practice-arenas/seed-7/
pixi run practice --arena runs/practice-arenas/seed-7    # 无界面跑 Task 1 并打分
pixi run practice --arena runs/practice-arenas/seed-7 --gui
```

目标默认用 `config/competition_parameters.yaml` 里 development 的 `aruco.id_mapping`（中期的 S1、C1）。`--targets` 换成别的目标，标记 ID 按给出的顺序编为 1、2、…，例如规则书 3.2 和 6.8 的示例目标：`--targets T1:normal,T2:normal,T3:normal,TC1:cooperative`。每个场地目录里都写一份 `id_mapping.yaml`（这个场地的标记 ID 表），`rehearse_frozen_rescue.py` 用它代替 development 的表。

生成的目录里有 `arena.sdf`（Gazebo 场地）、`ground_truth.json`（墙、障碍物和标记的真实位姿，**只用于打分**，机器人永远不读它）和 `truth_map.pgm/.yaml`（真实几何的占据栅格）。标记 ID 取自 `config/competition_parameters.yaml` 中开发用的 `aruco.id_mapping`；`--distractors N` 另加 N 个不在映射里的标记，它们不应成为目标。

`practice` 只跑 Task 1，冻结地图和目标列表后就结束（救援配置只适用于中期场地），然后运行 `tools/score_task1.py` 打分，结果写到 `runs/practice/<run_id>.task1_score.json`：

- 每个目标：是否找到、位置误差、朝向误差（默认误差 ≤ 0.3 m 算正确，`--max-error` 可调）；
- 误检：不在真值里的目标或重复的目标；
- 地图：覆盖率（场地内可通行地面中被地图标为空闲的比例）和占据准确率（地图里的障碍格离真实几何不超过 0.1 m 的比例）。

只跑 Task 1 时，打分和 Task 1 证据审计都通过，演练才算通过（退出码 0）。`<run_id>.rehearsal.json` 的 `task1_subphases_sim_s` 记录开始补看（`first_view_sim_s`）、开始回起点（`first_return_sim_s`）和进入 HANDOVER（`handover_sim_s`）的仿真时间，缺少的键表示没有进入那个阶段。

查漏检时加 `--camera-diagnostics`（只用于本机仿真）：报告的 `camera_diagnostics` 记录 Task 1 期间 robot_1 收到的 RGB 帧数、最大帧间隔（仿真秒）和检测节点发布的原始观测数。正常时最大帧间隔约 0.03 s；明显变大说明电脑负载太高，仿真丢帧，这时的漏检和用时不能说明算法的问题。比较用时请在空闲的电脑上一次只跑一轮，也不要和 `pixi run test` 同时跑；诊断会多订阅一路图像，开和不开的用时也不能直接比。

规则里的误差阈值、地图对齐方式和误检处理都还是 TBD，这些数字只用于我们自己比较改进前后的效果。也可以直接给已有运行打分：`python tools/score_task1.py runs/practice/<run_id> runs/practice-arenas/seed-7`。

### 5.6 多机定位检查（Task 2A 和 Task 2B 开始时）

检查 Task 1 结束后，每台机器人能不能在 Task 1 的地图上定位并导航到任意地点。在练习场地上：

```bash
pixi run practice --arena runs/practice-arenas/seed-3 --robots 4 --check-localization 3
```

- `--robots 3|4`：最终规则要求四台机器人都从场内出发、Task 1 最多两台探索，所以 robot_3/robot_4 接在 robot_2 东边排成一行（`config/sim/robots_midterm.yaml`，与 `config/competition_parameters.yaml` 的 `start_robot_3/4` 一致），Task 1 期间和 robot_2 一样停在起点，robot_1 把它们当障碍绕开。进入 TASK2A 时 `system_manager` 让所有机器人重定位：robot_1 用它 SLAM 的最后位姿，其余用各自的起点。仿真里只有 robot_1、robot_2 带相机（只有它们运行目标检测），以减轻 Gazebo 的渲染负担。
- `--check-localization N`：TASK2A 里机器人轮流开到 N 个随机目标点，最靠近开阔场地（y 最大）的先走。目标点取在真实几何的空闲地面上，离墙和其他机器人至少 0.45 m；停在那里不能把其他机器人的可达区域切掉超过 15%（停在门口或窄通道里会堵住别人）。失败的目标重试一次。
- `--task2b stay|reposition`：检查完 Task 2A 后进入 FROZEN，再进入 TASK2B，并把同样的检查再跑一遍。`stay` 时机器人留在原地，用各自当前的位姿估计重定位（规则书第 4 章）；`reposition` 时脚本像组织方那样，先把所有机器人搬到场外，再放到 `task2b_robot_N`（规则书 6.5 节），`system_manager` 按这些起点重定位（启动参数 `task2b_start_pose_ids`）。结果写在 `localization_check_task2b` 里。
- 不加 `--arena` 时在中期场地上检查，不启动 S1/C1 救援。

结果写在 `runs/practice/<run_id>.rehearsal.json` 的 `localization_check` 里，都和 Gazebo 的真实位姿比较：停下后的定位误差（位置、朝向）、行驶中每 0.5 s 的定位误差、到达点离目标的距离、到达数和重试数。每个目标还记录误差的方向（地图坐标 `dx/dy` 和机器人坐标 `along/across`）、AMCL 自报的标准差，以及停下后让 AMCL 原地更新 10 次后的误差（`refined_*`，AMCL 只在走过 0.25 m 或转过 0.2 rad 后才更新）。误差大时先把 Task 1 的地图和场地真值对齐看地图本身准不准，再看 AMCL：仿真激光雷达没有噪声，`nav2_sim.yaml` 的激光模型据此收紧了，换到真机要重新标定。默认判定：全部到达，停下后误差 ≤ 0.10 m、≤ 5°，行驶中 ≤ 0.25 m。4 台机器人时 Gazebo 要多渲染两台的相机和雷达，仿真变慢；比较 Task 1 用时请用默认的两台。

---

## 6. 中期流程与场地说明

### 6.1 场地与坐标

- 场地 5 × 5 m，**原点在左下角**，x 朝东、y 朝北。世界文件是 `src/edgeai_task_coordinator/test_assets/midterm.sdf`，预建地图在同一目录。
- **S1**：中心 (1.0, 4.1)，半径 0.5 m，标记朝南。**C1**：中心 (4.1, 1.0)，半径 0.7 m，标记朝北。标记边长 0.16 m（DICT_4X4_50），中心离地约 0.35 m；仿真相机因此上仰 15°。
- **起点**：robot_1 (0.50, 0.5)，robot_2 (1.20, 0.5)，都朝北（`config/sim/robots_midterm.yaml`，与 `config/competition_parameters.yaml` 的 `midterm_robot_1/2` 一致）。四台机器人时 robot_3 (1.90, 0.5)、robot_4 (2.60, 0.5) 接在东边（`start_robot_3/4`）。修改起点时，还要同步修改 `src/edgeai_robot_navigation/tools/midterm_switch_check.py` 和 `src/edgeai_task_coordinator/tools/run_simulation.py` 里的副本。
- SLAM 地图从一开始就对齐场地坐标（`map` = 场地坐标系），所以 Part 1 的地图和 Part 2 的目标坐标可以直接对应。

### 6.2 阶段流程（`system_manager` 控制）

| 阶段 | 发生了什么 |
|---|---|
| PREPARATION | robot_1 为 SLAM 模式；robot_2 停放（它在地图中的位置照常发布，robot_1 能避开它） |
| TASK1 | 前沿探索，途中检测标记 → 摄像头覆盖补看 → robot_1 原地停（中期救援时回起点，失败时重试） → 请求 HANDOVER |
| HANDOVER | 停止 SLAM 并冻结地图（清掉停放的 robot_2）；感知模块发布冻结的 Task 1 目标快照；操作员调用 `/edge/finalize_task1` |
| TASK2A | 两台机器人重新定位（AMCL）；救援协调取地图和目标，先救援 S1，再救援 C1，完成后请求 FROZEN |
| FINISHED | 封存证据并审计 |

系统入口是：

```bash
ros2 launch edgeai_system_manager task1.launch.py scenario:=midterm run_id:=new
```

演练脚本就是用它启动整个系统的。直接运行时需要自己调用 `/competition/set_phase` 服务切换阶段（见 `edgeai_system_manager` 的 README），所以一般用演练脚本。

### 6.3 救援停车点（`src/edgeai_task_coordinator/config/midterm.yaml`）

| 目标 | 停车点 | 接近点 | 进入方式 |
|---|---|---|---|
| S1 | (1.15, 4.48) | (1.60, 4.48)，朝东 | 在支架东侧掉头，倒车 0.45 m 进入；离开时直接向东开走 |
| C1 第 1 台 | (4.45, 1.45) | (4.45, 2.20)，朝南 | 直线前进 0.75 m |
| C1 第 2 台 | (3.90, 1.50) | (3.95, 2.30) | 直线前进 0.80 m |

几何约束：机器人尾部伸出 0.315 m，原地转身需要约 **0.41 m** 的空间（含碰撞监视器的停车区）。因此所有原地转身都安排在开阔处，靠近停车点只走直线。

---

## 7. 其他运行方式

下面的命令都需要先进入环境：`pixi shell`，然后 `source install/setup.bash`；也可以用 `pixi run bash -c 'source install/setup.bash && <命令>'`。

| 用途 | 命令 | 说明 |
|---|---|---|
| 只启动中期场地和两台机器人 | `ros2 launch edgeai_robot_bringup midterm_sim.launch.py part:=1`（或 `part:=2`） | Part 1：robot_1 建图、robot_2 停放；Part 2：预建地图加 AMCL |
| Part 1 → Part 2 切换检查 | `python src/edgeai_robot_navigation/tools/midterm_switch_check.py [--gui] [--rescue]` | 计时切换过程；`--rescue` 时接着完成完整救援 |
| 双机导航回归 | `python3 src/edgeai_robot_navigation/tools/midterm_nav_check.py --output runs/nav-cross --scenario cross --rounds 6` | 双机交叉或对向行驶，统计间隙和误差 |
| Part 2 单独演练 | `python src/edgeai_task_coordinator/tools/run_simulation.py --start-layout midterm --output runs/part2-check`，然后 `python src/edgeai_task_coordinator/tools/audit_simulation.py runs/part2-check` | 自带阶段控制和审计 |
| 检测证据记录 | `ros2 launch edgeai_target_perception midterm_detection.launch.py robot_id:=robot_1 output_dir:=runs/detections` | 现场展示：`ros2 topic echo /edge/detection_summary --once` |
| 完整比赛流程（Task 1 → 交接 → Task 2A → 冻结 → Task 2B） | `ros2 launch edgeai_system_manager task1.launch.py scenario:=midterm rescue:=frozen [world:=<练习场地>/arena.sdf] [parked_robots:=robot_3,robot_4]` | 通用救援协调、任务解释器和验证器随系统启动，Task 1 定稿后读取冻结的目标列表；阶段由操作员服务切换。演练脚本：`python src/edgeai_task_coordinator/tools/rehearse_frozen_rescue.py --arena <练习场地>`，见 [edgeai_task_coordinator 说明](src/edgeai_task_coordinator/README.md) |
| 开发仿真（空场地、手动驾驶） | `./start_sim.sh [机器人数量]` | 见 [docs/simulation_basics.md](docs/simulation_basics.md) |
| 机器人和边缘节点分开、经模拟网络运行 | `tools/edge_link.sh --rmw zenoh --delay-ms 10 --jitter-ms 3 -- python tools/midterm_rehearsal.py --split` | 两个网络命名空间加一条可设延迟、丢包、带宽的链路；`--rmw` 可选 `cyclone`、`cyclone-spdp`、`cyclone-unicast`、`zenoh`。见 [ADR-0004](docs/decisions/0004-edge-node-deployment.md) |
| 测量机器人和边缘节点之间的流量 | `ROS_DOMAIN_ID=77 python tools/edge_traffic.py --seconds 60` | 在运行中的系统旁边执行；按节点名分两侧，列出跨两侧的每个话题的频率和流量 |

注意：切换检查、导航回归和 Part 2 单独演练这几个工具使用平台自带的 SLAM 和预建地图，地图坐标和中期全流程的不同（这些工具的 SLAM 原点在 robot_1 起点），不要混用它们的地图。

---

## 8. 自动化测试

```bash
pixi run test             # 全部 colcon 测试（按顺序执行，使用隔离的 DDS 域 42）
pixi run test-perception  # 感知包测试（pytest）
pixi run validate         # 接口和配置契约检查
```

- `pixi run test` 必须按顺序执行（任务里已设置 `--executor sequential`），否则测试之间会通过 DDS 互相干扰。运行测试时不要同时运行仿真。
- 以失败数为准判断结果，新增测试会改变总数。
- GitHub Actions（`.github/workflows/contracts.yml`）在推送到 `main` 和每个 PR 上运行契约检查、构建、环境检查和全部测试。

---

## 9. 复现与问题反馈

在新电脑上复现时，建议：

1. 完成第 4 节的安装和构建，`pixi run check-env` 0 错误。
2. 运行 `pixi run test` 和 `pixi run test-perception`。
3. 无界面运行 `pixi run midterm` 几轮（每轮之间检查 `pgrep -af "gz sim"`），记录每轮是否 `passed=True` 和 `times_s.total`。
4. 再用 `pixi run midterm-gui` 跑一轮，在 Gazebo 里观察有没有擦碰、卡住、来回转等现象。

报告问题时请附上：电脑配置（CPU、内存、显卡、Ubuntu 版本）、该轮的 `<run_id>.rehearsal.json`、`<run_id>.launch.log` 和运行目录（较大时压缩后发送）。

---

## 10. 常见问题排查

| 现象 | 原因与处理 |
|---|---|
| Gazebo 一启动就退出，或测试报 `PluginValidationError` | 系统 ROS 的路径混进了 Pixi 环境。确认是用 `pixi run` 或 `pixi shell` 启动的，并且之后没有再 `source /opt/ros/...` |
| 越跑越慢、偶发失败 | 有残留的 Gazebo 或 `ros2 daemon`。用 `pgrep -af "gz sim"` 查看，确认是自己的测试进程后结束它（`pkill -f "gz sim"`），必要时运行 `ros2 daemon stop` |
| `ESTOP: map manager unavailable` 等急停 | 心跳按墙钟发送，只有电脑严重过载、仿真极慢时才会触发。关掉其他程序，或者用无界面模式 |
| `SLAM/Nav2 did not become ready` | 启动太慢或有残留进程。先清理残留再重试；仍然失败时看 `.launch.log` |
| 修改的配置没有生效 | 改了 `src/` 下的配置或 launch 文件后要重新 `pixi run build` |
| 失败后想定位原因 | 先看 `rehearsal.json` 里的 `error`、`rescue_status_sequence`、`rescue_last_status`（其中的 `dispatch_gate`、`failure`），再在 `.launch.log` 中搜索 `edge.coordinator`、`robot_N.robot_agent`、`collision_monitor` |
| 想同时跑两轮 | 给第二轮换一个 `--domain`（例如 78）。但一台电脑同时跑两轮通常会因为负载太高而失败，不建议 |

---

## 11. 已知限制

1. **Task 1 用时偏长**：前沿探索结束后还要按摄像头覆盖逐个去观察点，用时接近开发时限；剩余时间少于 90 s 时会跳过剩下的观察点，可能漏检。SLAM Toolbox 2.8.3 原地转向不加入新扫描，转圈观察不能补全地图。参数和原因见 `src/edgeai_exploration/README.md`。
2. **部分安全超时用墙钟时间**：导航目标超时（90 s）等按墙钟计算，仿真很慢时可能提前超时；救援协调在阶段心跳过期时报 `PHASE_OR_SAFETY_STOP`，会自动恢复并重试，但会多花时间。
3. **余量较小的位置**：起点离南墙 0.45 m、S1 接近点离北墙 0.47 m，原地转身的余量只有 4～6 cm。
4. **两台机器人在窄处对向行驶**时会互相等待（不会接触），目前靠任务调度避免。停在门口或窄通道里的机器人会把其他机器人堵住（规划器离障碍至少 0.265 m，其他机器人轮廓再外扩 0.08 m），救援区的分配要考虑这一点。
5. **定位参数按无噪声的仿真激光雷达调过**：`nav2_sim.yaml` 里 AMCL 的激光模型和重定位的扫描匹配门槛（0.85）只适用于仿真，换到真机要重新标定。
6. 以上全部是 Gazebo 仿真结论，**真实机器人和传感器尚未验证**。

---

## 12. 仓库结构

```text
README.md                       项目入口（本文件）
pixi.toml / pixi.lock           Pixi 环境、依赖锁文件和常用任务
start_sim.sh                    开发仿真入口（空场地，手动驾驶）

config/                         共享配置（运行时直接读取）
  competition_parameters.yaml   官方参数（未确定为 null）与开发默认值；起点 midterm_robot_1/2
  interface_runtime.yaml        QoS、频率、超时、坐标系、阶段跳转表
  development_scenarios.yaml    开发用 Marker 和测试场景
  sim/robots.yaml               开发世界的出生位姿
  sim/robots_midterm.yaml       中期场地的出生位姿

src/
  edgeai_robot_interfaces/      共享 msg/srv/action（唯一来源）
  edgeai_common/                公共 Python 工具（配置解析、QoS、帧名）
  edgeai_robot_description/     机器人模型、开发世界、RViz 配置
  edgeai_robot_bringup/         多机仿真启动、robot_agent、速度看门狗、中期仿真入口
  edgeai_robot_navigation/      Nav2/AMCL、重新定位、对方足迹、中期检查工具
  edgeai_exploration/           SLAM 地图管理、前沿探索
  edgeai_system_manager/        阶段管理、冻结、事件日志、审计、系统入口 task1.launch.py
  edgeai_target_perception/     ArUco 检测、目标融合、检测证据
  edgeai_task_coordinator/      救援协调、中期场地与预建地图、物理接触检测插件
  edgeai_system_tests/          Mock 节点与系统测试

tools/
  midterm_rehearsal.py          中期全流程演练（pixi run midterm / midterm-gui / midterm-demo）；--arena 时在练习场地上只跑 Task 1（pixi run practice），--check-localization 时再做交接后的定位检查（5.6 节）
  midterm_report.py             查验汇总和查验图（演练结束时自动运行）
  generate_practice_arena.py    随机练习场地和真值（pixi run practice-arena）
  score_task1.py                按真值给 Task 1 的地图和目标列表打分（pixi run practice 结束时自动运行）
  localization_check.py         交接后的多机定位和导航检查（practice --robots / --check-localization）
  edge_link.sh                  机器人和边缘节点分开、经模拟网络运行（ADR-0004）
  edge_traffic.py               测量机器人和边缘节点之间每个话题的流量
  robot_preflight.py            检查一台机器人的驱动接口、TF、传感器和时钟（实机接入清单第 8 节）
  probe_localized.py            失败时抓取 robot_2 定位现场（被演练脚本调用）
  check_environment.py          环境一致性检查（pixi run check-env）
  validate_project_contracts.py 契约检查（pixi run validate）
  pixi_activate.sh              Pixi 激活时去掉系统 ROS 路径
  install_system_ros_deps.sh    仅在使用系统 ROS 时需要

docs/                           设计文档、架构决策（ADR）和组织方参考资料（见第 13 节）
schemas/                        Task 1/Task 2B 和运行证据的 JSON Schema
examples/interfaces/            Schema 的有效样例
.github/workflows/              CI：契约检查、构建与测试
```

`build/`、`install/`、`log/`、`runs/`、`.pixi/` 都是本地生成的，不进 git。

---

## 13. 文档索引

- [docs/README.md](docs/README.md)：设计文档总目录。
- [docs/system_architecture_and_interfaces.md](docs/system_architecture_and_interfaces.md)：系统架构与接口协议。
- [docs/package_and_node_layout.md](docs/package_and_node_layout.md)：ROS 包与节点布局。
- [docs/marker_and_rescue_geometry.md](docs/marker_and_rescue_geometry.md)：Marker 坐标约定与救援区几何。
- [docs/rule_assumptions_and_tbd.md](docs/rule_assumptions_and_tbd.md)：比赛规则假设与 TBD 登记。
- [docs/decisions/](docs/decisions/)：架构决策记录 ADR-0001～0004。
- [docs/simulation_basics.md](docs/simulation_basics.md)：开发仿真、话题列表、手动驾驶、手动 SLAM、系统 ROS。
- [docs/reference/](docs/reference/)：组织方的比赛规则草案和初始仿真指南。
- 各包 README：`src/<包名>/README.md`，记录每个文件、参数和接口。

---

## 14. 更新记录

只记功能和行为的变化；细节见对应章节和提交说明。

### 2026-12-05

- **四台机器人都从场内出发**（最终规则）：`task1.launch.py` 的 `waiting_robots`（场外等待、交接时摆进场）改为 `parked_robots`。robot_3/robot_4 在 robot_2 东边的起点 `start_robot_3/4` 停着，Task 1 期间像 robot_2 一样按已知起点发布位姿，探索机器人把它们当障碍绕开，冻结地图时清掉它们的车身，进入 TASK2A 时在原地重定位；演练脚本不再搬动机器人。robot_1 探索结束后原地停，只有中期救援才回起点。仿真里不运行目标检测的机器人不带相机（`midterm_sim.launch.py cameras:=`）。练习场地生成器给四个起点都留出原地转向的空间；已有的 t4-seed-7/14 场地在新起点附近没有障碍，可以直接用。

### 2026-11-30

- **完整比赛流程用一个启动文件**：`task1.launch.py` 的 `rescue` 参数可选 `midterm`（默认，中期 S1/C1）、`frozen`、`false`。`frozen` 同时启动通用救援协调、Task 2B 任务解释器和计划验证器；解释器和验证器在 Task 1 定稿写出目标列表后才加载它，之前收到的任务以“Task 1 目标尚未冻结”拒绝。通用救援演练脚本改用这个入口。
- **救援动作被碰撞监视器停住时自动脱困**：和导航动作一样先直行开出去再重新规划；方向判断同时考虑队友的虚拟轮廓，直行距离选能让原地转向区域空出来的最短一档；Nav2 因目标贴近停着的队友而提前停下时，用直行补完最后一段。
- **多台机器人停车更不容易互相挡住**：机器人到位后，若周围转身扫过的圆内没有障碍点，就转到救援区朝向（面向 Marker），长车尾不再对着同一目标的另一个救援区；直行入位被局部代价地图拒绝时先清一次地图再试，去掉开过的队友留下的标记。
- **空闲机器人给受阻的队友让路**：救援车因队友挡路规划不出路线或被挡住时，分配器把停在它路线附近、没有动作的机器人（没分到任务，或在别的任务里等队友）挪到最近的不挡路空地；如果挡路的是同一协同任务里还没出发的队友，就让队友先走。
- **导航超时按仿真时间计**：机器人代理的导航和救援动作时限改按 ROS 时钟计算，仿真里是仿真时间，真车上和墙钟一致。多台机器人同时仿真时电脑跑不满实时，原来按墙钟计的 60 秒实际只够车走二十多秒；仿真时钟停住时，墙钟超过时限 4 倍仍会结束动作。
- **已停在救援区里的机器人原地保持**：机器人停稳且离救援区中心不超过判定半径减 5 cm（开发值 0.10 m）时，分配器把这台车的到位容差放宽到这个距离，机器人代理发现已经到位就直接保持，不再发 Nav2 目标。进入 Task 2B 时重定位可能让位姿估计刚好越过 0.08 m 的到位容差，原来车会贴着队友去挪这几厘米，被碰撞监视器停住。
- **接触监测不再因协调器时钟滞后误报**：协调器单线程处理消息，某个回调稍长时，接触样本可能先于 `/clock` 被处理，样本时间戳看起来比节点时钟超前。原来超前 0.05 秒就判为“未知”并取消全部救援任务，现在允许超前 0.5 秒（和样本过旧的上限对称）；接收时间仍须在 1 秒墙钟以内，断流照样会停。

### 2026-11-21

- **组织方 GPU 容器上的跨机器测试**：边缘节点在容器里，机器人和 Gazebo 在本机，Zenoh 经 SSH 转发。两台机器人的 Task 1 通过（两个目标都找到，地图完整），链路往返约 24 ms，转发流量合计约 0.3 MB/s，两边时钟相差约 3 ms。结论写进 ADR-0004 的“待验证”。测试步骤改为两边路由器只监听本机地址、关闭组播寻找（容器网络里还有别的队），并说明怎样测链路的真实流量。

### 2026-11-20

- **AMCL 激光模型（仿真）**：`nav2_sim.yaml` 原来用 Nav2 默认的激光模型（`sigma_hit` 0.2、`z_hit` 0.5、`z_rand` 0.5）。对没有噪声的仿真激光雷达来说太宽松，AMCL 在离真实位置 10 cm 左右的地方就停住了。把 Task 1 的地图和场地真值对齐后确认，地图本身是准的。现在改为 `sigma_hit` 0.08、`z_hit` 0.9、`z_rand` 0.1，定位检查的上限保持 0.10 m。
- **定位检查的诊断信息**：每个目标点多记录误差方向（地图坐标和机器人坐标）、AMCL 自报的标准差，以及原地更新 10 次后的误差（5.6 节）。
- **Task 2B 重定位**：规则书第 4 章说 Task 2A 到 2B 之间不重新摆放机器人，6.5 节又说组织方会把机器人挪到预定义的 Task 2B 起点，所以两种情况都支持：
  - `system_manager` 新参数 `task2b_start_pose_ids` 里列出的机器人，按 `localization.task2b_start_poses` 里的起点重定位；
  - 其余机器人用自己当前的位姿估计重定位；
  - 原来会把机器人重置回 Task 2A 的起点，robot_1 则改用全局定位。

  官方 Task 2B 起点公布前，开发配置用起始区和交接位置占位（`task2b_robot_1..4`）。
- **重定位的扫描匹配门槛（仿真）**：从 0.6 提高到 0.85。一台被搬走的机器人，在旧位置的位姿提示上也能匹配到 0.6 左右，原来的门槛会把这个错误位姿当成定位成功。
- **机器人和边缘节点分开部署（[ADR-0004](docs/decisions/0004-edge-node-deployment.md)）**：
  - `task1.launch.py` 新增 `side:=edge|robots`，演练脚本新增 `--split`，两侧分开启动；
  - `tools/edge_link.sh` 不需要 root，在本机模拟机器人和边缘节点之间的网络（延迟、丢包、带宽）；`tools/edge_traffic.py` 测量跨两侧的流量；
  - `detection_recorder` 改到机器人一侧运行（它用原始相机图像）；
  - 分开部署时 SLAM 在 robot_1 上运行（新节点 `slam_runner`，由边缘节点上的 `map_manager` 启停）：Task 1 中 robot_1 的 `map -> odom` 不再经过网络；
  - 加入 `rmw_zenoh_cpp`：跨机器部署用 Zenoh。CycloneDDS 的默认配置会把机器人本机的相机图像以组播发到网络上。（2026-12-08 起组织方的共用实机上改用 CycloneDDS 团队域，见 ADR-0004 修订。）
- **Task 2B 指令链路**（PR #1）：新包 `edgeai_mission_interpreter`（规则基线解释器，`/edge/submit_mission`）和 `edgeai_rescue_coordinator`（计划验证器、依赖调度库），`tools/task2b/` 的 Mock 验收。
- **断网和跨机器测试**：`tools/edge_link.sh --outage START:SECONDS` 在模拟链路上断网；演练脚本新增 `--robots-elsewhere`（只启动边缘一侧，打印另一台机器上启动机器人的命令）；`docs/edge_node_test_plan.md` 是在组织方 GPU 容器上的测试步骤。
- **断网宽限期**（`config/interface_runtime.yaml` 的 `link_loss_grace_s`，20 s）：运动阶段机器人状态晚到时，`system_manager` 先只记警告，超过宽限期才急停；原来晚到 1 s 就锁存急停，实机上一次短暂断网就会结束整场比赛，而机器人自己 1 s 后已经停车。这些检查改用墙钟定时器。见 ADR-0004。
- **HANDOVER 冻结重试**：进入 HANDOVER 时，`system_manager` 只等 3 s 让所有机器人确认已停下，再冻结地图。在 Task 1 时限处切换时，机器人可能还在刹车，等不到确认就跳过了冻结，而且不会再试，HANDOVER 就一直停着。现在等所有机器人确认后会自动重试冻结（至多每 5 s 一次）。
- **实机接入清单**（`docs/real_robot_checklist.md`）和检查工具 `tools/robot_preflight.py`：列出驱动必须提供的话题和坐标系、要标定的硬件参数、按仿真调过要重标的参数、官方参数和第一次上机的顺序；工具在运行中的机器人上逐项检查。
- **演练脚本**：
  - 新增 `--task2b stay|reposition`，在 Task 2B 里再跑一遍定位检查（5.6 节）；
  - 只用两台机器人时，不再传空的 `waiting_robots:=` 参数（`ros2 launch` 会拒绝这个参数）；
  - 中途出错的运行不再报告通过。

### 2026-11-19

- **3–4 台机器人的交接**：演练脚本新增 `--robots 3|4`。robot_3、robot_4 在 Task 1 期间停在场外，交接时被摆到 `handover_robot_3/4`，进入 Task 2A 时所有机器人一起重定位。
- **交接后的定位检查**：新增 `--check-localization N`，每台机器人开到 N 个随机目标点，用 Gazebo 真实位姿比较定位误差（`tools/localization_check.py`，5.6 节）。
- **练习场地生成器**：在交接位置周围留出原地转向的空间（半径 0.41 m）。
