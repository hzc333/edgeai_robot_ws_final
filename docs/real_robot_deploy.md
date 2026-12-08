# 实机部署与底盘标定

第一次上机前在笔记本上准备好、上机时照着做的步骤。要测量和决定的事项见 `real_robot_checklist.md`；底盘驱动本身见 `src/edgeai_robot_bringup/README.md` 第 7 节。

组织方的四台机器人是全新安装的 Ubuntu 24.04，装好了传感器的 ROS 2 包（https://github.com/KTH-CAS-UAV/robp_robot，vt26 分支），传感器驱动不会自动启动，没有速度控制和里程计。登录方式见组织方的说明（机器人标签）；登录由队员完成，账号密码不写进仓库。

## 1. 机器人和 robot_id

每台实体机器人固定对应一个 `robot_1`～`robot_4`，整个比赛期间不换：标定文件按 `robot_id` 存放（`config/real_robot/<robot_id>_base_driver.yaml`），文件第一行记着实体机器人的名字（`tools/base_calibration.py --name`）。

## 2. 在机器人上安装本仓库

```bash
git clone https://github.com/hzc333/edgeai_robot_ws_final.git edgeai_robot_ws
cd edgeai_robot_ws
pixi install        # 需要联网；环境约 6 GB（含 Gazebo 等仿真用包）
pixi run build
```

Pixi 本身按 https://pixi.sh 的说明安装。环境下载量大，机器人只在预约时段能用：第一次上机要留出下载和编译的时间，或者提前确认 KTH-IoT 的下载速度。

Pixi 环境的激活脚本会去掉系统 ROS（`/opt/ros`）的路径（`tools/pixi_activate.sh`），所以组织方的驱动和本仓库的节点放在**两个终端**里启动，见第 4 节。

## 3. 中间件：所有进程一致

同一网络里的所有 ROS 进程（机器人上组织方的驱动、本仓库的节点、边缘节点、笔记本）必须用同一种 RMW 和同一个 `ROS_DOMAIN_ID`，否则彼此看不见。本仓库的 Pixi 环境默认 `rmw_cyclonedds_cpp`、`ROS_DOMAIN_ID=0`（`pixi.toml`），环境里也有 `rmw_fastrtps_cpp` 和 `rmw_zenoh_cpp`。

组织方建议在 KTH-IoT 上用 Fast DDS Discovery Server，并说正在确认机器人到边缘节点的 Wi-Fi 是否可行；确认前两种方案都备着：

- **Fast DDS Discovery Server（组织方建议）**：每个终端设 `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`、`ROS_DISCOVERY_SERVER=<服务器地址>:11811`、相同的 `ROS_DOMAIN_ID`；在一台机器上运行 `fastdds discovery --server-id 0 --port 11811`。用 `ros2 topic list` 等命令行工具时再设 `ROS_SUPER_CLIENT=true`，否则它看不到所有话题。
- **Zenoh（ADR-0004）**：每台机器运行 `rmw_zenohd`，机器人上的路由器连边缘节点的路由器，所有进程设 `RMW_IMPLEMENTATION=rmw_zenoh_cpp`。组织方的驱动所在的环境也要有 `rmw_zenoh_cpp`。

## 4. 启动顺序（一台机器人）

终端 1，组织方的驱动（在它们安装的环境里；装在系统 ROS 时先 `source /opt/ros/jazzy/setup.bash`）：

```bash
cd ~/edgeai_robot_ws/src/edgeai_robot_bringup/launch
ros2 launch robot_drivers.launch.py robot_id:=robot_1
```

`robot_drivers.launch.py` 只用 `launch` 和 `launch_ros`，不需要本仓库的环境；它把 `robp_phidgets` 的绝对话题（`/motor/...`、`/imu/...`）重映射到 `/robot_1` 下，编码器 50 Hz，LiDAR 坐标系 `robot_1/lidar_link`；RealSense 发布 `/robot_1/camera/color/image_raw` 和 `camera_info`（只开彩色流，`camera_depth:=true` 加对齐的深度图；`camera:=false` 不启动相机；接了多台 RealSense 时用 `camera_serial:=` 选）。驱动和本仓库在同一个环境里时，可以省掉终端 1，第 2 步改用 `hardware:=robp`。

终端 2，本仓库（`pixi shell` 后 `source install/setup.bash`）：

```bash
ros2 launch edgeai_robot_bringup real_robot.launch.py robot_id:=robot_1 hardware:=none
python tools/robot_preflight.py --robot robot_1      # 另开终端；检查 RealSense 的话题和帧名
```

`real_robot.launch.py` 启动 `robot_state_publisher` 和 `base_driver`，自动读取 `config/real_robot/robot_1_base_driver.yaml`（有的话）。相机安装位置（从 `base_footprint` 量，见清单第 2 节）取该车的相机文件（见本节末尾），没有时取组织方的安装值，也可以用 `camera_x`、`camera_y`、`camera_z`、`camera_pitch` 临时给；探索用的机器人加 `detector:=true` 启动目标检测。之后软件栈用下面的命令启动（`nav_profile:=real` 加上实机导航参数 `nav2_real.yaml`）。第一次运动前把限速调低：命令后加 `max_linear_cap_mps:=0.1 max_angular_cap_radps:=0.3`（清单第 6 节）。

```bash
ros2 launch edgeai_robot_bringup robot_stack.launch.py robot_id:=robot_1 use_sim_time:=false \
  nav_mode:=amcl nav_profile:=real
```

单台机器人的建图、定位和导航测试按上面分开启动；比赛用的整套启动见第 6 节。

相机安装位置量好后写进 `config/real_robot/<robot_id>_camera.yaml`（键 `camera_x`、`camera_y`、`camera_z`、`camera_pitch`，可以只写量过的几项），和底盘标定文件一样提交进仓库；`real_robot.launch.py` 和第 6 节的整套启动都会读它，启动参数给了的项优先。

## 5. 底盘标定（tools/base_calibration.py）

驱动（终端 1）运行时，在终端 2 依次执行；每一步把结果合并写进 `config/real_robot/<robot_id>_base_driver.yaml`，下次启动 `real_robot.launch.py` 时生效。前三步用手推，不驱动电机：

| 步骤 | 准备 | 命令 | 得到 |
|---|---|---|---|
| 1 | 架空机器人，在一个轮子上做记号 | `python tools/base_calibration.py ticks --robot robot_1 --name <标签名> --turns 10` | `ticks_per_rev`（确认 3072 还是 3200） |
| 2 | 地上贴 2 m 直线，机器人放在起点 | `python tools/base_calibration.py straight --robot robot_1 --distance 2` | `wheel_radius_m` |
| 3 | 在地上标出机器人朝向 | `python tools/base_calibration.py rotate --robot robot_1 --turns 3` | `wheel_separation_m` |
| 4 | 架空机器人，两轮能自由转；**停掉 `base_driver`**（只启动终端 1） | `python tools/base_calibration.py duty --robot robot_1` | `static_duty`、`feedforward_duty_per_radps` |

- 每一步按提示按回车开始和结束。第 2 步两轮计数相差超过 3% 时会提示重推；第 3 步两轮同向转时会提示。
- 第 4 步从占空比 0.02 扫到 0.30，每档 2 s，机器人会全速空转一会儿；扫完或 Ctrl-C 时停转，工具意外退出时电机板 0.5 s 后自己停。有别的节点在发占空比（例如 `base_driver`）时工具拒绝运行。
- 标完后启动 `real_robot.launch.py` 和看门狗，低速落地开一段，看 `/robot_1/odom` 的速度是否跟随 `cmd_vel`，振荡就减小 `kp`、`ki`（写进同一文件）。
- 标定文件提交进仓库（一台机器人一个文件）。

## 6. 整套比赛启动（边缘节点 + 每台机器人）

`task1.launch.py simulation:=false` 把整套系统分到各台机器上：边缘节点一个 `side:=edge`，每台机器人一个 `side:=robots robot:=robot_N`。所有机器用同一个 `run_id`、同样的 `scenario:=midterm rescue:=frozen`，中间件按第 3 节设好，时钟用 chrony 同步（`real_robot_checklist.md` 第 5 节）。

机器人一侧启动的内容：

- 硬件：`real_robot.launch.py`（`robot_state_publisher`、`base_driver`，读该车的标定文件和相机文件）。`hardware:=none`（默认）表示组织方的驱动已经按第 4 节在终端 1 里运行；驱动装在本仓库的环境里时用 `hardware:=robp`。
- 软件栈：看门狗、`robot_agent`、Nav2（`use_sim_time:=false`、`nav_profile:=real`），等地图和 TF 就绪后才启动（门控最多等 600 s，所以机器人可以比边缘节点先启动）。
- robot_1：SLAM（`slam_runner`，由边缘节点的 `map_manager` 启停）、地图坐标系 `robot_1/arena_odom`。
- 探索的两台（robot_1、robot_2）：目标检测（RealSense 话题）和检测记录，记录写在机器人本机的 `runs/<run_id>/detections`。
- `parked_robots:=robot_3,robot_4` 时，这两台在起点停着等 Task 2A。

先生成一个 `run_id`，在每台机器上都用它：

```bash
run_id=run-$(date -u +%Y%m%dT%H%M%SZ)-$(openssl rand -hex 4)
```

边缘节点（`pixi shell` 后 `source install/setup.bash`）：

```bash
ros2 launch edgeai_system_manager task1.launch.py simulation:=false side:=edge \
  scenario:=midterm rescue:=frozen parked_robots:=robot_3,robot_4 run_id:=$run_id \
  run_mode:=development
```

每台机器人（先按第 4 节在终端 1 启动组织方的驱动，`robot_N` 换成该车）：

```bash
ros2 launch edgeai_system_manager task1.launch.py simulation:=false side:=robots robot:=robot_N \
  scenario:=midterm rescue:=frozen parked_robots:=robot_3,robot_4 run_id:=$run_id \
  run_mode:=development
```

测试场地的标记和起点和开发值不同时，所有机器都加 `arena_file:=arenas/test_arena.yaml`（见下面的“测试场地”）。只上两台时去掉 `parked_robots`。前几次运行在机器人那条命令后加 `max_linear_cap_mps:=0.1 max_angular_cap_radps:=0.3` 限速。起点：地图坐标系是场地坐标系，原点在场地左下角，机器人按 `config/competition_parameters.yaml` 的 `start_poses` 摆放（`midterm_robot_1` (0.5, 0.5)、`midterm_robot_2` (1.2, 0.5)、`start_robot_3` (1.9, 0.5)、`start_robot_4` (2.6, 0.5)，都朝 +y），3 m × 3 m 的测试场地放得下；位置不同时改场景文件里的值。

### 测试场地：标记和起点

开发值里的标记是中期的（`DICT_4X4_50`、边长 0.16 m、ID 1 = S1、ID 2 = C1），别的字典读不出来，别的 ID 不会变成目标。测试场地的值写进 `config/arenas/test_arena.yaml`（只写和开发值不同的项；ID 表、起点表写了就整张替换），整套启动加 `arena_file:=arenas/test_arena.yaml`，边缘节点和每台机器人都要加。单独启动别的 launch 或工具时改用环境变量 `EDGEAI_DEVELOPMENT_ARENA=<文件>`。这个文件只换开发值，官方值和 `competition` 模式不受影响。

不知道标记用哪个字典时，相机运行着，把镜头对着标记（0.5–2 m，一次一个或几个都行）：

```bash
python tools/marker_probe.py --robot robot_1 --marker-size 0.16
```

它把所有常见的 ArUco/AprilTag 字典都试一遍，输出字典名、看到的 ID 和一段可以贴进场地文件的 `aruco` 配置；`target_id` 和类型（普通/协作）按组织方的说明填。边长量黑色方块、不含白边。

各阶段由操作员命令推进（`src/edgeai_system_manager/README.md`），在边缘节点上：

```bash
python tools/competition_operator.py status --run-id $run_id
python tools/competition_operator.py start --run-id $run_id     # 之后 handover、task2a、freeze、task2b、finish
```

Stage 1 冻结（`finalize`）后，提交包在边缘节点的 `runs/$run_id/task1/`：`map.pgm`、`map.yaml`、`targets.csv`、`robots.csv`（决赛规则书第 7 节）。Stage 2、3 结束时调用 `ros2 service call /edge/export_rescue_results std_srvs/srv/Trigger '{}'` 导出，文件在 `runs/$run_id/rescue/frozen/<证据目录>/stage2`、`stage3`（`docs/stage3_rescue_integration.md`）。

Task 2B 的解释器默认每条指令先交本地模型（`model_veto`），边缘节点上要先运行 llama-server（`src/edgeai_mission_interpreter/README.md`）；只测链路时在启动边缘节点前设 `EDGEAI_MODEL_MODE=stacked`。

一次启动失败退出后，先 `ps` 看有没有它留下的节点（例如 `slam_runner` 和它启动的 `slam_toolbox`），停掉再重启：同名的旧节点会让新的 SLAM 配置失败。

## 7. 不接机器人的演练

笔记本上用假电机板走一遍第 4、5 节（`fake_motor_board` 与 `robp_phidgets` 话题、消息相同）：

```bash
ros2 launch edgeai_robot_bringup real_robot.launch.py robot_id:=robot_1 hardware:=fake
# 标定工具：只启动假电机板，再运行第 5 节的命令（duty 步骤可直接跑；手推步骤计数为 0）
ros2 run edgeai_robot_bringup fake_motor_board --ros-args -r __ns:=/robot_1
```

第 6 节的整套启动也可以在一台笔记本上用假电机板空跑，检查各节点能否启动（没有 LiDAR，所以地图出不来，机器人的软件栈停在地图门控前）：边缘节点那条命令照用，机器人那条加 `hardware:=fake`，每台机器人开一个终端。

## 8. 还没定的

- 组织方的驱动装在系统 ROS 还是他们自己的 Pixi 环境里（决定终端 1 怎么准备），以及 Wi-Fi 下用哪种中间件：建议直接问组织方。
- 相机：还没在实机上验证过。第一次上机时确认 RealSense 驱动装在组织方的环境里、图像 15 Hz、`robot_preflight.py` 通过，并按清单第 2 节量安装位置和彩色光心偏移。
