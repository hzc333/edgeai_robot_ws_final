# 实机接入清单

本仓库目前只在 Gazebo 里运行过。这份清单列出仿真里默认成立、换到实机必须测量、标定或决定的事项，以及第一次上机的顺序。组织方的实机环境（2026-12-08 的 Robot Deployment Guide 和 2026-12-11 的学生环境发布版）见 `real_robot_deploy.md` 第 0 节：每台车上由组织方运行硬件栈（里程计、传感器、速度适配器），每台车在自己的 ROS 域，本系统经 `organizer_bridge` 接入。

硬件（规则书 2.1）：差速底盘，Phidgets 4A DC 电机控制器和 VINT Hub，Pololu 50:1 电机带 64 CPR 编码器（规则书注释为输出轴每转 3200 计数，去年的参考实现用 48×64=3072），BaneBots 3 7/8 英寸轮，Intel RealSense D435i，SLAMTEC RPLIDAR（A1），Phidgets IMU，Intel NUC11 加 GT 1030。

## 1. 驱动必须提供的接口

机器人上的软件栈（`robot_stack.launch.py`：安全看门狗、`robot_agent`、Nav2、定位、目标检测）只依赖下面这些话题和坐标系。驱动给出的名字不同时，用重映射对齐，不改软件栈。

| 话题 | 类型 | 坐标系 | 仿真中的值 | 要求 |
|---|---|---|---|---|
| `/robot_N/scan` | `sensor_msgs/LaserScan` | `robot_N/lidar_link` | 10 Hz，360 点，0.15–12 m | 至少 5 Hz，覆盖 360° |
| `/robot_N/odom` | `nav_msgs/Odometry` | `robot_N/odom` → `robot_N/base_footprint` | 50 Hz | 至少 15 Hz（组织方的里程计约 20 Hz，有的车略低于 20 Hz）；同时发布同名 TF |
| `/robot_N/camera/image` | `sensor_msgs/Image` | `robot_N/camera_optical_frame` | 30 Hz，640×480 RGB | 至少 10 Hz；光学坐标系（x 右、y 下、z 前）。实机是 RealSense 的 `camera/color/image_raw`，见下文 |
| `/robot_N/camera/camera_info` | `sensor_msgs/CameraInfo` | 同上 | 与图像同步 | 内参非零，尺寸与图像一致。实机是 `camera/color/camera_info` |
| `/robot_N/cmd_vel` | `geometry_msgs/Twist` | — | 驱动订阅 | 只有 `safety_watchdog` 发布（ADR-0003） |

- **TF**：`robot_N/base_footprint` 是两个驱动轮轴中点在地面上的投影（ADR-0002）。`robot_state_publisher` 按 URDF 发布 `base_footprint` 到 `lidar_link`、`camera_optical_frame` 的静态变换，帧名都带 `robot_N/` 前缀。
- **驱动自己要有命令超时**：看门狗门控时以 20 Hz 发零速度；但看门狗进程本身挂掉时没有人再发零速度。共用车上 `organizer_bridge` 在看门狗停发 0.5 s 后补发一次零速、退出时也发零速；组织方的速度适配器自己有没有超时还不知道，要实测（`real_robot_deploy.md` 第 8 节）。Gazebo 会一直执行最后一条命令，仿真测不到这一点。
- **共用车上的驱动**（`hardware:=organizer`，默认）：组织方的硬件栈发布 `/odom`、`/lidar/scan`、`/realsense/color/{image_raw,camera_info}`，速度适配器订阅 `/cmd_vel`（开环占空比），都在该车自己的 ROS 域、不带前缀。`organizer_bridge` 把它们转成上表的 `/robot_N/...` 话题和带前缀的坐标系，放进本系统的团队域；`robot_state_publisher` 按 URDF 给出传感器坐标系。车上不能再跑 `base_driver` 或别的里程计。
- **没有组织方硬件栈的车**（`hardware:=robp|none|fake`）：`base_driver` 在 `robp_phidgets` 上提供 `cmd_vel` 速度闭环、`odom` 和 TF、命令超时（0.5 s），`robot_drivers.launch.py` 启动驱动并把绝对话题重映射到 `/robot_N` 下（见该包 README 第 7 节）。
- **实机上的相机**：图像到本系统里是 `/robot_N/camera/color/image_raw`、`camera/color/camera_info`，帧名 `camera_color_optical_frame`（共用车上由桥改写）。`robot_N/camera_optical_frame` 由 URDF 按相机安装参数给出，`target_detector` 用 `image_frame_id:=camera_color_optical_frame` 接收，发布的观测在 `robot_N/camera_optical_frame` 下。`real_robot.launch.py detector:=true` 按这些名字启动检测。
- **深度图和点云**：目前软件栈不用（`use_depth: false`）。IMU 话题也没有节点使用。
- 检查方法：`tools/robot_preflight.py --robot robot_N`（第 8 节）。

## 2. 要测量和标定的硬件参数

| 项目 | 现在的值（文件） | 怎么做 |
|---|---|---|
| 轮半径、轮距、每转计数（只用于 `hardware:=robp`；共用车由组织方的里程计和开环速度适配器决定） | URDF 0.049 m、0.300 m（`edgeai_robot_real.urdf.xacro`）；`base_driver` 0.04921 m、0.30 m、3072 | 直行 2 m 量实际距离修正轮半径；原地转 10 圈量角度修正轮距；先确认每转计数（3072 还是 3200）。用 `tools/base_calibration.py` 的 `ticks`、`straight`、`rotate` 三步（手推，`real_robot_deploy.md` 第 5 节），结果写进 `config/real_robot/<robot_id>_base_driver.yaml`；URDF 同步更新 |
| 速度环（只用于 `hardware:=robp`；共用车由组织方的里程计和开环速度适配器决定） | `base_driver` 的 `feedforward_duty_per_radps` 0.048、`static_duty` 0.04、`kp` 0.02、`ki` 0.15 | 架空车轮跑 `tools/base_calibration.py duty`（占空比扫描，拟合 `static_duty` 和前馈）；再落地看 `odom` 速度跟随 `cmd_vel` 的误差和振荡调 `kp`、`ki` |
| 车体轮廓 | 轴前 0.115 m、轴后 0.315 m、半宽 0.175 m | 实测外形（含线缆、凸出件）。轮廓在多个文件里各有一份，要一起改，见下表 |
| LiDAR 安装 | `lidar_link` (0.0125, 0.080, 0.155)，朝前（URDF 的模型值，没在实车上核对过） | 量位置；车正前方 0.5 m 放一个东西，preflight 的 `nearest` 一行应在 0° 附近（在左边应为 +90°），不对就是朝向错了。实测值写进 `config/real_robot/<robot_id>_lidar.yaml`（`lidar_x/y/z`、`lidar_yaw`）。组织方驱动的 `range_min` 只有 0.05 m，车体挡住的角度都会变成近处的返回点、碰撞监视器会一直停车：preflight 的 `self` 检查报出这些扫描角度，写成同一文件的 `scan_mask_deg`，桥把这些光束标成无效 |
| 相机安装 | 仿真 `camera_link` (0.0875, 0, 0.100)，上仰 15°；实机默认取组织方 `frames_launch.xml` 的 (0.090, 0.0175, 0.105)，水平（`real_robot.launch.py` 的 `camera_x/y/z/pitch`，从 `base_footprint` 量） | 量位置和俯仰角，写进 `config/real_robot/<robot_id>_camera.yaml`（`real_robot_deploy.md` 第 4 节）。组织方的 `base_link` 按它驱动的转动中心理解为轴中点，需确认。D435i 的彩色光心在 `camera_link` 侧面约 1.5 cm：在一台车上用 `camera_tf:=true` 启动，`ros2 run tf2_ros tf2_echo camera_link camera_color_optical_frame` 读出偏移，加到 `camera_y`。水平安装、离地 0.10 m 时，0.75 m 以内看不全中心高 0.35 m 的标记；最终比赛的标记高度公布后复核俯仰角（`edgeai_robot_description/README.md`） |
| 相机内参 | 仿真的理想针孔 | 用 RealSense 出厂内参（`camera_info`，848×480）；`tools/robot_preflight.py` 检查分辨率和 `camera_info` 一致；必要时自己标定 |
| 电机极限 | 0.30 m/s、1.00 rad/s，加速度 0.5、1.5（DiffDrive 插件，开发值） | 测实际最大速度和加速度；比赛限速由看门狗按 `motion.*` 执行 |
| 质量、惯量、IMU 位置 | 占位值 | 称重、实测（只影响仿真，软件栈不用） |

车体轮廓的所有副本（改轮廓时全部同步）：

| 文件 | 用途 |
|---|---|
| `src/edgeai_robot_navigation/config/nav2_sim.yaml` | 局部、全局代价地图的 `footprint`，碰撞监视器的 StopZone/SlowZone 多边形 |
| `src/edgeai_robot_navigation/edgeai_robot_navigation/peer_footprints.py` | 其他机器人轮廓的默认值（启动时由代价地图参数覆盖） |
| `src/edgeai_robot_bringup/edgeai_robot_bringup/robot_agent.py` | `FOOTPRINT_REAR_X` 等，救援直行和脱困判断；`TURN_ZONE_*`、`ZONE_MIN_POINTS` 是碰撞监视器转向多边形和 `min_points` 的副本，改 StopZone 时一起改 |
| `src/edgeai_task_coordinator/edgeai_task_coordinator/model.py` | 救援协调的车体尺寸 |
| `src/edgeai_task_coordinator/tools/run_simulation.py`、`tools/localization_check.py` | 演练和检查工具 |

## 3. 按仿真调过、实机要重标的软件参数

仿真里的传感器没有噪声，里程计几乎不打滑，下面这些值都是对着仿真调的：

| 参数 | 仿真值 | 位置 | 说明 |
|---|---|---|---|
| AMCL 激光模型 `sigma_hit`、`z_hit`、`z_rand` | 0.08、0.9、0.1 | `nav2_sim.yaml` | 无噪声 LiDAR 才能这么紧；RPLIDAR A1 有测距噪声和反光材料的异常点，先回到 Nav2 默认（0.2、0.5、0.5）再收紧，用定位误差和 AMCL 自报的标准差判断 |
| AMCL 运动噪声 `alpha1`–`alpha5` | 0.05 … 0.2 | `nav2_sim.yaml` | 按实测里程计误差设定（直行和转圈测试的残差） |
| 重定位扫描匹配门槛 `scan_match_min_ratio` | 0.85 | `nav2_sim.yaml` 的 `localization` | 仿真中正确位姿 0.96–1.00、错误位姿 0.31–0.66。实机先在已知正确位姿上测匹配度分布，再定门槛；太高会拒绝正确位姿，太低会接受错位 |
| 收敛标准差 `convergence_max_xy_std_m`、`_yaw_std_rad` | 0.10、0.10 | `localization.py` 参数 | 实机 AMCL 标准差更大时要放宽 |
| `robot_agent` 的 `tf_stale_s`、`sensor_timeout_s` | 0.5 s、1.0 s | `robot_agent.py` 参数 | 实机 LiDAR 频率更低（A1 约 5.5–10 Hz） |
| 救援直行速度 `rescue_straight_speed_mps` | 0.08 | `robot_agent.py` 参数 | 低速时电机死区可能让车不动 |
| 碰撞监视器 StopZone/SlowZone | 见 `nav2_sim.yaml` | `collision_monitor` | 按实测轮廓和刹车距离重定 |
| SLAM 参数 | `src/edgeai_exploration/config/slam.yaml` | — | 换成 A1 的扫描频率、点数和量程后重新验证建图 |
| 摄像头覆盖模型 | 视场 50°、距离 2.0 m | `edgeai_exploration/coverage.py` | 按实际能稳定识别标记的距离和视场设定 |
| 检测参数 | ArUco 字典、标记边长来自配置 | `config/competition_parameters.yaml`；测试场地 `config/arenas/test_arena.yaml` | 官方公布后填入；测试场地用 `tools/marker_probe.py` 认出字典和 ID（`real_robot_deploy.md` 第 6 节）；在比赛照明下测识别距离和误检 |

导航参数文件叫 `nav2_sim.yaml`；实机的值在 `edgeai_robot_navigation/config/nav2_real.yaml` 里逐项覆盖它（`robot_stack.launch.py nav_profile:=real`）。现在放的是第一次上机的起始值：AMCL 运动噪声和激光模型回到 Nav2 默认值，`scan_match_min_ratio` 0.7，收敛标准差 0.15。上表其余项（StopZone、SLAM、扫描频率相关的超时）仍是仿真值，上机测完再写进这个文件，仿真的值保持不动。

## 4. 官方参数（`config/competition_parameters.yaml` 的 `official`）

`run_mode:=competition` 只用 `official` 的值；下面这些为空时系统拒绝离开 PREPARATION：

- `aruco.dictionary`、`aruco.marker_size_m`、`aruco.id_mapping`
- `rescue.geometry_version`、`rescue.position_tolerance_m`、`rescue.normal_dwell_s`、`rescue.cooperative_dwell_s`
- `motion.max_linear_speed_mps`、`motion.max_angular_speed_radps`
- `timing.task1_s`、`timing.task2a_s`、`timing.task2b_s`

还要填但不阻止运动的：场地尺寸和起始区坐标系（`arena.*`）、起点（`localization.start_poses`）和 Task 2B 起点（`localization.task2b_start_poses`）、是否允许操作员给位姿提示、标记安装方式和高度、救援区规则、各阶段时长、重置规则、Task 2B 的语言和模型资源限制。规则冲突和待定项见 `rule_assumptions_and_tbd.md`。

## 5. 网络、时钟和边缘节点（ADR-0004）

- 本系统的所有进程用同一个团队域（例如 42，不能是任何一台车的域 0、2、3、5）和 CycloneDDS，`CYCLONEDDS_URI` 指向 `config/real_robot/cyclonedds_team.xml`（组播只用于发现），见 `real_robot_deploy.md` 第 3 节。桥要同时连组织方的 CycloneDDS 域，所以这次不用 Zenoh；不要用 CycloneDDS 的默认配置跨机器运行。
- 每台机器人和边缘节点用 chrony 同步到同一个时间源（偏差几毫秒以内）；`tools/robot_preflight.py` 在边缘节点上运行时会检查消息时间戳和本机时钟的差。
- 实机上 `use_sim_time:=false`（各启动文件和节点参数）。
- 启动分两侧：边缘节点 `task1.launch.py simulation:=false side:=edge`，每台机器人 `side:=robots robot:=robot_N`，都用同一个 `run_id`（`real_robot_deploy.md` 第 6 节）。Task 1 的 SLAM 在 robot_1 上运行（`slam_runner`）。
- 测试场地的标记和起点写在 `config/arenas/test_arena.yaml`，每台机器都加同一个 `arena_file:=arenas/test_arena.yaml`；有一台没加，它的检测或起点就和别的机器不一致。
- Task 2B 的解释器默认每条指令先交本地模型：边缘节点上先运行 llama-server；只测链路时启动边缘节点前设 `EDGEAI_MODEL_MODE=stacked`。
- 一次启动报错退出后先用 `ps` 找它留下的节点（如 `slam_runner`、`slam_toolbox`）并停掉，同名旧节点会让新的 SLAM 配置失败。
- 通信中断时，看门狗 1 s 收不到边缘心跳就停车（ADR-0003）；实机上要试一次拔网线。

## 6. 安全

- 物理急停按钮先于一切软件检查可用（规则书 7.4）。
- 第一次运动时把限速调低：启动时加 `max_linear_cap_mps:=0.1 max_angular_cap_radps:=0.3`（`robot_stack.launch.py` 和 `task1.launch.py` 都有，看门狗和 Nav2 一起生效，只能调低、不会调高 `motion.*`，不用改配置文件），确认看门狗限速有效再逐步提高。
- 确认 `cmd_vel` 只有看门狗一个发布者；开发时的手动控制走 `cmd_vel_manual`，只在 `development` 模式下生效。
- 确认停掉看门狗进程后驱动在超时内停车（第 1 节）。
- 软件急停：`/competition/estop` 触发后所有机器人停车，且不会自动恢复运动。

## 7. 第一次上机的顺序

12 月 12、13 日两个测试时段按时间排好的命令和通过标准见 `real_robot_test_days.md`。

每一步通过后再做下一步；单台机器人做完前不要上多台。

1. `uname -m` 确认架构，装好本仓库（`real_robot_deploy.md` 第 2 节）。组织方的硬件栈运行、车上 `/odom` 有数据后，按第 4 节启动 `real_robot.launch.py`：桥对 `/odom`、`/lidar/scan`、图像都打出 `receiving`，`tools/robot_preflight.py --robot robot_1` 全部通过（机器人静止、周围 0.5 m 内没有东西）。把桥日志里组织方的静态 TF 和 URDF 对一下（LiDAR、相机位置，`base_link` 是否在轴中点）；LiDAR 的朝向和车体遮挡按第 2 节的 LiDAR 安装一行先处理好，后面的建图、定位和碰撞监视都靠它。
2. 架空车轮或在空地上，低速限速下（`max_linear_cap_mps:=0.1 max_angular_cap_radps:=0.3`，第 6 节）用开发模式手动控制，确认转向、方向和停车；停掉看门狗、再停掉桥，确认车都停住（速度适配器的超时）。
3. 量相机安装位置写进 `config/real_robot/<robot_id>_camera.yaml`，重新运行 preflight，提交进仓库。共用车的轮径、轮距由组织方的里程计决定（名义值），开一段直线和原地转一圈，记下 `/odom` 的偏差（`tools/base_calibration.py` 只用于 `hardware:=robp`）。
4. 检查 LiDAR 朝向和遮挡、相机内参和俯仰角；用 `tools/marker_probe.py` 认出场地标记的字典和 ID，写进场地文件；在 1–2 m 处识别一个标记，核对检测位置。
5. 单机 SLAM：手动开一圈，保存地图，看墙是否直、闭环是否正确。同时录一份输入，之后离线反复调参（`src/edgeai_exploration/README.md` 的“录包和离线建图”）。
6. AMCL：在已知起点重定位，测扫描匹配度分布，定 `scan_match_min_ratio`；开到几个点，对比实测位置，调激光模型和运动噪声。
7. 单机导航：低速开到目标点，检查碰撞监视器停车距离和原地转向余量。
8. 边缘节点分开部署（第 5 节）：preflight 的时钟检查通过，再用整套启动（`real_robot_deploy.md` 第 6 节，边缘节点加 robot_1，低速限速）跑单机 Task 1。
9. 第二台机器人：分别 preflight，再跑双机 Task 1、交接和 Task 2A。

## 8. 检查工具

```bash
pixi run bash -c 'source install/setup.bash && python tools/robot_preflight.py --robot robot_1'
```

检查话题和类型、频率、坐标系名、`base_footprint` 到 LiDAR 和相机的 TF、里程计 TF 是否在更新、LiDAR 是否覆盖一周且大部分光束有返回、碰撞监视器的停车区里有没有返回点（`self`：车静止在空地上时就是车体遮挡，给出要写进 `scan_mask_deg` 的扫描角度；同时报出最近返回点在 `base_footprint` 里的方位，用来核对 LiDAR 朝向）、`camera_info` 内参和图像尺寸、`cmd_vel` 有驱动订阅且只有看门狗发布、消息时间戳和本机时钟的差（在边缘节点上运行时即时钟同步检查；经 Wi-Fi 运行时加 `--camera none`，不把相机图像拉过来）。有失败项时退出码为 1；`--json` 另存报告，仿真里加 `--use-sim-time`。

其他现场工具：

- `tools/marker_probe.py --robot robot_N`：认出相机看到的标记用的是哪个 ArUco/AprilTag 字典和哪些 ID，输出场地文件的 `aruco` 配置（`real_robot_deploy.md` 第 6 节）。
- `tools/base_calibration.py`：底盘标定（`real_robot_deploy.md` 第 5 节）。
- `tools/competition_operator.py`：整套启动后推进各阶段（`src/edgeai_system_manager/README.md`）。
