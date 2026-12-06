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

`real_robot.launch.py` 启动 `robot_state_publisher` 和 `base_driver`，自动读取 `config/real_robot/robot_1_base_driver.yaml`（有的话）。相机安装位置用 `camera_x`、`camera_y`、`camera_z`、`camera_pitch` 给（从 `base_footprint` 量，默认是组织方的安装值，见清单第 2 节）；探索用的机器人加 `detector:=true` 启动目标检测。之后软件栈用下面的命令启动（`nav_profile:=real` 加上实机导航参数 `nav2_real.yaml`）。第一次运动前按清单第 6 节把限速调低。

```bash
ros2 launch edgeai_robot_bringup robot_stack.launch.py robot_id:=robot_1 use_sim_time:=false \
  nav_mode:=amcl nav_profile:=real
```

比赛用的整套启动 `task1.launch.py` 目前只支持仿真（机器人一侧在 Gazebo 里启动、`use_sim_time` 固定为 true），实机的整套启动还没做；单台机器人的建图、定位和导航测试按上面分开启动。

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

## 6. 不接机器人的演练

笔记本上用假电机板走一遍第 4、5 节（`fake_motor_board` 与 `robp_phidgets` 话题、消息相同）：

```bash
ros2 launch edgeai_robot_bringup real_robot.launch.py robot_id:=robot_1 hardware:=fake
# 标定工具：只启动假电机板，再运行第 5 节的命令（duty 步骤可直接跑；手推步骤计数为 0）
ros2 run edgeai_robot_bringup fake_motor_board --ros-args -r __ns:=/robot_1
```

## 7. 还没定的

- 组织方的驱动装在系统 ROS 还是他们自己的 Pixi 环境里（决定终端 1 怎么准备），以及 Wi-Fi 下用哪种中间件：建议直接问组织方。
- 相机：还没在实机上验证过。第一次上机时确认 RealSense 驱动装在组织方的环境里、图像 15 Hz、`robot_preflight.py` 通过，并按清单第 2 节量安装位置和彩色光心偏移。
