# 实机部署

第一次上机前在笔记本上准备好、上机时照着做的步骤。要测量和决定的事项见 `real_robot_checklist.md`。

## 0. 组织方的实机环境（2026-12-08 的 Robot Deployment Guide，2026-12-11 的学生环境发布版）

- 四台共用的机器人：Grumpy、Bashful、Dopey、Happy（组织方 12-11 的材料里叫 Happy-wheels）。登录账号、密码和边缘节点地址见组织方的说明，由队员输入，**不写进仓库**。机器人的 IP 每次连热点后用 `hostname -I` 现场查。
- 每台车上由组织方启动自己的硬件栈（`~/robot_startup/robot_start.sh --all`，终端 R1）：Phidgets、RealSense、LiDAR、里程计、三个静态 TF 和速度适配器。话题都是绝对名、不带机器人前缀：`/odom`（约 20 Hz）、`/lidar/scan`、`/realsense/color/image_raw`、`/realsense/depth/...`、`/phidgets/...`；速度适配器订阅 `/cmd_vel`，按开环占空比驱动电机。组织方的通信桥（R2）把里程计用 HTTP 发到他们的边缘节点，并接收 PING/STOP。
- **每台车在自己的 ROS 域里**（`config/real_robot/robots.yaml`：Grumpy 5、Bashful 0、Dopey 3、Happy 2），用 CycloneDDS。这些域、组织方的 Pixi 环境（`~/dd2419_ws`）、`robot_startup`、`robot_bridge_ws` 都不能改；不能在车上再跑一套里程计或电机驱动，不能跑 Gazebo。
- 12-11 组织方发布了学生环境（`~/student_release_20261211`，已装在 Grumpy、Bashful、Happy 上；Dopey 没有）：每台车一个和硬件栈分开的 Pixi 环境 `~/student_ws`（ROS 2 Jazzy、SLAM Toolbox 2.8.3、Nav2 1.3.10，和本仓库 `pixi.lock` 里的构建相同），`deploy_student_v2.sh` 只部署一个普通的 ament_python 包，不跑 colcon，编译不了自定义接口。本仓库有 13 个包、含 ament_cmake 的接口包，属于他们指南里的“自定义 colcon 构建”：要和组织方商定一个只属于本队的流程。所以车上仍用本仓库自己的克隆和 Pixi 环境（第 2 节），先得到组织方同意；他们的邮件也允许自己的做法，只要不改共用环境。不碰 `~/student_ws` 和 `~/student_release_20261211`，不运行他们的 setup、cleanup 脚本。
- Happy 上组织方的硬件栈用 `~/robot_startup/bin/pixi`（包着一个旧版 pixi，并设 `CONDA_OVERRIDE_CUDA=12.4`），只给他们的 R1–R3 终端用。本仓库在车上的终端都是新开的 SSH 终端，用 `~/.pixi/bin/pixi`，不设 `CONDA_OVERRIDE_CUDA`，不把 `~/robot_startup/bin` 加进 `PATH`（本仓库的环境不需要 CUDA）。
- Dopey 没有在 12-11 的发布版里验收，测试时可能用不了。只有三台车时用 Grumpy、Bashful、Happy（robot_1、robot_2、robot_4），停车等 Task 2A 的只有 robot_4（`parked_robots:=robot_4`）。
- **每次用完车**（12-11 的邮件）：停掉本队的程序，代码和结果存到别处，把本队的文件从车上删掉，留给下一个队。本仓库在车上的一切（环境、编译结果、Pixi 包缓存、运行记录、ROS 日志）都在 `~/edgeai_robot_ws` 里，收尾时删这一个目录（第 4 节“结束和清理”）；组织方同意保留到下一个时段时才留着。
- 测试时组织方的做法是一台笔记本开带网络共享的 Wi-Fi 热点、机器人连上去；我们用手机热点，笔记本和车都连它（笔记本只有一张无线网卡，自己开热点就不能再上网）。决赛的网络由组织方事先配好。

**本系统怎么接上去**：每台车上 `real_robot.launch.py hardware:=organizer`（默认）启动 `organizer_bridge`，它同时加入该车的 ROS 域和本系统的**团队域**：把 `/odom` 转成 `/robot_N/odom` 加 `robot_N/odom -> robot_N/base_footprint` 变换，`/lidar/scan` 转成 `/robot_N/scan`（坐标系 `robot_N/lidar_link`），RealSense 彩色图和 `camera_info` 转成 `/robot_N/camera/color/...`；反方向把看门狗的 `/robot_N/cmd_vel` 发到车上的 `/cmd_vel`，看门狗停了 0.5 s 就补发一次零速，桥退出时也发零速。传感器的安装位置用本仓库的 URDF，组织方的静态 TF 在桥启动时打到日志里，现场对一下。`base_driver` 和 `tools/base_calibration.py` 只用于没有组织方硬件栈的车（`hardware:=robp|none|fake`）。

## 1. 机器人和 robot_id

`config/real_robot/robots.yaml` 写着哪台实体车是 `robot_1`～`robot_4`（默认按组织方表格的顺序：Grumpy、Bashful、Dopey、Happy）和它的 ROS 域。整个测试期间不换；要换就同时改 `robot_aliases.yaml`（Stage 3 指令里的车名）和相机文件。

## 2. 在机器人上安装本仓库

本仓库的 Pixi 环境只有 `linux-64`（x86_64）。12-11 组织方在 Grumpy、Bashful、Happy 上装好了同样只有 `linux-64` 的学生环境，这三台是 x86_64；别的车先用 `uname -m` 确认，是 `aarch64` 时环境装不上，改用第 4 节末尾的备用方案。

```bash
git clone https://github.com/hzc333/edgeai_robot_ws_final.git ~/edgeai_robot_ws
cd ~/edgeai_robot_ws
PIXI_CACHE_DIR=$PWD/.pixi-cache pixi install --frozen   # 需要联网：下载约 1.4 GB，装好约 6 GB
pixi run --frozen build
```

装在 `~/edgeai_robot_ws`，和组织方的 `~/dd2419_ws`、`~/student_ws` 分开，不用 `deploy_student_v2.sh`。Pixi 用车上组织方已有的 `~/.pixi/bin/pixi`（先 `export PATH=$HOME/.pixi/bin:$PATH`；Happy 上不要用 `~/robot_startup/bin/pixi`），不要用 pixi.sh 的安装脚本重装或升级它：那是共用配置。`PIXI_CACHE_DIR` 放在本仓库目录里，包缓存不进车上共用的 `~/.cache/rattler`，删目录时一起删掉。`--frozen` 只按 `pixi.lock` 装，不重新求解依赖：车上的 pixi 和笔记本的版本不同，不加时它可能要联网重新解析。

本仓库的 `pixi.lock` 是第 7 版格式（笔记本上 pixi 0.83.0 生成）；组织方 12-11 的学生环境也是第 7 版，用车上这个 pixi 装的，所以一般读得了。万一读不了，把笔记本的 pixi 拷到本仓库目录里单独用（车上 `mkdir -p ~/edgeai_robot_ws/.bin`，笔记本上 `scp ~/.pixi/bin/pixi <登录>@<车的 IP>:edgeai_robot_ws/.bin/pixi`，车上 `chmod +x` 一下；静态链接的 x86_64 程序，拷过去就能运行），之后车上的 `pixi` 命令都换成 `~/edgeai_robot_ws/.bin/pixi`。

推荐离线装，车不需要外网（组织方 12-11 测试时车上解析 prefix.dev 的 DNS 失败过）：笔记本上 `git -C ~/edgeai_robot_ws archive HEAD | ssh <车> 'mkdir -p edgeai_robot_ws && tar -C edgeai_robot_ws -xf -'` 拷仓库（只有提交过的文件），`tar -C ~/.cache/rattler/cache -cf - pkgs | ssh -C <车> 'mkdir -p edgeai_robot_ws/.pixi-cache && tar -C edgeai_robot_ws/.pixi-cache -xf -'` 拷 Pixi 包缓存（约 6.2 GB；`-C` 压缩后实际传约 1.9 GB），车上 `PIXI_CACHE_DIR=$PWD/.pixi-cache pixi install --frozen`，安装和之后的编译、运行都不用联网。每个时段结束都要删掉这个目录（第 0 节），所以每个时段开始都要留出重装的时间，除非组织方同意保留。Happy 上组织方的硬件栈设 `CONDA_OVERRIDE_CUDA=12.4`；本仓库的环境不需要 CUDA，不要设，也不要写进任何启动文件。

## 3. 网络和中间件：团队域

本系统的所有进程（笔记本上的边缘侧、每台车上的本仓库节点）用**同一个团队域**和 CycloneDDS，团队域不能和任何一台车的域相同（0、2、3、5 都不行），例如 42。每个终端：

```bash
export ROS_DOMAIN_ID=42 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
# CycloneDDS 固定用默认路由的网卡（热点那张）：不指定时它在几张网卡之间随便选，笔记本的 docker0 也在候选里
iface=$(ip route show default | awk '{for (i = 1; i < NF; i++) if ($i == "dev") {print $(i + 1); exit}}'); echo "DDS: $iface"
export CYCLONEDDS_URI="file://$HOME/edgeai_robot_ws/config/real_robot/cyclonedds_team.xml,<CycloneDDS><Domain><General><Interfaces><NetworkInterface name=\"$iface\"/></Interfaces></General></Domain></CycloneDDS>"
# 车上再加：ROS 日志写进本仓库目录（默认在共用账号的 ~/.ros/log），收尾时和目录一起删掉
export ROS_LOG_DIR=$HOME/edgeai_robot_ws/log/ros
```

`cyclonedds_team.xml` 只用组播做发现、数据走单播，免得同一台车上有两个读者的相机流被组播到 Wi-Fi 上。热点不转发组播时，在里面按注释加 `Peers`（现场地址，不提交）。`organizer_bridge` 的车端连接用该车自己的域，和团队域同号时它拒绝启动。

团队域必须用 CycloneDDS：桥在一个进程里同时连车上的域，而组织方用 CycloneDDS，一个进程只能用一种 RMW。所以 ADR-0004 的 Zenoh 方案这次不用。

## 4. 启动顺序（一台机器人）

先让组织方（或按他们的指南）在 R1 启动硬件栈，确认车上 `/odom` 有数据（指南第 5 步），并请他们按 12-11 指南第 5 节记下这台车的基线（节点列表，`/cmd_vel` 和 `/phidgets/motor/duty_cycles` 的发布者），交还时对照。然后在本仓库的终端（第 3 节的环境变量，`pixi shell --frozen` 后 `source install/setup.bash`）：

```bash
ros2 launch edgeai_robot_bringup real_robot.launch.py robot_id:=robot_1
python tools/robot_preflight.py --robot robot_1      # 另开终端
```

`real_robot.launch.py` 启动 `robot_state_publisher` 和 `organizer_bridge`；桥收到每个话题时打一行 `receiving ...`，5 s 内收不到 `/odom`、`/lidar/scan` 或图像就警告（硬件栈没起来，或者域号不对）。探索用的车加 `detector:=true` 启动目标检测。相机安装位置取该车的相机文件（见本节末尾），没有时取组织方的安装值，也可以用 `camera_x`、`camera_y`、`camera_z`、`camera_pitch` 临时给。之后软件栈用下面的命令启动；第一次运动前一定加限速 `max_linear_cap_mps:=0.1 max_angular_cap_radps:=0.3`（清单第 6 节）：

```bash
ros2 launch edgeai_robot_bringup robot_stack.launch.py robot_id:=robot_1 use_sim_time:=false \
  nav_mode:=amcl nav_profile:=real max_linear_cap_mps:=0.1 max_angular_cap_radps:=0.3
```

单台机器人的建图、定位和导航测试按上面分开启动；比赛用的整套启动见第 6 节。

相机安装位置量好后写进 `config/real_robot/<robot_id>_camera.yaml`（键 `camera_x`、`camera_y`、`camera_z`、`camera_pitch`，可以只写量过的几项），提交进仓库；`real_robot.launch.py` 和第 6 节的整套启动都会读它，启动参数给了的项优先。

激光雷达同理：URDF 里的位置和朝向是模型值，没在实车上核对过。实测值写进 `config/real_robot/<robot_id>_lidar.yaml`（键 `lidar_x`、`lidar_y`、`lidar_z`，m，从 `base_footprint` 量；`lidar_yaw`，rad；可以只写量过的几项），桥日志里组织方的 `base_link → lidar_link` 静态 TF（有的话）可以直接参考。车静止、周围 0.5 m 内没有东西时跑 preflight：`self` 一行报出打到车身的扫描角度（组织方驱动的 `range_min` 只有 0.05 m，碰撞监视器会因为这些点一直停车），照它写进同一文件：

```yaml
lidar_yaw: 0.0
scan_mask_deg: [[176, -176]]   # 度，激光自己的坐标系，每段从起点逆时针到终点
```

桥把这些光束标成无效（NaN），SLAM、AMCL、代价地图和碰撞监视器都跳过。核对朝向：车正前方 0.5 m 放一个东西，preflight 的 `nearest` 一行应在 0° 附近，放到左边应在 +90° 附近。

**SSH 断开**：车上的进程在 SSH 终端里运行时，SSH 一断（热点或 Wi-Fi 掉线），这个终端里的进程都会结束；桥退出前给车发零速（SIGHUP 和 Ctrl+C 一样处理）。要让车端在断网时继续运行（断网测试），在车上用 `tmux` 启动（`command -v tmux`）；没有 tmux 时用 `nohup <命令> > <日志文件> 2>&1 &`，记下 PID，结束时 `kill -INT <PID>`。

**结束和清理**：在本仓库的各个终端按 Ctrl+C，桥退出时会给车发零速；在其中一个终端 `ros2 daemon stop`（`ros2` 命令行在团队域留下的后台进程），再确认进程都退出了（`pgrep -af edgeai_robot_ws` 没有输出，有残留就按 PID `kill -INT`）。不要用 `killall python`、`pkill ros2` 这类宽泛的命令，不要动组织方的 R1、R2 和边缘节点上的进程。然后把要留的东西拷回笔记本（`runs/<run_id>/`，车上改过的 `config/` 文件），退出 `pixi shell`，在车上普通的 SSH 终端里删掉本仓库的目录：

```bash
cd ~ && rm -rf ~/edgeai_robot_ws && test ! -e ~/edgeai_robot_ws && echo removed
```

组织方同意保留到下一个时段时跳过删除。车停稳后交还组织方，由他们按指南第 7 节核对（STOP 后零速、车不动，`/cmd_vel` 的发布者回到开始前记下的基线）。

**备用方案（车上装不了本仓库的环境时）**：如果组织方硬件栈的发现范围不是只限本机，车上的域在热点上也能被笔记本看到，`real_robot.launch.py` 和软件栈可以在笔记本上跑（每台车一个终端，`robot_id` 不同）。代价是相机和激光都走 Wi-Fi（一路彩色图约 18 MB/s），只适合一两台车、短时间的测试。

## 5. 底盘标定（tools/base_calibration.py，只用于 hardware:=robp）

组织方的硬件栈自带里程计和速度适配器，共用的车上不跑 `base_driver`，这一节不适用；他们的轮径和轮距是名义值、没在地面标定过，里程计的漂移靠 SLAM 和 AMCL 修正，现场开一段记一下偏差。下面的步骤只用于没有组织方硬件栈的车。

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

- 硬件：`real_robot.launch.py`（`robot_state_publisher`，和 `hardware:=organizer`（默认）时连组织方硬件栈的 `organizer_bridge`，读该车的相机文件）。组织方的硬件栈要先在车上运行（第 4 节）。
- 软件栈：看门狗、`robot_agent`、Nav2（`use_sim_time:=false`、`nav_profile:=real`），等地图和 TF 就绪后才启动（门控最多等 600 s，所以机器人可以比边缘节点先启动）。
- robot_1：SLAM（`slam_runner`，由边缘节点的 `map_manager` 启停）、地图坐标系 `robot_1/arena_odom`。
- 探索的两台（robot_1、robot_2）：目标检测（RealSense 话题）和检测记录，记录写在机器人本机的 `runs/<run_id>/detections`。
- `parked_robots:=robot_3,robot_4` 时，这两台在起点停着等 Task 2A。
- `explorers:=2`（边缘节点和每台车的命令都加）时 robot_2 也探索：它的车上也跑 `slam_runner`，地图坐标系 `robot_2/arena_odom`（起点 `midterm_robot_2`），不再停车。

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

每台机器人（组织方的硬件栈已在运行，`robot_N` 换成该车；所有终端都设好第 3 节的团队域）：

```bash
ros2 launch edgeai_system_manager task1.launch.py simulation:=false side:=robots robot:=robot_N \
  scenario:=midterm rescue:=frozen parked_robots:=robot_3,robot_4 run_id:=$run_id \
  run_mode:=development
```

所有机器都加 `arena_file:=arenas/test_arena.yaml`（组织方的标记表，见下面的“测试场地”）。只上两台时去掉 `parked_robots`。前几次运行在机器人那条命令后加 `max_linear_cap_mps:=0.1 max_angular_cap_radps:=0.3` 限速。起点：地图坐标系是场地坐标系，原点在场地左下角，机器人按 `config/competition_parameters.yaml` 的 `start_poses` 摆放（`midterm_robot_1` (0.5, 0.5)、`midterm_robot_2` (1.2, 0.5)、`start_robot_3` (1.9, 0.5)、`start_robot_4` (2.6, 0.5)，都朝 +y），3 m × 3 m 的测试场地放得下；位置不同时改场景文件里的值。

### 测试场地：标记和起点

开发值和 `config/arenas/test_arena.yaml` 里已经是组织方 ArUco 参考表的值：`DICT_4X4_50`、黑色方块含黑边 0.16 m、标记中心离地约 0.35 m，ID 1–10 依次是 S1、C1、S2、S3、S4、C2、C3、S5、S6、C4（S 为单车救援、半径 0.5 m，C 为双车协作、半径 0.7 m，停留 10 s）；表外的 ID 不会变成目标。场地布置可以照中期检查。测试场地有不同的值时写进 `config/arenas/test_arena.yaml`（只写和开发值不同的项；ID 表、起点表写了就整张替换），整套启动加 `arena_file:=arenas/test_arena.yaml`，边缘节点和每台机器人都要加。单独启动别的 launch 或工具时改用环境变量 `EDGEAI_DEVELOPMENT_ARENA=<文件>`。这个文件只换开发值，官方值和 `competition` 模式不受影响。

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

组织方批准的恢复（决赛规则书第 9 节）也用这个工具，详见 `src/edgeai_system_manager/README.md` 的“操作员命令”：

```bash
python tools/competition_operator.py recover-map --run-id $run_id --map organizer_map/map.yaml --approved-by <组织方>
python tools/competition_operator.py recover-targets --run-id $run_id --table organizer_targets.csv --approved-by <组织方>
python tools/competition_operator.py reset-begin --run-id $run_id --robots robot_2 --approved-by <组织方>
python tools/competition_operator.py reset-complete --run-id $run_id --robots robot_2 --approved-by <组织方>
```

地图和目标恢复都只能在 `finalize` 之后、`task2a` 之前（两样都要时先恢复地图）；重置先急停，放回机器人后 `reset-complete` 重定位，从 FROZEN 继续。

每个阶段结束后在边缘节点上收集提交包（决赛规则书第 7 节及 Stage 2、3 的提交表）：

```bash
python tools/competition_operator.py export --stage 1 --run-id $run_id   # finalize 之后
python tools/competition_operator.py export --stage 2 --run-id $run_id   # Task 2A 冻结后（FROZEN），task2b 之前
python tools/competition_operator.py export --stage 3 --run-id $run_id   # finish 之后
```

它调用相应的导出服务（Stage 2、3：救援协调器的 `/edge/export_rescue_results`；Stage 3 还有解释器的 `/edge/export_interpreter_records`），把这一阶段要交的文件原样复制到 `runs/$run_id/submission/stage<N>/`，附 `submission.json`（每个文件的来源和 sha256），并打包成 `submission/stage<N>.zip` 便于传给组织方。文件缺了就报错；已有的包要重做时加 `--replace`；服务已经停了、只想重新收集已导出的文件时加 `--no-call`。组织方公布正式格式之前不做格式转换。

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

- 组织方硬件栈里的话题和帧名以现场为准：桥的默认话题来自他们的指南（`/odom`、`/lidar/scan`、`/realsense/color/image_raw`、`/realsense/color/camera_info`、`/cmd_vel`），不同就用 `organizer_bridge` 的 `*_topic` 参数改。他们的 `base_link` 按惯例是两轮轴中点（本仓库的 `base_footprint`），用桥日志里的静态 TF 核对。
- 速度适配器在 `/cmd_vel` 停发后会不会自己停车：桥退出和看门狗停止时都会补发零速，但仍要在低速下实测一次（先确认物理停车手段）。
- 相机：确认 `/realsense/color/image_raw` 的分辨率和帧率、`robot_preflight.py` 通过，并按清单第 2 节量安装位置和彩色光心偏移。
- 能不能在本队的两个时段之间保留车上的 `~/edgeai_robot_ws`（6 GB 环境）：12-11 的邮件要求每次用完删掉本队的文件，组织方同意之前按每个时段重装准备（第 2 节离线装）。
- Dopey 能不能用：12-11 的发布版没有验收它。
