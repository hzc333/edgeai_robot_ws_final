# 实机测试日操作单（12 月 12 日、13 日）

两天各一个 4 小时时段，在组织方的 3 m × 3 m 测试场地上用共用机器人。这份操作单按时间排好每一步的命令和通过标准；背景和参数说明见 `real_robot_deploy.md`（部署）和 `real_robot_checklist.md`（要测量和决定的事项）。登录账号、密码、边缘节点和 L4 的地址都按组织方的说明现场输入，**不写进仓库**。

- **12 日（第一天）**：装好环境，单台车从接入到单车 Task 1 全部打通，录一份 SLAM 输入包。
- **13 日（第二天）**：多车整套联调（Task 1、交接、Task 2A），Stage 3 接真模型，导出三个阶段的提交包。

每一步通过了再做下一步。时间是估计值，某一步卡住超过计划时间的一倍，就记下现象、跳到下一项能独立做的步骤，留到第二天或回来离线查。

## 0. 出发前（11 日之前）

问组织方（邮件或现场群）：

- 本仓库不用他们 12-11 发布的学生环境（`~/student_ws` 和 `deploy_student_v2.sh` 只部署一个 ament_python 包，不跑 colcon；本仓库 13 个包、含 ament_cmake 的接口包，是他们指南里要另外商定的“自定义 colcon 构建”）：车上要有自己的克隆和 Pixi 环境（`~/edgeai_robot_ws`，约 6 GB，含 ROS 2 Jazzy），不改 `dd2419_ws`、`student_ws`，用完整个删掉。先确认可以这样做；车上磁盘还剩多少。他们的邮件要求每次用完删掉本队的文件：问这个目录能不能在 12 日和 13 日之间保留（不能就 13 日开始时重装，见 3.1 节）。
- 我们的时段能用几台车、哪几台；Dopey 能不能用（12-11 的发布版没有验收它）。
- 组织方的速度适配器在 `/cmd_vel` 停发后会不会自己停车。
- 他们的三个静态 TF 里有没有 `base_link → lidar_link`；雷达的安装位置和朝向（本仓库 URDF 里的雷达位置是模型值，没在实车上核对过）。
- 他们 8 日、11 日测试用的热点名和密码：我们的手机热点设成一样，车开机就会自动连上。否则车第一次连我们的热点要在车上本地选 Wi-Fi（指南里是接显示器和键盘）：现场有没有显示器和键盘，或者组织方能不能帮忙连。
- 他们的 STOP 只发一次零速，我们的看门狗每秒发 20 次命令，车在动时会马上盖过它；比赛时他们打算怎么停我们的车。

笔记本（边缘侧）：

- [ ] `git pull` 到 final/main 最新，`pixi run build`、`pixi run test` 通过。
- [ ] 用手机开热点，笔记本和所有车都连它（笔记本只有一张无线网卡、没有网口，自己开热点会断开它自己的 Wi-Fi；连手机热点时笔记本照样能上网，13 日 Stage 3 要通过 SSH 连 L4）。手机上先设好：
  - 允许的连接数至少 5（笔记本加 4 台车）；
  - 关掉“无设备连接时自动关闭热点”，手机一直插着充电；
  - 用 2.4 GHz 或兼容模式（iPhone 打开“最大兼容性”）：车的网卡可能看不到 5 GHz 的热点；
  - 热点名和密码最好设成组织方测试时用的那个（上面问组织方的第 5 条）。
  手机热点常常不转发组播：现场笔记本看不到车上的话题时，在 `cyclonedds_team.xml` 里按注释加 `Peers`（每台机器当前的 IP，不提交）。车上装环境走 2.1 节离线装：笔记本和车之间的拷贝只走本地 Wi-Fi，不耗手机流量。
- [ ] 笔记本的 Pixi 包缓存完整（`du -sh ~/.cache/rattler/cache/pkgs` 约 6.2 GB），不要 `pixi clean cache`：2.1 节离线装要用它。
- [ ] 用密钥能 SSH 到 L4 容器；和负责模型的队员约好 13 日时段内 L4 上的 Qwen3-14B 服务（第 3 节）。
- [ ] 本操作单、`real_robot_deploy.md`、`real_robot_checklist.md` 能离线打开。
- [ ] 笔记本时间已同步：`timedatectl` 显示 `System clock synchronized: yes`（车和笔记本的时钟差要在 0.1 s 以内，2.2 节查）。

带去现场：卷尺、量角器或手机水平仪（量相机、雷达位置和俯仰角）、胶带（标起点和 2 m 直线）、一个纸箱（核对雷达朝向）、记录本；组织方不提供时带 HDMI 显示器和 USB 键盘（车连热点用）。物理急停或能马上抬起车的人手。

## 1. 每个终端的环境（两天都一样）

笔记本和每台车上，本仓库的每个终端先执行（团队域 42，不能是 0、2、3、5）。车上用新开的 SSH 终端，不用组织方的 R1–R3，先执行 `export PATH=$HOME/.pixi/bin:$PATH; unset CONDA_OVERRIDE_CUDA`：Happy 上组织方的 `~/robot_startup/bin/pixi` 是给他们硬件栈用的旧版 pixi，还带 CUDA 设置。用 2.1 节拷过去的 pixi 时，把下面的 `pixi` 换成 `~/edgeai_robot_ws/.bin/pixi`。

```bash
cd ~/edgeai_robot_ws && pixi shell --frozen
source install/setup.bash
export ROS_DOMAIN_ID=42 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
# CycloneDDS 固定用默认路由的网卡（热点那张）：不指定时它在几张网卡之间随便选，笔记本的 docker0 也在候选里
iface=$(ip route show default | awk '{for (i = 1; i < NF; i++) if ($i == "dev") {print $(i + 1); exit}}'); echo "DDS: $iface"
export CYCLONEDDS_URI="file://$HOME/edgeai_robot_ws/config/real_robot/cyclonedds_team.xml,<CycloneDDS><Domain><General><Interfaces><NetworkInterface name=\"$iface\"/></Interfaces></General></Domain></CycloneDDS>"
# 车上再加：ROS 日志写进本仓库目录（默认在共用账号的 ~/.ros/log），收尾时和目录一起删掉
export ROS_LOG_DIR=$HOME/edgeai_robot_ws/log/ros
```

车上本仓库的命令都在 `~/edgeai_robot_ws` 里运行：运行记录写在当前目录下的 `runs/`，在别的目录启动会把文件留在那里，收尾时删不到。

车号对照（`config/real_robot/robots.yaml`）：robot_1 Grumpy（域 5）、robot_2 Bashful（0）、robot_3 Dopey（3）、robot_4 Happy（组织方 12-11 的材料里叫 Happy-wheels，2）。组织方的硬件栈（R1 终端）由组织方或按他们的指南启动，我们不改它。

结束或重启前：各终端 Ctrl+C，`pgrep -af edgeai_robot_ws` 除了 `_ros2_daemon` 没有别的输出再继续；有残留就按 PID 停掉（特别是 `slam_runner`、`slam_toolbox`）。不用 `killall python`、`pkill ros2`，不碰组织方的 R1、R2 进程。收尾时还要停 `ros2 daemon`、删掉车上的目录（2.7 节）。

## 2. 第一天（12 日）：单车打通

### 2.1 装环境（0:00–0:45，两台车同时装）

先把车连上手机热点：车上本地终端 `hostname -I` 记下 IP（每次重连后再查；手机热点每次可能分到不同的 IP），然后从笔记本 `ssh <登录名>@<IP>`（登录名和密码按组织方的表，自己输入）。车是 Wi-Fi 客户端，自己不开热点：开机时它连组织方测试用过的热点，连不上就要接显示器在桌面上选（显示器接 NUC 下面独立显卡的 HDMI 口）。第一次连一台车时 SSH 问主机密钥，要完整输入 `yes`。

每台车要开好几个终端，还要拷文件：笔记本的 `~/.ssh/config` 里给每台车写一段，登录一次后同一台车的连接复用、不再输密码（只在笔记本本地；不往车上放公钥，那是共用账号）：

```
Host grumpy
    HostName <IP>
    User grumpy
    PreferredAuthentications password,keyboard-interactive
    ControlMaster auto
    ControlPath ~/.ssh/cm-%r@%h:%p
    ControlPersist 4h
    ServerAliveInterval 15
```

之后 `ssh grumpy`、`scp ... grumpy:...`，下面的 `<车>` 也写成 `grumpy`。IP 变了改 `HostName`。

在每台要用的车上先看：

```bash
uname -m                     # 必须是 x86_64（Grumpy、Bashful、Happy 已知是）
df -h ~                      # 至少留 10 GB
export PATH=$HOME/.pixi/bin:$PATH; unset CONDA_OVERRIDE_CUDA   # 组织方的 ~/.pixi/bin/pixi；Happy 上不用 ~/robot_startup/bin/pixi
pixi --version
```

**离线装（推荐，车不需要外网；组织方 12-11 测试时车上解析 prefix.dev 的 DNS 失败过）**：仓库和 Pixi 包都从笔记本拷过去，再在车上装；包缓存约 6.2 GB、15 万个文件，`ssh -C` 压缩后实际传约 1.9 GB（笔记本压缩要 2–3 分钟 CPU），用时取决于热点速度，几台车同时拷会分带宽。之后在车上安装和编译都不用联网。笔记本上（`<车>` 是 `<登录名>@<IP>`）：

```bash
git -C ~/edgeai_robot_ws archive HEAD | ssh <车> 'mkdir -p edgeai_robot_ws && tar -C edgeai_robot_ws -xf -'
tar -C ~/.cache/rattler/cache -cf - pkgs | ssh -C <车> 'mkdir -p edgeai_robot_ws/.pixi-cache && tar -C edgeai_robot_ws/.pixi-cache -xf -'
```

`git archive` 只拷提交过的文件（未跟踪的文件，比如组织方带密码的资料，不会过去）；要带上现场改动，先在笔记本上提交（不用推送），再重拷一次。车上：

```bash
cd ~/edgeai_robot_ws && PIXI_CACHE_DIR=$PWD/.pixi-cache pixi install --frozen && pixi run --frozen build
```

**在线装（车能上网时）**：下载约 1.4 GB，缓存同样放在本仓库目录里（不进车上共用的 `~/.cache/rattler`，删目录时一起删掉）：

```bash
git clone https://github.com/hzc333/edgeai_robot_ws_final.git ~/edgeai_robot_ws
cd ~/edgeai_robot_ws && PIXI_CACHE_DIR=$PWD/.pixi-cache pixi install --frozen && pixi run --frozen build
```

`pixi install` 报 lock file 的版本不支持（本仓库的 `pixi.lock` 是第 7 版，笔记本上是 pixi 0.83.0）时，先看 `command -v pixi` 是不是 `~/.pixi/bin/pixi`：组织方 12-11 的学生环境也是第 7 版，是用这个 pixi 装的。仍然不行，不要升级或重装车上组织方的 pixi，把笔记本的拷过去单独用：车上 `mkdir -p ~/edgeai_robot_ws/.bin`，笔记本上 `scp ~/.pixi/bin/pixi <登录名>@<IP>:edgeai_robot_ws/.bin/pixi`，车上 `chmod +x ~/edgeai_robot_ws/.bin/pixi`；之后车上所有的 `pixi` 都换成 `~/edgeai_robot_ws/.bin/pixi`（包括第 1 节的 `pixi shell --frozen`）。

通过：`build` 13 个包都完成。装不上（架构不对、磁盘不够）时用 `real_robot_deploy.md` 第 4 节末尾的备用方案：桥和软件栈都在笔记本上跑，每台车一个终端，只适合一两台车、短时间测试。

等拷贝和安装的时候，在笔记本上开好第 1 节的终端，确认笔记本 `ros2 topic list` 能用。

### 2.2 接入一台车（0:45–1:15，robot_1）

组织方的硬件栈没在运行时（`pgrep -af 'robot_start|odometry_node|velocity_adapter'` 没有输出），经组织方同意按他们的指南在车上一个单独的 `tmux` 窗口里启动，**不要接 `| tee`**：Ctrl+C 会连带停掉 `tee`，启动器来不及收尾，传感器、里程计、速度适配器的进程会留下来没人管（日志本来就写在 `~/robot_logs/`）：

```bash
tmux new-session -s r1 -c ~/robot_startup
./robot_start.sh --all        # 在 r1 里；停止时在 r1 里 Ctrl+C，等它打出 All launched process groups exited
```

起桥之前，组织方的硬件栈和通信都在运行时，请组织方（或按他们指南第 5 节在 R3）记下这台车的基线：节点列表，`/cmd_vel` 和 `/phidgets/motor/duty_cycles` 的发布者。收尾时（2.7 节）他们对照这份基线确认本队的节点都停了。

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
- 笔记本上 `ros2 topic hz /robot_1/odom` 有数据（团队域跨机器能通；不通时按 `cyclonedds_team.xml` 里的注释加 `Peers`，地址不提交）；
- 笔记本上也跑一次 `python tools/robot_preflight.py --robot robot_1 --camera none`（不把相机图像拉过热点），看 `clock` 一行：车和笔记本的时钟差在 100 ms 以内（含 Wi-Fi 延迟）。不过时先看两边 `timedatectl` 是否已同步。

把桥日志里组织方的静态 TF 抄下来，和 URDF 对：LiDAR、相机的位置，`base_link` 是否在两轮轴中点。相机差得多就记下，2.4 节量相机时一起处理；**雷达在这里就处理好**，后面的建图、定位和碰撞停车都靠它：

1. 车周围 0.5 m 内不要有东西，跑 preflight。`self` 一行是 FAIL 时，雷达打到了车身（组织方驱动的 `range_min` 只有 0.05 m），碰撞监视器会一直停车：把它给出的扫描角度写进 `config/real_robot/robot_1_lidar.yaml`：

   ```yaml
   scan_mask_deg: [[176, -176]]   # 照 preflight 给的抄；度，激光自己的坐标系，从起点逆时针到终点
   ```

2. 车正前方 0.5 m 放纸箱（比周围的墙和东西都近），再跑 preflight：`nearest` 一行应在 0° 附近；挪到车左边应在 +90° 附近。差 180° 或左右反了，就是雷达朝向不对：按组织方的 `base_link → lidar_link`（有的话）或实测，在同一文件写 `lidar_yaw`（rad），位置差得多也写 `lidar_x`、`lidar_y`、`lidar_z`（m，从 `base_footprint` 量）。
3. 改了文件就重启终端 A 的桥，重跑 preflight，直到 `self` 通过、方向对。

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

摆车：robot_1 放在起点 `midterm_robot_1`（场地坐标 (0.5, 0.5)，原点在场地左下角；站在这个角上面朝场内，右手边的墙是 +x、左手边的墙是 +y；车头朝 +y，车的中心离两面墙各 0.5 m：车尾在轴后 0.315 m，导航还要 0.10 m 余量）。场地的起始区不同时，先改 `config/arenas/test_arena.yaml` 里的 `localization.start_poses`，所有机器用同一份文件。起点周围到场地中间要留至少 0.6 m 宽的通道。

**每次运行前让里程计归零**：本系统把组织方 `/odom` 的原点当成车的起点，而组织方的里程计从硬件栈启动起一直累计（开车测试、搬车都算）。车摆好以后，在 r1 窗口 Ctrl+C 停掉硬件栈、再 `./robot_start.sh --all` 起来，确认 `/odom` 的位置是 0 再启动下面的命令；启动后 `/robot_1/state` 的位置应是 (0.5, 0.5)。不归零时整张地图会偏，探索一开始就报 `no_reachable_frontiers`。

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
  arena_file:=arenas/test_arena.yaml max_linear_cap_mps:=0.15 max_angular_cap_radps:=0.5
```

限速取组织方速度适配器的上限（它把命令截在 0.15 m/s、0.5 rad/s，开环，低于约 0.055 m/s 车不动），再高也没用；`simulation:=false` 时导航和探索自动用实车的参数（`nav2_real.yaml`、`task1.launch.py` 的 `robot_profile`）。

robot_2：`scenario:=midterm` 总是带 robot_2（停在 `midterm_robot_2`），它没有状态时 `start` 会被拒绝（`robot_2 state missing/stale`）。有第二台车就照上面在它上面起 `robot:=robot_2`（不用限速，它不动）；只有一台车时，在笔记本上另开一个终端用假底盘代替，它不接任何车，只报告停在起点的状态：

```bash
ros2 launch edgeai_system_manager task1.launch.py simulation:=false side:=robots robot:=robot_2 hardware:=fake \
  scenario:=midterm rescue:=frozen run_id:=$run_id run_mode:=development \
  arena_file:=arenas/test_arena.yaml
```

假的 robot_2 在 robot_1 的代价地图里是 `midterm_robot_2` 处的一辆车，但 SLAM 看不到它：探索会在那块空地上选到 Nav2 规划不过去的目标。只有一台车时把 `test_arena.yaml` 里的 `midterm_robot_2` 改到场地外（例如 `{x: -1.00, y: 0.5, yaw: 1.5707963}`），用真车当 robot_2 时改回 `{x: 1.20, y: 0.5, yaw: 1.5707963}`。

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

- 第 1 节的方法停掉所有进程，再在本仓库的一个车上终端 `ros2 daemon stop`，`pgrep -af edgeai_robot_ws` 没有任何输出；
- 相机、雷达文件和 `test_arena.yaml` 的改动拷回笔记本提交（推送前确认）；
- 把车上的 `runs/<run_id>/`（检测记录）拷回笔记本：`scp -r <车>:edgeai_robot_ws/runs/<run_id> runs/`；
- 记下：odom 偏差、停车测试结果、TF 差异、检测距离、SLAM 问题，晚上据此改 `nav2_real.yaml` 和 SLAM 参数，并用录包离线验证；
- 拷回的文件在笔记本上核对过之后，退出 `pixi shell`，在车上普通的 SSH 终端删掉本仓库的目录（组织方的邮件要求；他们同意保留到 13 日时跳过）：

  ```bash
  cd ~ && rm -rf ~/edgeai_robot_ws && test ! -e ~/edgeai_robot_ws && echo removed
  ```

- 车停稳后交还组织方，由他们按指南第 7 节核对：STOP 后零速、车不动，节点和 `/cmd_vel` 的发布者回到 2.2 节记下的基线。

## 3. 第二天（13 日）：多车联调和 Stage 3

开始前（前一天晚上）：前一天的改动已推到 final/main，笔记本上 `git pull`、`pixi run build`；L4 上的 Qwen3-14B 服务时段已约好。

### 3.1 装环境、所有车接入（0:00–0:45）

车上没有本仓库的目录时（12 日收尾时删了，或者这台车第一次用），照 2.1 节装（几台车同时拷，一台装完就开始接入）。组织方同意保留目录的车只更新代码：在笔记本上重跑 2.1 节的 `git archive` 那一行（在线装的车 `git pull`），车上再 `pixi run --frozen build`。

每台车照 2.2 节请组织方记基线、起桥和 preflight（`robot_id` 换成该车），没量过相机的车照 2.4 节量好写文件。照 2.3 节在低速下做一次停车测试。每台车第一次接入时：桥日志里组织方的静态 TF（`base_link -> lidar_link`、`base_link -> realsense_camera_link`，彩色光心再加 `realsense_camera_link -> realsense_camera_color_frame` 的 y）写进 `robot_N_lidar.yaml`、`robot_N_camera.yaml`，纸箱测试核对雷达朝向（2.2 节）。车和车是手工装的，安装位置不一定一样；没有文件的车用 URDF 的模型值。

测试场地（约 3 m × 3 m，有内墙和箱子）最多只能放两台车同时跑：用 robot_1 和 robot_2 两台，不加 `parked_robots`。三台、四台车的效果在四车仿真里看（`pixi run practice --robots 4 --launch-arg robot_profile:=real ...`，`robot_profile:=real` 让仿真也用实车的导航和探索参数）。

### 3.2 双车 Task 1、交接、Task 2A（0:45–2:00）

robot_1、robot_2 摆在 `midterm_robot_1`、`midterm_robot_2`（`test_arena.yaml` 里 robot_2 是 (1.20, 0.5)）。两台车都摆好后，逐台重启组织方的硬件栈让里程计归零（2.6 节），再启动系统。

照 2.6 节启动边缘侧和每台车（每台车一个 `side:=robots robot:=robot_N`，都加同样的 `arena_file`、`run_id` 和 2.6 节的限速）。阶段命令依次：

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

记下 Stage 2 的派车时间线，作为测试后阶段 2 分配优化的依据（第 5 节）：`runs/<run_id>/submission/stage2/task_allocation.csv` 是每次派车的时刻和车，`rescue_results.csv` 是每个目标的完成时刻。对照着看：有没有车闲着、C 目标从可以派到真正开始等了多久、最后一个目标完成用了多少秒。三、四台车时的完成时间在四车仿真里比较（测试场地放不下）。

**可选：双车探索。** 上面一轮通过、时间也够时，用新的 `run_id` 再跑一轮 Task 1 和交接，边缘侧和两台车的启动命令都加 `explorers:=2`：robot_2 也探索，在自己车上跑一套 SLAM（起点 `midterm_robot_2`），不再停车。和单车那轮对比：

- Stage 1 地图（`export --stage 1` 的 `map.pgm`）：有没有双层墙、两张图拼接处有没有错位；
- 目标是否找全、第一次看到每个目标的时间（`runs/<run_id>/detections/` 里的记录）；
- 交接后两台车是否都定位收敛（`task2a` 能进入）。

这一轮决定决赛用单车还是双车；有问题就继续用单车，不加 `explorers:=2` 时双车的代码不起作用。

### 3.3 Stage 3：接 L4 上的模型（2:00–3:00）

L4 上由负责模型的队员启动 llama-server（`src/edgeai_mission_interpreter/README.md` 的「本地模型」）。起服务时显式设 `EDGEAI_MODEL=E`：L4 上较早的副本默认是模型 C。日志要看到 `sha256 ok for 1 file(s)`（模型 C 是 3 个文件）和 `offloaded` 全部层。笔记本开隧道，把本机 18085 端口（解释器固定连 `http://127.0.0.1:18085`）接到 L4 上的服务端口：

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

每条看 `/edge/mission_intake` 的结果（`ros2 topic echo /edge/mission_intake`）：outcome 3 是接受；1（解释失败）和 2（验证器拒绝）都算拒绝。从提交到结果的秒数记下来。全部发完：

```bash
python tools/competition_operator.py finish --run-id $run_id
python tools/competition_operator.py export --stage 3 --run-id $run_id
```

通过：每条指令的结果和预期一致，单条 4–6 s 左右；Stage 3 提交包里有 `instructions.json`、`llm_outputs.json`。L4 连不上时改用 `EDGEAI_MODEL_MODE=stacked` 重启边缘侧，只测链路。

### 3.4 断网和急停（3:00–3:30）

用新的 `run_id` 照 2.6 节再起一次（一台实车、低速，robot_2 照 2.6 节用笔记本上的假底盘），`start` 让车开始探索。车端这次在车上的 `tmux` 里启动（`command -v tmux`；没有就 `nohup <命令> > robot.log 2>&1 &`，记下 PID，结束时 `kill -INT <PID>`）：SSH 在断网时会断开，直接在 SSH 终端里运行的进程会跟着结束（桥退出前发零速），就测不到看门狗了。

- 车在动的时候把笔记本的 Wi-Fi 关掉约 5 s 再打开（只断边缘侧；不要关手机热点，所有设备重新连上要太久）：看门狗 1 s 收不到边缘心跳就停车。恢复后确认车的状态和日志；断开超过 20 s（`link_loss_grace_s`）系统会急停，这次运行到此结束。
- 软件急停：`python tools/competition_operator.py estop --run-id $run_id`，所有车停，且不会自动恢复（急停是锁存的，这次运行到此结束，要继续测就换新的 `run_id` 重新启动）。

### 3.5 收尾（3:30–4:00）

照 2.7 节：拷回每台车的 `runs/<run_id>/` 和笔记本上的 `runs/<run_id>/submission/`，记下问题，停掉所有进程和 `ros2 daemon`，删掉每台车上的 `~/edgeai_robot_ws`，交还车辆。

## 4. 现场问题对照

| 现象 | 先查 |
|---|---|
| 桥 5 s 收不到 `/odom` 或 `/lidar/scan` | 组织方硬件栈是否在运行；`robots.yaml` 里这台车的域号；桥是否和硬件栈在同一台车上 |
| 笔记本看不到 `/robot_N/...` 话题 | 第 1 节的环境变量（`echo $iface` 是热点那张网卡，不是 `docker0`）；热点是否转发组播，不转发就在 `cyclonedds_team.xml` 里加 `Peers` |
| preflight 的时钟检查失败 | 车和笔记本的时间差；组织方的系统设置不能改，偏差大时告诉组织方 |
| 软件栈一直不启动 | 门控在等地图和 TF（最多 600 s）：边缘侧是否启动、`run_id` 是否一致 |
| 新的 SLAM 起不来 | 上次留下的 `slam_runner`、`slam_toolbox`，按 PID 停掉 |
| 车不动 | 看门狗日志里关门的原因（`edge_connection_lost`、`phase_*`、`estop`）；限速是否太低让电机进了死区 |
| 检测不到标记 | `marker_probe` 的字典和 ID；相机文件的位置和俯仰角；标记在 0.75 m 以内可能看不全 |
| 解释器每条都失败 | 隧道和 `curl .../health`；不需要模型时设 `EDGEAI_MODEL_MODE=stacked` |
| `pixi install` 报 lock file 版本不支持，或报 CUDA（`__cuda`） | `command -v pixi` 应是 `~/.pixi/bin/pixi`：Happy 上 `~/robot_startup/bin/pixi` 是组织方硬件栈用的旧版、带 CUDA 设置，新开 SSH 终端按第 1 节设 `PATH`、`unset CONDA_OVERRIDE_CUDA`。仍然不行才用从笔记本拷过去的 `~/edgeai_robot_ws/.bin/pixi`（2.1 节），不升级组织方的 |
| `pixi install` 下载失败（解析不了 `prefix.dev`） | 车上的 DNS 或网络：改用 2.1 节的离线装，不改车上的网络设置 |
| 删目录前 `pgrep -af edgeai_robot_ws` 还有输出 | 多半是 `_ros2_daemon`：在本仓库的车上终端 `ros2 daemon stop`；别的按 PID `kill -INT`，不用宽泛的 `pkill` |
| 车原地不动，碰撞监视器一直停车 | preflight 的 `self` 行：雷达打到车身，把扫描角度写进 `robot_N_lidar.yaml` 的 `scan_mask_deg`（2.2 节） |
| 地图转着长、墙有重影，障碍物出现在车的另一侧 | 雷达朝向：preflight 的 `nearest` 方位（2.2 节），改 `lidar_yaw` |
| 热点很卡、笔记本上的话题时断时续 | 笔记本上别订阅相机图像（RViz 的图像显示、对图像话题 `ros2 topic hz`）：一路彩色图约 18 MB/s；笔记本上的 preflight 加 `--camera none` |
| SSH 断开后车端进程都没了 | 正常（桥退出前已发零速）：断网测试时车端在 `tmux` 或 `nohup` 里启动（3.4 节） |
| 探索一开始就 `no_reachable_frontiers`，车不动 | `/robot_1/state` 的位置是不是起点：不是就是里程计没归零（2.6 节，重启硬件栈）；是的话看起点周围有没有至少 0.6 m 的通道；只有一台车时假 robot_2 是否停在场地外（2.6 节） |
| 探索没走完就 `no_map_growth` | 开发值的 20 s 不长图就结束；实车（`simulation:=false`）用 60 s。车很慢时一个目标走 25–37 s，看是不是用了仿真的参数 |
| 车原地转得很慢、一卡一卡，进度检查报 `Failed to make progress` | 组织方适配器把角速度截在 0.5 rad/s，地毯上实际约 0.2 rad/s：正常，Nav2 会重试；硬地面上会快 |
| 组织方启动器报 `Existing robot process found` | 它按命令行里的名字找进程，我们自己某个终端或 SSH 命令里带着 `odometry_node` 之类的字也算：看它打印的 PID 是什么，确认不是残留的硬件栈再启动 |
| Ctrl+C 停了启动器，传感器和里程计进程还在 | 启动时接了 `\| tee`（2.2 节）：按 PID 逐个 `kill -INT`，用 `ps -eo pid,args` 列，别用会匹配到自己命令行的 `pgrep -f` 模式 |
| 桥一直收不到车上的话题，但组织方的 `ros2 topic list` 能看到 | 组织方环境的发现范围：在 `~/dd2419_ws` 里 `pixi run --frozen printenv \| grep -E 'ROS_\|CYCLONE'`，和第 1 节的设置对比，告诉组织方 |

## 5. 测试后待办

- **阶段 2 分配优化**：现在每一轮按目标编号顺序给目标分车，车不够时协同目标（C）排在后面：几个 S 目标各占一台车后，剩下的一台凑不够 C 目标要的两台，只能闲着等，C 目标就成了最后完成的那个。只有两台车时“C 先派”反而可能更慢，所以要按空闲车数决定先派哪类（`edgeai_task_coordinator` 的 `mission_execution._dispatch_ready`）。规则书按阶段 2 的完成时间给效率分。用 3.2 节记下的实机时间线决定做不做、怎么做，改完在四车仿真里对比完成时间。
- **阶段 1 双车探索**：已实现为可选模式（`task1.launch.py explorers:=2`，默认单车；ADR-0001 的补充），仿真里两个练习场的完整流程都通过，实车还没测。按 3.2 节 13 日的对比结果决定决赛用单车还是双车。
