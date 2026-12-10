# edgeai_robot_bringup

机器人启动包：多机器人仿真启动、每台机器人的软件栈启动、速度安全看门狗`safety_watchdog`，以及实机底盘驱动`base_driver`。

| 项目 | 内容 |
|---|---|
| 已实现 | 多机器人仿真启动；`safety_watchdog`（ADR-0003）及其测试；`robot_stack.launch.py`（看门狗 + 可选Nav2） |
| 已实现 | `robot_agent`：RobotState、阶段确认、`execute_navigation_goal`和`execute_rescue_task`“到达并保持” |
| 已实现，未上机 | 共用实机：`organizer_bridge`把组织方硬件栈（该车自己的ROS域）接到本系统的团队域（见第7节） |
| 已实现，未上机 | 实机底盘（没有组织方硬件栈的车）：`base_driver`（`cmd_vel`→电机占空比的速度闭环、编码器里程计）、`fake_motor_board`、`real_robot.launch.py`、`robot_drivers.launch.py`、标定计算`calibration.py`（见第7节） |
| 已实现，未上机 | 实机相机：`robot_drivers.launch.py`启动RealSense，`real_robot.launch.py`给出安装位置并可启动`target_detector`（见第7节） |

## 1. 文件清单

| 文件 | 作用 |
|---|---|
| `edgeai_robot_bringup/safety_watchdog.py` | 看门狗节点，入口`ros2 run edgeai_robot_bringup safety_watchdog`；门控逻辑是纯函数`decide()`，便于测试 |
| `edgeai_robot_bringup/robot_agent.py` | 机器人代理节点，入口`ros2 run edgeai_robot_bringup robot_agent`：10 Hz发布`state`、2 Hz发布`phase_ack`，提供`execute_navigation_goal`（内部调用Nav2 `navigate_to_pose`，到达后检查目标自身容差，不满足时再逼近一次；结束时取消Nav2并等待里程计确认停车，超时则报告`CODE_COMMAND_TIMEOUT`）。Nav2错误码104～106映射为BLOCKED，其余为FAILED；碰撞监视器持续停车超过5 s也判BLOCKED。因碰撞监视器停车而BLOCKED时先脱困一次：按最新激光点找离车身最近的障碍，朝远离它的方向直线开0.15～0.35 m（该方向的直行停车区内有障碍则换另一方向，两边都不通则不动），然后重新规划。脱困和救援的直线进入、退出都由代理自己在`cmd_vel_nav`上发布速度（仍经过平滑器、碰撞监视器和看门狗），不用`drive_on_heading`/`backup`：它们在起点检查局部代价地图，障碍或队友留下的轮廓落在车身边上时会拒绝 |
| `test/test_robot_agent.py` | 代理测试：纯逻辑（模式优先级、错误码映射、容差和协方差判定）和使用模拟Nav2/TF/里程计/AMCL/原地转向的19项行为测试 |
| `launch/robot_stack.launch.py` | 在`/robot_N`命名空间启动一台机器人的软件栈：看门狗、机器人代理，以及`nav_mode`不为`none`时的Nav2；按运行模式解析参数 |
| `launch/sim_multi_robot.launch.py` | 启动Gazebo世界、1～4台仿真机器人以及各自的软件栈，可选RViz；`robots_file`选出生位姿文件，`nav_modes`、`parked`、`parked_map_origin`按机器人覆盖导航模式和停放；`rescue_straight_max_m`传给每台机器人的软件栈 |
| `launch/midterm_sim.launch.py` | 中期检查仿真入口：中期场地、两台机器人在起始区；`part:=1`建图＋停放，`part:=2`预建地图＋AMCL。见第5.1节 |
| `test/test_safety_watchdog.py` | 看门狗测试：纯逻辑测试和ROS通信测试（见第5节） |
| `edgeai_robot_bringup/organizer_bridge.py` | 共用车的组织方硬件栈（车自己的ROS域）和本系统团队域之间的桥，入口`ros2 run edgeai_robot_bringup organizer_bridge`，见第7节；`test/test_organizer_bridge.py`在两个域之间测转发和停车 |
| `edgeai_robot_bringup/base_driver.py` | 实机底盘驱动，入口`ros2 run edgeai_robot_bringup base_driver`，见第7节；运动学、里程计积分和单轮速度环是纯函数和小类，便于测试 |
| `edgeai_robot_bringup/fake_motor_board.py` | 组织方`robp_phidgets`电机和编码器的替身（同样的话题和消息），带死区、一阶响应和左右电机不等，用于不接机器人的测试 |
| `launch/real_robot.launch.py` | 一台实机的硬件侧：`robot_state_publisher`，按`hardware`启动`organizer_bridge`（`organizer`，默认）或`base_driver`和驱动（`robp`、`none`、`fake`），见第7节 |
| `launch/robot_drivers.launch.py` | 组织方的驱动（`robp_phidgets`、`sllidar_node`）重映射到`/robot_N`下；只依赖`launch`和`launch_ros`，可在组织方的环境里从源码目录直接运行 |
| `edgeai_robot_bringup/calibration.py` | `tools/base_calibration.py`用的标定计算：每转计数、轮半径、轮距、电机死区和前馈拟合，参数文件读写 |
| `test/test_calibration.py` | 标定计算测试 |
| `test/test_base_driver.py` | 底盘驱动测试：运动学和里程计、速度环（前馈、死区、抗积分饱和、弱电机的稳态误差），以及和`fake_motor_board`一起的闭环、`cmd_vel`中断、编码器中断和静止起步测试 |
| `test/test_copyright.py`、`test_flake8.py`、`test_pep257.py` | 版权头、代码风格和文档字符串检查 |
| `config/.gitkeep` | 占位，将来放机器人代理的参数 |
| `edgeai_robot_bringup/__init__.py` | Python包入口 |
| `setup.py`、`setup.cfg`、`package.xml`、`resource/` | `ament_python`包配置；`launch/*.py`和`config/*.yaml`安装到包共享目录 |

## 2. safety_watchdog

`/robot_N/cmd_vel`的**唯一发布者**（ADR-0003）。以固定频率重发最新的速度输入；只要任一门控条件成立，就输出零速度。

### 2.1 话题

| 话题（相对命名空间） | 类型 | 方向 | QoS | 说明 |
|---|---|---|---|---|
| `cmd_vel_safe_in` | `geometry_msgs/Twist` | 订阅 | Reliable，深度10 | 自动输入，来自Nav2碰撞监视器 |
| `cmd_vel_manual` | `geometry_msgs/Twist` | 订阅 | Reliable，深度10 | 手动输入，只在`run_mode=development`时生效，生效时优先于自动输入 |
| `/competition/state` | `CompetitionState` | 订阅 | `control_state`（Reliable，Transient Local，深度1） | 阶段和边缘心跳 |
| `/competition/estop` | `EmergencyStop` | 订阅 | 同上 | 急停 |
| `cmd_vel` | `geometry_msgs/Twist` | 发布 | Reliable，深度10 | 底盘速度，`publish_rate_hz`频率 |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | 发布 | 默认 | 1 Hz；状态名`robot_N/safety_watchdog`；门控关闭时为WARN，消息中列出原因 |

只使用`Twist`的`linear.x`和`angular.z`，其他分量一律输出0。

### 2.2 门控规则

| 条件 | 诊断原因 |
|---|---|
| 尚未收到`CompetitionState` | `waiting_for_competition_state` |
| 阶段不是TASK1、TASK2A、TASK2B | `phase_<名称>`，如`phase_frozen` |
| 急停生效（只认`generation`比已收到最大值更大的消息） | `estop` |
| 超过`edge_timeout_s`没有新的`CompetitionState` | `edge_connection_lost` |
| 超过`input_timeout_s`没有速度输入 | `input_timeout`（正常现象，不算故障） |

`require_competition_state:=false`时不检查前两项和边缘心跳，但急停照常生效。

速度超过上限时，线速度和角速度**按同一比例**缩小，保持转弯曲率，例如(0.3 m/s, 0.3 rad/s)在上限(0.15, 0.30)下变为(0.15, 0.15)。

### 2.3 参数

| 参数 | 默认值 | 单位 | 来源（由`robot_stack.launch.py`传入） |
|---|---|---|---|
| `robot_id` | `robot_1` | — | 启动参数 |
| `run_mode` | `development` | — | 启动参数：`development`/`rehearsal`/`competition` |
| `max_linear_mps` | 0.15 | m/s | 解析后的`motion.max_linear_speed_mps`；`robot_stack.launch.py`的`max_linear_cap_mps`可以调低它（Nav2同样） |
| `max_angular_radps` | 0.30 | rad/s | 解析后的`motion.max_angular_speed_radps`；`max_angular_cap_radps`可以调低它 |
| `input_timeout_s` | 0.5 | s | `interface_runtime.yaml`的`timeouts_s.velocity_command` |
| `edge_timeout_s` | 1.0 | s | `timeouts_s.edge_connection` |
| `require_competition_state` | `true` | — | 启动参数；只有`run_mode=development`允许设为`false`，否则节点报错退出 |
| `publish_rate_hz` | 20.0 | Hz | 固定 |
| `config_dir` | 搜索 | — | 用于读取QoS定义 |

节点退出时会再发布一次零速度。

## 3. robot_agent

机器人与边缘之间的唯一接口。边缘节点只调用它，不直接调用Nav2。结束目标时代理取消Nav2，由看门狗输出零速度，再用里程计确认停稳。代理只在碰撞监视器停车后的直线脱困时发布速度，发布在`cmd_vel_nav`上，经过平滑器、碰撞监视器和看门狗（ADR-0003）。

### 3.1 接口

| 名称（相对命名空间） | 类型 | 方向 | 说明 |
|---|---|---|---|
| `state` | `RobotState` | 发布，10 Hz，`robot_state` QoS | 见3.3节 |
| `phase_ack` | `RobotPhaseAck` | 发布，2 Hz | 对应当前`phase_sequence` |
| `execute_navigation_goal` | `ExecuteNavigationGoal`动作 | 服务端 | 见3.2节 |
| `execute_rescue_task` | `ExecuteRescueTask`动作 | 服务端 | 见3.3节 |
| `navigate_to_pose` | `nav2_msgs/NavigateToPose`动作 | 客户端 | Nav2 |
| `lifecycle_manager_navigation/is_active` | `std_srvs/Trigger` | 客户端，1 Hz轮询 | 得到`navigation_available` |
| `/competition/state`、`/competition/estop` | 共享接口 | 订阅，`control_state` QoS | 阶段、心跳、急停 |
| `odom`、`scan`、`amcl_pose`、`collision_monitor_state` | 标准消息 | 订阅 | 速度/停车确认、传感器健康、定位协方差、受阻判断 |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | 订阅 | 读取`robot_N/localization`的最近一次重新定位结果 |
| TF `map -> robot_N/base_footprint` | — | 查询 | 机器人位姿 |

### 3.2 execute_navigation_goal

- **同一时刻只允许一个活动目标**，有活动目标时新目标直接拒绝。
- **接受条件**：已收到`CompetitionState`；`run_id`、`map_id`、`map_revision`一致；阶段为TASK1/TASK2A/TASK2B、无急停、边缘心跳未超时；已定位；Nav2为active；目标在`map`坐标系中。
- **执行**：调用Nav2 `navigate_to_pose`；成功后等机器人停稳、拿到停稳之后的位姿，再检查该目标自己的容差（`xy_tolerance_m`为0时用0.10 m，另加0.03 m余量：Nav2已报告到达时，为几毫米的差距重发目标会让机器人原地转身，靠墙时会触发停车区；`yaw_tolerance_rad`为0时不检查朝向）。不满足时再发一次做精确逼近，仍不满足返回FAILED。Nav2自身的目标容差为0.05 m，必须小于任何请求的容差。
- **结束**：取消Nav2（如仍在运行），等待里程计|v| ≤ 0.01 m/s且|ω| ≤ 0.02 rad/s，最长`safe_stop_ack`（2 s）；超时仍返回结果，并在状态中报告`CODE_COMMAND_TIMEOUT`。

| 情况 | `terminal_state` | `reason.code` |
|---|---|---|
| 到达且满足容差 | SUCCEEDED | `NONE` |
| Nav2中止，错误码104～106（无进展、控制器超时、无可行控制） | BLOCKED | `NAVIGATION_FAILED`（detail含`blocked`） |
| 碰撞监视器持续停车超过5 s | BLOCKED | 同上 |
| Nav2中止，其他错误（规划失败等） | FAILED | `NAVIGATION_FAILED` |
| 精确逼近后仍超出容差 | FAILED | `NAVIGATION_FAILED` |
| 超过`timeout`（为0时用60 s） | FAILED | `NAVIGATION_TIMEOUT` |
| 定位丢失 | FAILED | `LOCALIZATION_LOST` |
| 调用方取消 | CANCELLED | `USER_REQUEST` |
| 阶段切到非运动阶段 | CANCELLED | `PHASE_CHANGED` |
| 急停（更新的`generation`） | CANCELLED | `SAFETY_STOP` |

代理不会自动重试失败的探索目标（前沿黑名单属于探索协调器）。

### 3.3 execute_rescue_task（到达并保持）

语义是“导航到救援位姿并保持静止”。**机器人不计时、不判断救援是否完成**：救援区占用、停留计时和完成只由边缘的`rescue_verifier`判定，完成或改派后由协调器取消本动作以释放机器人。

- **接受条件**：与3.2节相同，另外`rescue_pose`必须在`map`中，`arrival_xy_tolerance_m > 0`。同一时刻只允许一个活动目标（导航或救援）。
- **逼近**：用Nav2导航到`rescue_pose`；到达判据只看位置（规则3.3），距离 ≤ `arrival_xy_tolerance_m`（开发值0.08 m，必须小于验证器的救援区容差0.15 m）；不满足时再逼近一次，仍不满足返回FAILED。`rescue_ignore_orientation`为真（默认）时，发给Nav2的目标朝向换成“当前位置指向目标”的方向，避免到达后再原地转向。
- **直线回位**：目标在车头或车尾方向上（距离 ≤ `rescue_straight_max_m`，横向偏差 ≤ 0.75倍到达容差）时，先直线开过去，不转向（代理在`cmd_vel_nav`上发布速度；碰撞监视器挡住超过1 s就放弃直线，改由Nav2逼近）；横向偏差较大但只需小角度（≤ `rescue_align_max_turn_rad`）时，先在原地小转对准再直线进入。原地对准最多做3次：转向前读到的位姿可能是旧的，一次转向会转多或转少；交给Nav2则会沿曲线开进停车点、歪着停下。到达容差内即完成。原因：机器人大部分车身在轮轴后方，靠墙原地掉头时车尾会扫进碰撞监视器的停车区，机器人会卡住。
- **直线进入没到容差时退回重进**：直线行驶只保持里程计朝向，实际路线可能偏几度。这时不交给Nav2在停车点旁原地补（墙或已停好的另一台可能不留转身空间），而是沿原线直线退回接近点，把上次的偏差反向补进瞄准点（总补偿 ≤ 0.20 m），在接近点小转对准后再进入；最多重试`rescue_straight_retries`次，仍不行才用Nav2逼近。每次转向或直线移动后等机器人停稳、并拿到停稳之后的位姿再计算（仿真变慢时，固定等待0.2 s拿到的是旧位姿）。
- **保持**：`mode=MODE_HOLDING`，反馈`STATE_HOLDING`和`distance_to_rescue_pose_m`（2 Hz）。Nav2空闲，看门狗输出零速度。
- **被推离**：距离超过“到达容差 + 0.03 m”（滞回）、阶段允许运动且机器人已停稳（推动结束）时，退出保持并重新逼近，回到后再次保持。被沿车身方向推开时通常走直线回位。
- **结束**（只有以下几种）：

| 情况 | `terminal_state` | `reason.code` |
|---|---|---|
| 被取消，且当时阶段允许运动、无急停（协调器释放或改派） | CANCELLED | `RELEASED_BY_COORDINATOR` |
| 被取消，阶段不允许运动 | CANCELLED | `PHASE_CHANGED` |
| 被取消，急停生效 | CANCELLED | `SAFETY_STOP` |
| 阶段切到非运动阶段 / 急停 | CANCELLED | `PHASE_CHANGED` / `SAFETY_STOP` |
| 首次到达后超过`hold_timeout`（为0则永不超时） | HOLD_TIMEOUT | `HOLD_TIMEOUT` |
| 逼近时Nav2失败、受阻或超时 | FAILED / BLOCKED | 同3.2节 |
| 保持中定位丢失 | FAILED | `LOCALIZATION_LOST` |

ROS 2动作被取消时无法携带原因，以上“被取消”的三种原因是按取消发生时的状态推断的（与`mock_robot_agent`一致）。

### 3.4 RobotState

| 字段 | 规则 |
|---|---|
| `pose` | TF `map -> robot_N/base_footprint`；`header.frame_id`恒为`map` |
| `pose.covariance` | AMCL模式取`amcl_pose`；SLAM模式用固定方差`slam_pose_variance` |
| `localized` | TF不超过`tf_stale_s`；收到过`amcl_pose`后（AMCL激活后，包括SLAM到AMCL交接之后）还要求x、y标准差 ≤ 0.5 m、航向标准差 ≤ 0.6 rad；之前在SLAM模式下只看TF |
| `navigation_available` | Nav2生命周期管理器报告active |
| `mode` | 优先级：ESTOP > SAFE（阶段不允许运动或边缘失联）> ERROR（FATAL故障）> HOLDING > EXPLORING（导航目标`purpose=EXPLORATION`）> NAVIGATING > STANDBY |
| `faults` | `TF_STALE`、`LOCALIZATION_LOST`、`NAVIGATION_ABORTED`（Nav2未active）、`COMMAND_TIMEOUT`、`RELOCALIZATION_FAILED`（`/diagnostics`中`robot_N/localization`为ERROR）、`ESTOP_ACTIVE`、`EDGE_CONNECTION_LOST`、`SENSOR_UNAVAILABLE`（激光1 s无数据） |
| `battery_percentage` | NaN（仿真） |

`localized`的阈值是“仍处于定位状态”的判据，比重新定位收敛的判据（0.10 m）宽松：长距离行驶中AMCL报告的标准差会明显大于真实误差。

### 3.5 参数

| 参数 | 默认值 | 说明 |
|---|---|---|
| `robot_id`、`run_mode`、`config_dir` | — | 同看门狗 |
| `require_competition_state` | `true` | 只有development允许`false` |
| `localization_mode` | `amcl` | `amcl`或`slam`；`robot_stack`按`nav_mode`设置。只影响尚未收到`amcl_pose`时的判断 |
| `localized_max_xy_std_m`、`localized_max_yaw_std_rad` | 0.5、0.6 | 见3.3节 |
| `slam_pose_variance` | 0.0025 | SLAM模式下报告的位姿方差（待与map_manager确认） |
| `tf_stale_s` | 0.5 | TF过期判定[s] |
| `sensor_timeout_s` | 1.0 | 激光无数据判定[s] |
| `default_xy_tolerance_m` | 0.10 | 目标未给容差时使用[m] |
| `blocked_after_s` | 5.0 | 碰撞监视器持续停车多久判为受阻[s]。监视器只在状态变化时发布，目标开始前就已停车的，从目标开始时计时 |
| `rescue_ignore_orientation` | `true` | 救援逼近不要求朝向，见3.3节 |
| `rescue_straight_max_m`、`rescue_straight_speed_mps` | 0.6、0.08 | 直线回位的最大距离[m]和速度[m/s]。应覆盖接近点到停车点的距离加上接近容差 |
| `rescue_align_max_turn_rad` | 0.6 | 直线进入前允许的最大原地对准角[rad] |
| `rescue_straight_retries` | 2 | 直线进入没到容差时，退回接近点重进的最多次数 |
| `stop_linear_eps_mps`、`stop_angular_eps_radps` | 0.01、0.02 | 停稳判定 |

超时（`navigation_default`、`safe_stop_ack`、`tf_lookup`、`edge_connection`）和频率读自`interface_runtime.yaml`。

## 4. robot_stack.launch.py

```bash
ros2 launch edgeai_robot_bringup robot_stack.launch.py robot_id:=robot_1 run_mode:=development
```

| 参数 | 默认值 | 说明 |
|---|---|---|
| `robot_id` | `robot_1` | 命名空间 |
| `run_mode` | `development` | 用`edgeai_common.resolve_parameters`解析比赛参数。`competition`模式下官方必需参数仍为`null`时**启动失败**（当前就是这种情况） |
| `config_dir` | 搜索 | 仓库根目录`config/` |
| `use_sim_time` | `true` | 实机设为`false` |
| `require_competition_state` | `true` | 见2.3节 |
| `nav_mode` | `none` | `none`：只启动看门狗；`amcl`或`slam`：同时包含`edgeai_robot_navigation`的`nav_robot.launch.py`（AMCL模式下导航需在定位后激活，见该包README第2.2节） |
| `nav_profile` | `sim` | `real`：在`nav2_sim.yaml`上加实机覆盖值`nav2_real.yaml`（实机还要`use_sim_time:=false`） |

## 5. sim_multi_robot.launch.py

```bash
export EDGEAI_CONFIG_DIR=$PWD/config      # start_sim.sh会自动设置
ros2 launch edgeai_robot_bringup sim_multi_robot.launch.py robots:=robot_1,robot_2
ros2 launch edgeai_robot_bringup sim_multi_robot.launch.py robots:=robot_1,robot_2,robot_3,robot_4 headless:=true
```

`./start_sim.sh N`（N为1～4）等价于`robots:=robot_1,...,robot_N rviz:=true run_mode:=development require_competition_state:=false`，因此可以直接用`/robot_N/cmd_vel_manual`手动驾驶。

| 参数 | 默认值 | 说明 |
|---|---|---|
| `robots` | `robot_1,robot_2` | 逗号分隔的机器人ID，不能为空或重复 |
| `config_dir` | 环境变量`EDGEAI_CONFIG_DIR` | 为空时从当前目录向上查找`config/` |
| `world` | `edgeai_robot_description`的`worlds/empty.sdf` | 世界文件 |
| `headless` | `false` | 只运行Gazebo服务器 |
| `rviz` | `false` | 1台用`realistic_robot.rviz`，多台用`multi_robot.rviz` |
| `stack` | `true` | 为每台机器人包含`robot_stack.launch.py` |
| `run_mode` | `development` | 传给每台机器人的软件栈 |
| `require_competition_state` | `true` | 同上 |
| `nav_mode` | `none` | 同上，作用于每台机器人 |

工作过程：读取`config/sim/robots.yaml`的出生位姿 → 包含一次`sim_world.launch.py` → 每台机器人包含`sim_robot.launch.py`和（`stack:=true`时）`robot_stack.launch.py`。`robots.yaml`中没有某台机器人的位姿时启动报错退出。每台机器人的话题和坐标系见`edgeai_robot_description`的README。

### 5.1 midterm_sim.launch.py（中期检查场地）

```bash
ros2 launch edgeai_robot_bringup midterm_sim.launch.py part:=1 headless:=true   # Part 1
ros2 launch edgeai_robot_bringup midterm_sim.launch.py part:=2 headless:=true   # Part 2
```

| 项目 | 内容 |
|---|---|
| 场地 | `edgeai_task_coordinator/test_assets/midterm.sdf`（唯一来源，场地坐标，原点在左下角）；碰撞观测插件按已安装的构建路径加载，未构建时去掉插件并提示 |
| 出生位姿 | `config/sim/robots_midterm.yaml`：robot_1 (0.50, 0.50)、robot_2 (1.20, 0.50)，都朝北，与组织方图1一致；两台都能在起点原地转向；起点`midterm_robot_1/2`同值 |
| `part:=1` | robot_1 `nav_mode:=slam`；robot_2 `nav_mode:=amcl`并停放在`midterm_robot_2`（发布`map -> robot_2/odom`，robot_1能看到它的车身）。SLAM和探索由`task1.launch.py`启动；`dev_slam:=true`只供机器人栈单独测试 |
| `part:=2` | 两台`nav_mode:=amcl`，加载预建地图（`edgeai_task_coordinator`的`test_assets/midterm.yaml`，可用`map:=`替换）；分别用起点`midterm_robot_N`调用`relocalize` |
| 其他参数 | `headless`、`rviz`、`run_mode`（默认development）、`require_competition_state`（默认true）、`slam_map_origin`（默认`midterm_robot_1`：SLAM地图锚定在robot_1起点） |

Part 1 → Part 2切换时机器人侧需要的顺序（可用`edgeai_robot_navigation/tools/midterm_switch_check.py`检查）：robot_1回到起点 → `HANDOVER` → 停止SLAM → 加载地图并**等新地图到达** → 两台用已知起点`relocalize` → `TASK2A` → **等两台的`phase_ack`确认新阶段**后再派发。

## 6. 验证

```bash
pixi run test     # 或只测本包：colcon test --packages-select edgeai_robot_bringup
```

`test/test_safety_watchdog.py`覆盖：

- 纯逻辑：各门控条件（无比赛状态、FROZEN/HANDOVER/ESTOP阶段、急停、边缘失联、输入超时）都输出零速度；不要求比赛状态时急停仍生效；手动输入只在允许时生效且优先；按比例限幅保持曲率。
- ROS通信：`cmd_vel`只有一个发布者；输入停止、急停、阶段切到FROZEN、心跳停止时1 s内输出零速度；旧`generation`的急停释放被忽略、新的释放后恢复；超速被按比例限幅；非开发模式忽略手动输入；非开发模式下禁止关闭比赛状态要求。

`test/test_robot_agent.py`覆盖救援动作：到达后保持直到被释放（`RELEASED_BY_COORDINATOR`）、保持超时、被推离后重新逼近（沿车身方向被推时直线倒车、不发Nav2目标，横向被推时用Nav2）、保持中阶段变化、到达容差为0被拒、逼近失败（BLOCKED）和两次逼近仍超差（FAILED）、直线进入每次都偏航时退回接近点并补偿偏差后重进（不发Nav2目标）；以及纯逻辑：模式优先级、Nav2错误码映射、容差和协方差判定、直线回位判定、退回距离和瞄准点补偿；以及使用模拟Nav2/TF/里程计/AMCL的行为测试：状态内容、导航成功与NAVIGATING模式、EXPLORING模式、各类拒绝（`run_id`、地图版本、未定位、Nav2未active、FROZEN）、Nav2错误105→BLOCKED和208→FAILED、精确逼近两次后仍超差→FAILED、取消、阶段变化、急停及旧`generation`被忽略、超时、停不下来时报告`COMMAND_TIMEOUT`、激光中断报告`SENSOR_UNAVAILABLE`。

## 7. 实机：organizer_bridge、base_driver 与 real_robot.launch.py

### 共用车：organizer_bridge（hardware:=organizer，默认）

组织方在每台共用车上运行自己的硬件栈（`robot_start.sh`）：里程计`/odom`、`/lidar/scan`、`/realsense/color/{image_raw,camera_info}`，速度适配器订阅`/cmd_vel`，话题不带前缀，每台车在自己的ROS域（`config/real_robot/robots.yaml`）。它们不能改，车上也不能再跑里程计或电机驱动。`organizer_bridge`在一个进程里开两个ROS上下文，一个在车的域、一个在本进程`ROS_DOMAIN_ID`的团队域（两者相同时拒绝启动）：

| 车的域 | 团队域 | 说明 |
|---|---|---|
| `/odom` | `/robot_N/odom` 和 TF `robot_N/odom`→`robot_N/base_footprint` | 位姿和速度原样，换坐标系名 |
| `/lidar/scan` | `/robot_N/scan` | 坐标系改为`robot_N/lidar_link`；`scan_mask_deg`里的扇区（打到车身的光束）改为NaN，SLAM、AMCL、代价地图和碰撞监视器都跳过 |
| `/realsense/color/image_raw`、`camera_info` | `/robot_N/camera/color/image_raw`、`camera_info` | 坐标系改为`camera_color_optical_frame`（检测节点的`image_frame_id`） |
| `/cmd_vel` | `/robot_N/cmd_vel` | 反方向；看门狗停发`cmd_timeout_s`（0.5 s）后补发一次零速；退出时（Ctrl+C、SIGTERM，以及启动它的SSH会话断开时的SIGHUP）也发零速；用`nohup`启动时照常忽略SIGHUP |

输入话题都可以用参数改（`odom_topic`、`scan_topic`、`image_topic`、`camera_info_topic`、`cmd_vel_topic`），默认值来自组织方的部署指南。`scan_mask_deg`（双精度数组，`[起, 止, 起, 止, ...]`，度，激光自己的坐标系，每段从起点逆时针到终点，可以跨过±180°）默认为空；`real_robot.launch.py`从`config/real_robot/<robot_id>_lidar.yaml`读出后传入。车的`/tf_static`在启动时逐条打到日志里，用来和本仓库的URDF对照。收到每个输入时打一行`receiving`，5 s内没有里程计、激光或图像时警告。

### 没有组织方硬件栈的车：base_driver

组织方的机器人软件（https://github.com/KTH-CAS-UAV/robp_robot，vt26 分支）里，`robp_phidgets`节点只提供电机占空比输入和编码器计数输出，没有速度闭环和里程计（去年的参考实现也是开环占空比）。`base_driver`补上这两样，接口对齐`docs/real_robot_checklist.md`第1节：

| 话题（`/robot_N`下） | 类型 | 方向 | 说明 |
|---|---|---|---|
| `cmd_vel` | `geometry_msgs/Twist` | 订阅 | 只有看门狗发布（ADR-0003） |
| `motor/encoders` | `robp_interfaces/Encoders` | 订阅 | 两侧前进计数都增加；速度由相邻两条消息的计数差和时间戳差算出 |
| `motor/duty_cycles` | `robp_interfaces/DutyCycles` | 发布 | 两侧都在[-1, 1]，正数前进 |
| `odom` | `nav_msgs/Odometry` | 发布 | `robot_N/odom`→`robot_N/base_footprint`，同时发布同名TF；编码器消息到达时发布，编码器不报时按`odom_rate_hz`补发 |
| `joint_states` | `sensor_msgs/JointState` | 发布 | 驱动轮角度（脚轮为0），给`robot_state_publisher` |

- 速度环：`cmd_vel`换算成左右轮目标角速度；每个编码器消息更新一次，占空比 = `feedforward_duty_per_radps`×目标 + `static_duty`（克服电机死区）+ `kp`×误差 + `ki`×积分，限幅`max_duty`；输出饱和时积分不再增长。
- 停车：零速度命令、`cmd_vel`超过`cmd_timeout_s`（0.5 s，看门狗进程挂了）没来时占空比为0并清积分。行驶中编码器超过`encoder_timeout_s`（0.3 s）没消息时停车；静止时允许开环起步这么长时间（编码器可能只在变化时上报），仍没消息就停。`base_driver`自己挂了时，`robp_phidgets`在失联500 ms后自行停电机。
- 里程计：按编码器增量在中点航向积分。

| 参数 | 默认值 | 来源/说明 |
|---|---|---|
| `wheel_radius_m` | 0.04921 | 去年参考实现 |
| `wheel_separation_m` | 0.30 | 实测轮距；参考实现用0.31里程计更准 |
| `ticks_per_rev` | 3072 | 参考实现的48×64；规则书注释写3200，实测标定 |
| `feedforward_duty_per_radps` | 0.048 | 按电机空载约200 rpm估计（占空比1.0约21 rad/s） |
| `static_duty` | 0.04 | 死区估计 |
| `kp`、`ki` | 0.02、0.15 | 在`fake_motor_board`上调的起始值 |
| `max_duty` | 0.8 | — |
| `cmd_timeout_s`、`encoder_timeout_s` | 0.5、0.3 | — |
| `odom_rate_hz` | 30 | 编码器不报时的补发频率 |

```bash
# 共用车（组织方的硬件栈已在运行）：桥，域号取 config/real_robot/robots.yaml
ros2 launch edgeai_robot_bringup real_robot.launch.py robot_id:=robot_1
# 组织方的驱动在自己的环境里另行启动（robot_drivers.launch.py），本仓库只起底盘驱动
ros2 launch edgeai_robot_bringup real_robot.launch.py robot_id:=robot_1 hardware:=none
# 驱动也装在本环境里时一起启动
ros2 launch edgeai_robot_bringup real_robot.launch.py robot_id:=robot_1 hardware:=robp
# 不接机器人：假电机板
ros2 launch edgeai_robot_bringup real_robot.launch.py hardware:=fake
```

| 参数 | 默认值 | 说明 |
|---|---|---|
| `robot_id` | `robot_1` | 命名空间和坐标系前缀 |
| `hardware` | `organizer` | `organizer`：`organizer_bridge`连组织方的硬件栈；`robp`：`base_driver`加`robot_drivers.launch.py`；`none`：`base_driver`，驱动已在别处运行；`fake`：`base_driver`加`fake_motor_board` |
| `robot_domain` | 空 | `hardware:=organizer`：车的ROS域，空时取`config/real_robot/robots.yaml` |
| `lidar`、`lidar_port` | `true`、`/dev/rplidar` | 只用于`hardware:=robp` |
| `camera`、`camera_depth` | `true`、`false` | RealSense和对齐到彩色的深度图（`hardware:=robp`时传给`robot_drivers.launch.py`）；`camera_depth`也决定检测用不用深度 |
| `camera_x`、`camera_y`、`camera_z`、`camera_pitch` | 空 | URDF中`camera_link`相对`base_footprint`的位置（m）和上仰角（rad）；空的项取`config/real_robot/<robot_id>_camera.yaml`里实测的值，没有时取组织方的安装值（0.090、0.0175、0.105、0.0） |
| — | — | 激光雷达：`config/real_robot/<robot_id>_lidar.yaml`（有的话）给出实测的安装位置`lidar_x`、`lidar_y`、`lidar_z`（m，相对`base_footprint`）和`lidar_yaw`（rad），没写的项用URDF里的模型值（0.0125、0.08、0.155、0）；`scan_mask_deg: [[起, 止], ...]`传给`organizer_bridge`，其他`hardware`下不起作用，启动时打一行提示。`tools/robot_preflight.py`的`self`检查给出要写的扇区 |
| `detector`、`run_mode` | `false`、`development` | 启动`target_detector`，订阅`camera/color/image_raw`、`camera/color/camera_info`（`image_frame_id:=camera_color_optical_frame`） |
| `config_dir` | 搜索 | 仓库根目录`config/` |
| `base_driver_params` | 空 | 标定参数文件；为空时用`config/real_robot/<robot_id>_base_driver.yaml`（存在的话） |

`robp_phidgets`的话题都是绝对名（`/motor/...`、`/imu/...`），`robot_drivers.launch.py`把它们重映射到`/robot_N`下，否则同一网络里的四台机器人会互相驱动；编码器频率设为50 Hz。RealSense放在`/robot_N`下（节点名`camera`），关掉它自己的TF：它的帧名不带机器人编号，四台车会冲突；`robot_N/camera_optical_frame`由URDF给出。标定参数文件由`tools/base_calibration.py`写入（顶层键`/**`，再接`ros__parameters`），步骤见`docs/real_robot_deploy.md`第5节。软件栈另用`robot_stack.launch.py use_sim_time:=false`启动。

## 8. 已知限制

- 实机底盘只在`fake_motor_board`上测过；轮子常数和增益都要在机器人上标定（`docs/real_robot_checklist.md`第2、7节）。相机只在接口层面接好，还没在机器人上运行过；安装位置和彩色光心偏移要实测（清单第2节）。
- 机器人ID只能是`robot_1`～`robot_4`。
- **定位误差占用救援区余量**：代理按AMCL估计判断到达，真实误差可能超过到达容差。裁判按真实位置判定，官方容差公布后需复核到达容差和停车点位置。
- 重新逼近：沿车身方向被推开时直线回位；被横向推开时仍要原地转向，靠墙时可能触发停车区而BLOCKED。
- 不可达目标要等Nav2规划失败才返回；探索遇到不可达前沿时，可再配合更短的探索超时。
- 长距离目标要给足`timeout`：穿越场地加上减速区和转向可能超过60 s的默认超时。
- 边缘失联时代理不主动取消目标：看门狗已在1 s内停车，Nav2随后会因无进展判为受阻。
- 不启动阶段管理器时，需要运动的开发测试只能用`run_mode:=development require_competition_state:=false`，或自行发布`/competition/state`。
