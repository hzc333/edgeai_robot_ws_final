# Stage 3 救援分配接口

## 启动和阶段控制

边缘节点在系统管理器已创建运行目录后启动冻结救援协调器。比赛实机需要四台机器人，协调器、系统管理器和机器人使用同一 ROS domain、兼容的 DDS 配置及同步的系统时钟。

```bash
ros2 launch edgeai_task_coordinator frozen_rescue.launch.py \
  platform:=real run_directory:=/path/to/run \
  robot_ids:=robot_1,robot_2,robot_3,robot_4
```

仿真继续用默认 `platform:=gazebo`，依赖仿真时钟和 Gazebo 接触数据。实机使用系统时钟，依赖各车的导航、急停和本机 watchdog。实机端须提供 `/<robot_id>/state`、`/<robot_id>/phase_ack`、`execute_rescue_task` 和用于让行的 `execute_navigation_goal`。机器人确认必须匹配当前运行和阶段序号。车辆无法执行、但有新鲜的地图位姿和安全停稳确认时，其他可用车辆可以继续，该车仍参与间距检查。无法确认其位置或安全状态时，协调器停止派发并取消当前任务。实机没有 Gazebo 接触统计，监控状态记作未知。底盘驱动启动后还需启动定位、导航及机器人执行和安全节点。

阶段切换及比赛时限继续由系统管理器负责。Stage 3 使用 Stage 2 结束时的位姿，指定起点或人工恢复由系统管理侧按裁判授权配置。

草案规定 10 秒连续停留。正式规则公布前 `official` 中的停留时间保持为空，开发和演练使用 `development` 中的 10 秒；比赛模式下低于 10 秒的配置会被拒绝。Stage 1 需提供共享的冻结地图及 `task1/targets.json`。比赛模式下，目标清单必须声明 `rescue_geometry.source=official`，几何版本须与 `system/parameters.yaml` 相同。分配器已用合成的正式清单验证该输入契约。当前目标融合节点仍拒绝比赛模式的救援几何，冻结数据生产侧需补齐该配置和导出路径。 [目标融合节点](../src/edgeai_target_perception/edgeai_target_perception/target_fusion_node.py#L229)

## 更新服务

解释器和验证器处理英文原指令、坐标换算和任务语义，再调用 `/edge/submit_rescue_update`，类型为 `edgeai_robot_interfaces/srv/SubmitRescueUpdate`。保留原始指令和实际 LLM 输出，供最终汇总。
调用端和 Edge Node 都需要构建并加载包含该服务的 `edgeai_robot_interfaces`。原有 `/edge/mission_plan` 用法继续有效。

- `run_id`、`map_id`、`map_revision`、`target_revision` 取当前 `/competition/state`。
- `mission_id` 使用当前计划的 ID。若以更新服务开始一个新计划，使用未用过的 ID，首批步骤使用 `ADD`，也可先单独提交车辆不可用通知，`base_revision` 为 0。现有 `MissionPlan` 启动的计划也从版本 0 开始。
- `update_id` 在该计划内唯一。同一 ID 重发相同请求时，返回原来接受的版本。每次更新使用上次成功返回的 `revision`。内容修改时使用新 ID。拒绝响应带当前版本和原因。
- `update_json` 的 `version` 为 1，包含 `steps` 或 `unavailable_robot_ids`，可附带 `virtual_targets`。示例中的物理目标 ID 必须来自本轮冻结清单。虚拟目标 ID 在同一计划内不可重复，`position` 是共享 `map` 坐标系下的 `[x, y]` 米。相对位置由调用侧换算后再传。
- `ADD` 和 `MODIFY` 必填 `operation`、`step_id`、`target_id`、`robot_count`。可选 `priority`（默认 0）、`predecessor_step_ids`、`required_robot_ids`、`excluded_robot_ids` 和 `release_step_ids`（默认空数组）。`MODIFY` 提交该步骤的完整新定义，目前保持原目标 ID。已完成步骤保存原结果，附加要求使用新步骤。
- `excluded_robot_ids` 使用配置中的系统 ID。必选与排除重叠、排除后配置的可用名额少于 `robot_count`、ID 未知或重复时拒绝。允许运行的车辆只是暂时忙时，步骤会等待。被排除的车辆也不会为该步骤执行让行。
- `CANCEL` 只传 `operation` 和 `step_id`。待执行步骤直接取消；执行中步骤先停止动作，确认释放后标为 `CANCELLED`。等待期间可通过 `/edge/rescue/status` 的 `cancelling_steps` 查看进度。依赖步骤标为 `BLOCKED`，独立任务继续，已完成成绩保持原样。未知或已进入终态的步骤会被拒绝。
- `robot_count` 支持 1、2、3。单车和双车继续使用 0.5 m 和 0.7 m 目标中心半径及连续停留判定。三车暂按三台车同时在目标中心 0.7 m 内连续静止至少 10 秒记录结果。协作停留配置高于 10 秒时，采用配置时长。
- 正在执行的合作目标可以用同一个 `step_id` 提交 `MODIFY`，把 `robot_count` 从 2 改成 3。原先两车均已停稳且与新指令的车辆约束相容时，规划优先保留原泊位，并在接受更新前检查第三个泊位和当前可用车辆的进场条件。没有可用增援车辆或安全布局时，更新返回原因，原任务继续，条件变化后可重新提交。已接受的更新会先回收旧动作再分配，三车共同重新计时。
- 三车达到暂定条件后，步骤可以放行后续依赖，`rescue_results.csv` 标记为 `provisional`。原始事件 `PROVISIONAL_DWELL_MET` 记录车辆、位姿、半径和停留时长。正式完成事件留给已确认的计分条件。

### 按顺序经过途经点

`ADD` 和 `MODIFY` 的可选字段 `waypoints` 是按经过顺序排列的 `map` 坐标数组，单位为米。省略或传入空数组时直接前往救援目标。每台被分配的车都需要依次通过全部点。示例中的坐标应由解释器根据裁判指令提供。

```json
{"version":1,"steps":[{"operation":"ADD","step_id":"via-s1","target_id":"S1","robot_count":1,"waypoints":[[0.5,1.2],[0.8,1.6]]}]}
```

途经点使用单点导航动作，可能短停。每段请求的 XY 容差为 0.10 m，协调器还会检查成功回执中的实际位置与指定点相差不超过 0.15 m。这是当前实现的验收容差。地图缺失、点越界或被障碍物占用时拒绝更新。导航失败按步骤重试策略处理，重新派车从首个点开始。途经时间不计入救援停留。第二阶段救过的目标在第三阶段使用新步骤重新计时，即使同一台车仍在目标旁也要重新停够规定时长。

### 全局车辆不可用

```json
{"version":1,"unavailable_robot_ids":["robot_3"]}
```

使用系统 ID。该字段在本轮 Stage 3 内累积，跨计划生效。缺省或空数组不会恢复车辆。单独通知可以省略 `steps`，也可传 `steps: []`。首次通知使用新 `mission_id` 和版本 0，后续沿用该 ID 和返回的版本。状态见 `/edge/rescue/status` 中的 `unavailable_robot_ids`。

协调器取消涉及该车的动作，待释放后按原约束重新分配。原步骤若指定了已退出的车，可用 `MODIFY` 更新车辆要求；缺少合适车辆或安全泊位时步骤等待。已退出的车也不再参与让行。新请求若同时指定该车为必选，整批拒绝。车辆退出是调度限制，实车通信故障仍遵循系统安全检查。

示例更新在原计划中新增虚拟目标，并将正在执行 `scan-assist` 的 `robot_2` 改派过去。若该车空闲或只需等它释放，省略 `release_step_ids`。

```json
{
  "version": 1,
  "virtual_targets": [
    {"target_id": "virtual-1", "position": [2.5, 3.0]}
  ],
  "steps": [
    {
      "operation": "ADD",
      "step_id": "rescue-virtual-1",
      "target_id": "virtual-1",
      "robot_count": 1,
      "required_robot_ids": ["robot_2"],
      "release_step_ids": ["scan-assist"]
    }
  ]
}
```

改派来源必须仍在执行且持有指定车辆。同批请求中，每个来源只可释放一次，且不能同时修改该来源步骤。目的步骤的前置条件必须已满足。协调器会取消来源的旧动作并确认释放，优先把指定车辆交给目的步骤，再按原约束重新分配来源步骤；被取消的尝试及后续分配均保留证据。有效更新以整批为单位接受。接受表示进入调度，实际执行仍受地图、车辆状态和安全检查约束。调用侧通过 `/edge/mission_state` 和 `/edge/rescue/status` 观察执行状态及等待原因。

例如，取消尚未完成的 `rescue-s2`，同时新增一条排除 `robot_1` 的救援步骤。两项操作沿用同一外层请求和版本。

```json
{
  "version": 1,
  "steps": [
    {"operation": "CANCEL", "step_id": "rescue-s2"},
    {
      "operation": "ADD",
      "step_id": "rescue-s3",
      "target_id": "S3",
      "robot_count": 1,
      "excluded_robot_ids": ["robot_1"]
    }
  ]
}
```

例如，为正在执行的 `rescue-c1` 增派一台空闲车时，沿用当前 `mission_id` 和最新版 `base_revision`，使用新的 `update_id`。下面的请求体假设目标在系统里的 ID 为 `TC1`。若原步骤有优先级、依赖或车辆限制，应在完整新定义中一并传入。若该目标已完成救援，新要求通过 `ADD` 和新的 `step_id` 提交，原结果保留。

```json
{
  "version": 1,
  "steps": [
    {"operation": "MODIFY", "step_id": "rescue-c1", "target_id": "TC1", "robot_count": 3}
  ]
}
```

每次接受更新后，协调器通过 `/edge/virtual_targets`（`TargetArray`）发布当前计划使用的虚拟目标。单车步骤归为普通目标，双车和三车步骤归为协同目标。同一虚拟目标的各步骤应使用一致的目标类型。

协调器重启会中止旧计划并核对未释放的动作，完成记录继续保留。恢复后以新 `mission_id` 提交后续任务，旧计划的更新请求不会自动执行。

## 阶段导出

Stage 2 冻结且动作释放后、进入 Stage 3 前调用一次，Stage 3 进入 FINISHED 且动作释放后再调用一次。

```bash
ros2 service call /edge/export_rescue_results std_srvs/srv/Trigger '{}'
```

成功响应的 `message` 是运行目录下的导出子目录。Stage 2 提供 `task_allocation.csv`、`rescue_results.csv`、`robots.csv`。Stage 3 提供 `task_updates.json`、`rescue_results.csv`、`robots.csv`。Stage 3 的结果包含本轮历次计划的终态，包括因依赖失败而未派发的步骤。时间以各阶段首次启动为零点，车辆列表包含本次配置的所有车辆，`robots.csv` 的状态列是车辆模式名（如 `standby`、`navigating`、`holding`），位姿缺失或过期时标为 `unavailable`。重复调用返回首次成功导出的快照。原始证据仍保留在运行目录。

协调器在 Stage 2 和 Stage 3 的提交文件中按 `config/real_robot/robot_aliases.yaml` 把系统 ID 转成官方编号。Grumpy 对应 `R1_grumpy`，Bashful 对应 `R2_bashful`，Dopey 对应 `R3_dopey`，Happy 对应 `R4_happy_wheels`。部署前核对别名与 `robots.yaml` 的实体车一致。缺失所需映射或同一系统 ID 对应两台实体车时，导出会报错，可修正配置后重试。ROS 调用和原始证据使用系统 ID。

`task_updates.json` 是按时间排列的数组。每个接受的步骤占一条记录，重新派车会追加记录。当前联调约定如下。

| 字段 | 含义 |
| --- | --- |
| `instruction_id` | 与解释器的指令 ID 对齐。同一条指令拆成两次请求时，共用原指令 ID。 |
| `task_id` | 已派发时对应救援结果中的任务 ID，未派发时使用步骤 ID。取消沿用被取消的 ID。 |
| `time_s` | 相对 Stage 3 开始的秒数，取更新被接受的时间，自动重派取派发时间。 |
| `action` | `ADD`、`MODIFY` 或 `CANCEL`，重新派车记作 `MODIFY`。 |
| `requirements` | 目标、车辆数、依赖和车辆限制等组成的对象。虚拟目标附带地图坐标 `position`，必选和排除列表使用官方编号。 |
| `robot_ids` | 该次实际分配的官方编号数组，未派发时为 `[]`，取消时保留原分配。 |

车辆退出通知暂按计划级 `MODIFY` 导出，`task_id` 使用计划 ID，`requirements.unavailable_robot_ids` 使用官方编号。途经点保留在 `requirements.waypoints`，实际到点证据记录在原始事件 `WAYPOINT_REACHED` 中。

解释器侧负责提供 `instructions.json` 和 `llm_outputs.json`，系统管理侧将它们与 P4 的导出文件汇总。两个文件已按组织方 12-15 的 Submission Interface Guide 对齐（JSON 数组；字段见解释器 README 的「导出」）。
