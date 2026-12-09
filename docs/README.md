# 设计文档

安装、运行和测试请先看[根目录README](../README.md)。本目录记录系统设计和约定。

## 系统设计

1. [系统架构与接口协议](system_architecture_and_interfaces.md)：命名空间、TF树、ROS 2端点、QoS、状态机、安全协议和持久化文件格式。
2. [ROS包与节点布局](package_and_node_layout.md)：包、公开节点名、依赖方向和配置目录。
3. [Marker坐标约定与救援区几何](marker_and_rescue_geometry.md)：从ArUco检测到`map`坐标系目标位姿和救援区。
4. [比赛规则假设与TBD登记表](rule_assumptions_and_tbd.md)：规则草案中的假设、冲突和尚未确定的官方参数。

## 架构决策（ADR）

- [ADR-0001 首版Task 1策略](decisions/0001-task1-v1-strategy.md)
- [ADR-0002 多机器人TF、命名和机器人参考点](decisions/0002-multi-robot-tf-and-naming.md)
- [ADR-0003 速度安全链与运动门控](decisions/0003-velocity-safety-chain.md)
- [ADR-0004 机器人与边缘节点的部署和通信](decisions/0004-edge-node-deployment.md)

## 使用说明

- [基础仿真与手动操作](simulation_basics.md)：开发仿真、话题、手动驾驶、手动SLAM、系统ROS。
- [实机测试日操作单](real_robot_test_days.md)：12 月 12、13 日两个时段按时间排好的步骤、命令和通过标准。
- [实机接入清单](real_robot_checklist.md)：驱动接口、标定、仿真调过的参数、官方参数、第一次上机的顺序。
- [实机部署与底盘标定](real_robot_deploy.md)：在机器人上安装、中间件、接入组织方的硬件栈、整套比赛启动、操作员命令和提交包。
- [Stage 3 救援分配接口](stage3_rescue_integration.md)：解释器给协调器的救援更新（`/edge/submit_rescue_update`）、虚拟目标和阶段导出。
- [Task 2B 本地 ROS 2 链路](task2b_local_ros2.md)：解释器、验证器和 Mock 机器人的本地验收（任务计划路径）。
- 各包的文件、参数和接口见`src/<包名>/README.md`。

## 参考资料（组织方）

- [比赛规则草案 V0](reference/Edge_AI_Robotics_Challenge_Rulebook_V0.md)：已被 2026-12-04 的决赛规则书草稿取代（三个阶段，见 `rule_assumptions_and_tbd.md`）；中期场景、6.8 的例句和测试仍引用它。

## 机器可读文件

- `schemas/target_list.schema.json`：持久化Task 1目标列表格式。
- `schemas/mission_plan.schema.json`：验证通过的Task 2B任务计划格式。
- `schemas/mission_intake.schema.json`：每条Task 2B指令的接收、解析和验证记录。
- `schemas/event_record.schema.json`：`events.jsonl`中每行事件的格式。
- `schemas/manifest.schema.json`、`schemas/component_versions.schema.json`：运行Manifest和组件版本记录。
- `config/competition_parameters.yaml`：官方参数、开发默认值和运行模式解析规则。官方字段为`null`表示组织方尚未确定，代码不得静默猜测。
- `config/interface_runtime.yaml`：统一QoS、频率、超时、坐标系、ID生成规则、权威生产节点和阶段跳转表。
- `examples/interfaces/`：目标列表和任务计划格式的有效样例。
- `src/edgeai_robot_interfaces`：共享ROS 2消息、服务和动作定义。

## 修改规则

修改接口时，数据生产方、消费方和系统集成都要审核。破坏兼容性的修改必须增加`schema_version`并提供迁移说明。比赛规则更新应先记录到TBD登记表，再同步到配置和代码。修改后运行`pixi run validate`检查契约。
