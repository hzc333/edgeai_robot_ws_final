# edgeai_mission_interpreter

Task 2B 任务解释器：把一条自然语言指令变成候选步骤（`MissionStep` 的五项）。**规则基线先答**；规则拒绝的指令交给**本地模型**（llama.cpp 跑的 Qwen2.5，默认 7B）；两边的计划都再过验证器。模型层见下面「本地模型」一节。

`mission_interpreter` ROS 节点提供异步提交服务 `/edge/submit_mission`；验证由独立的验证器执行。
本地启动和验收见仓库 `docs/task2b_local_ros2.md`。

## 文件清单

| 文件 | 作用 |
|---|---|
| `edgeai_mission_interpreter/interpreter.py` | 规则解释器：`interpret(instruction, registry, policy)` |
| `edgeai_mission_interpreter/policy.py` | 读取和检查策略表 |
| `config/policy.yaml` | 策略表：规则书和接口没定下来的四种情形怎么处理 |
| `edgeai_mission_interpreter/model.py` | 模型层：读配置、三种模式（rule / model / stacked）、调本机 llama-server、出错退回 10/11/12、语义检查 13 |
| `edgeai_mission_interpreter/converter.py` | 中间格式 → 步骤的确定性转换：step_id、前置、priority 数值都由这里算 |
| `edgeai_mission_interpreter/model_server.py` | 启动本机 llama-server：校验权重 sha256，打印用的哪个后端 |
| `config/model.yaml` | 模型层配置：模式、模型、权重路径、GPU 层数、线程、超时 |
| `prompts/en-v1.txt` | 英文提示词，带版本号 |
| `scripts/predict_cases.py` | 冻结命令：给一个用例文件，产出一个预测文件（接验证器） |
| `test/test_converter.py` | 顺序、并行、汇合、多重依赖、优先级的转换；格式错误一律拒绝；目标集合检查 |
| `test/test_model_layer.py` | 用模型替身测叠加接法、10/11/12/13、请求里限定目标编号、配置和权重校验 |
| `test/test_interpreter.py` | 规则书 6.8 的英文例句、`mission_plan.example.json` 的中文例句、步骤字段和 schema、看不懂就不猜 |
| `test/test_issue_codes.py` | 问题码、`action`、目标类型对照仓库里的 msg 和 schema 文件 |
| `test/test_policy.py` | 四种待定情形，每条指令在策略的两个取值下各跑一遍 |
| `test/test_testset_v1.py` | 60 条测试集 v1 全部跑一遍：输出格式、禁止内容扫描、副本校验和 |
| `test/test_no_guess.py` | 不认识的约束词一律拒绝（14 条自写说法）、矛盾时拒绝、每条新规则一个例子、包里没有 dev 用例编号 |
| `test/data/testset_v1/` | 60 条测试集 v1 的副本（未改动） |
| `test/test_copyright.py`、`test_flake8.py`、`test_pep257.py` | 版权头、代码风格和文档字符串检查 |

## 用法

```python
from edgeai_mission_interpreter import interpret, registry_from_target_list

registry = registry_from_target_list(frozen_target_list)   # {target_id: 'normal' | 'cooperative'}
result = interpret('先救援T2；T2完成后救援T1和T3；两者都完成后，协同救援TC1。', registry)
result.ok        # True
result.steps     # [{'step_id': 'step-t2', 'action': 'rescue', 'target_id': 'T2', 'priority': 0,
                 #   'predecessor_step_ids': []}, ...]
result.issues    # 失败时一条 Issue(code=12 或 13, detail=...)，steps 为空
result.notes     # 用到策略表时写在这里
```

- `registry` 只用来展开「所有目标」「所有普通目标」这类说法；解释器不检查目标是否存在、有没有环，这些原样交给验证器（问题码 102、105）。
- 失败只用解释器阶段的两个码：12 指令里没有可结构化的任务内容（闲聊、注入、速度坐标这类底层运动），13 有歧义（没指明目标、条件或备选、「或」选目标、有没用上的约束词，见下一节）。数值从 `MissionValidationIssue.msg` 抄来，测试会对照原文件。
- 输出里不会出现机器人编号、坐标、路径、速度；`notes` 也不会照抄机器人名。

## 不猜

规则基线看不懂就拒绝，不给可能错的计划。错计划结构合法，验证器拦不住；拒绝了的指令以后交给本地模型。

**怎么判定**：

1. `interpreter.py` 里的 `_CONSTRAINT_WORDS` 是一张约束词表：表示先后（first、then、after、before、last、wait、order、先、后、再、等、最、顺序、同时…）、条件（only、if、require、只有、前提、才…）、优先级（priority、urgent、important、优先、紧急、重要…）、范围（all、only、both、each、these、所有、都、只、其他、两个、它们…）的词。
2. 每条规则在用上一个词时，把这个词在指令里的位置记下来（`_Parser.used`）。只有规则真的按这个词的意思处理了，才算用上：比如「after」只有在被当作条件或先后关系建了边时才算；「in any order」只有在检查过那几个目标之间确实没有先后时才算。
3. 解释完以后，指令里每一个约束词都必须被用上过。只要有一个没用上，就返回失败，问题码 13，`detail` 写出是哪个词，不给步骤。
4. 另外三种自相矛盾也拒绝（码 13）：说了「不分先后」的目标在计划里却有先后；说了「最后」的目标后面还有别的目标；「先 A，」后面跟一个没有先后词的分句（不知道是同一批还是下一批）。

**规则和对应的说法**（都按说法写，不按整句、不按用例编号）：

| 规则 | 对应说法 |
|---|---|
| 主语等别人 | 「X 要等 Y 完成后再救援」「但必须等 Y 救完之后」（没有主语时指前一个分句的目标）「X 要等 Y 和 Z 都救完之后才救援」 |
| 前提 | 「救援 X 的前提是 Y 和 Z 都已完成」 |
| 不带「在」的之前 | 「救援 X 之前必须先救援 Y」 |
| 等待 | 「X and Y (both) have to / must wait for (both) Z」 |
| 指代上一组 | 「两个都」「这三个全部」「全部完成后」「两者」「both」「all three」「those two」 |
| 完成在句末的条件 | 「B 和 C 都完成，救援 D」 |
| 句末条件归前一组 | 「Rescue X last, after A, B and C are done」 |
| 最后 | 「Rescue X last」：X 排在所有别的目标之后；和别的先后矛盾就拒绝 |
| 不分先后 | 「不分先后」「顺序随意」「先后都可以」「不要求顺序」「同时」「in any order」「no order is required」「between A and B, …」「A、B 之间 …」：只检查，不加边 |
| 也 | 「X 也要救援」：只把 X 加进计划，不加先后，不算重复 |
| 只 | 「只需要救援 X 这一个目标」「Only rescue X, nothing else」 |
| 顺序列表 | 「in exactly this order」「in this order: A, B, C」「按 A、B、C 的顺序依次救援」 |
| 开头词 | 「Initially」「after that」「然后再」「最后再」 |
| 列表逗号 | 「Rescue A, B and C …」「after A, B and C are finished」：逗号后面只是接着列目标时不拆开（后面的分句有动词、先后词或优先级词时照常拆） |
| 优先级逐个目标 | 一句里多个目标各有各的档：「A has the highest priority and B has a lower priority」「A 最紧急，B 没那么急」「C 优先级较低，A 和 B 一样重要」 |
| 优先级排序 | 「优先级从高到低是 A、B、C」「Priority from high to low: A, B, C」 |
| 重复 | 同一目标再次出现时，只有带「再…一次」「再次」「again」「twice」这类词才算救两次（交给策略表）；不带的就是同一步，后面的分句只给它加先后 |

优先级的数值：最低的一档是 0，往上每档加 1；没提到的目标和「一样重要」的目标在中间一档。没表达优先级时全部是 0。

## 策略表

`config/policy.yaml` 的默认值（团队约定）：

| 情形 | 默认 | 另一个取值 |
|---|---|---|
| `or_dependency`「T1 或 T3 完成后救 TC1」 | `tighten_to_all`：收紧成「都完成」，前提是 T1、T3 本来就在计划里要救，否则按 `reject` | `reject`：失败，码 13 |
| `time_limit`「3 分钟内救 T1」 | `raise_priority`：不管时限，这一步优先级调到最高，时限原文写进 `notes` | `reject`：失败，码 13 |
| `named_robot`「让 robot_2 救 T1」 | `drop_robot`：去掉机器人名，保留目标和顺序 | `reject`：失败，码 13 |
| `duplicate_target`「最后再救一次 T1」 | `merge`：合并成一步 | `keep_both`：保留两步，第二步排在第一步后面 |

改策略只改这个文件，不用改代码；取值写错时 `load_policy()` 抛 `PolicyError`。

## 测试

纯 Python，不需要先 build。在这个包的目录里跑（和 `pixi.toml` 里 `test-perception` 的做法一样）：

```bash
cd src/edgeai_mission_interpreter && pixi run python -m pytest -q test
```

也可以走 colcon，只测这个包：

```bash
pixi run bash -c 'colcon build --packages-select edgeai_mission_interpreter && colcon test --packages-select edgeai_mission_interpreter --event-handlers console_cohesion+ ; colcon test-result --verbose'
```

测试只检查每条输出都应该满足的性质。每条输出和测试集期望答案是否一致，由测试集自带的评分器判断。评分器不在仓库里。

## 本地模型

**接法**（`config/model.yaml` 的 `mode`）：

| mode | 做什么 |
|---|---|
| `stacked`（默认） | 规则先答；规则 accepted 就不调模型；规则拒绝的交模型；结果都再过验证器 |
| `model` | 只用模型（单独评测模型用） |
| `rule` | 只用规则，和以前完全一样 |

**中间格式**：模型不写 step_id、前置和 priority 数值，只输出「分组 + 每组等哪几组 + 优先级分层」，或者「解释不了」（码 12、13），由 `converter.py` 算成步骤。格式说明写在 `converter.py` 开头。每次请求的 JSON schema 把目标编号限定为指令原文里出现过的那些。

**出错退回**，都不给计划、不崩溃，`notes` 里写明走的哪条路：

| 情况 | 问题码 |
|---|---|
| 模型服务连不上、回复格式不对 | 10 |
| 超过 `timeout_s` | 11 |
| 输出没正常结束、不是合法的中间格式 | 12 |
| 模型说解释不了（它选 12 或 13） | 12 / 13 |
| 计划里的目标集合和指令原文写的不一致（多了、少了、换了） | 13 |

最后一条是有意的保守：「所有普通目标」「除 T3 以外」这类不写编号或有排除的说法，交到模型这边也会被拒绝。

**1. 编 llama.cpp**（固定 b6500，提交 a7a98e0；源码包和 sha256 见报告 05a）

```bash
# CPU（卡 05a 的选项）
cmake -S llama.cpp-a7a98e0fffed794396b3fbad4dcdbbc184963645 -B build -G Ninja \
  -DCMAKE_BUILD_TYPE=Release -DGGML_NATIVE=OFF -DGGML_CPU=ON -DGGML_AVX2=ON -DGGML_AVX512=OFF \
  -DGGML_CUDA=OFF -DLLAMA_CURL=OFF -DLLAMA_BUILD_TESTS=OFF -DLLAMA_BUILD_EXAMPLES=OFF \
  -DLLAMA_BUILD_SERVER=ON -DLLAMA_BUILD_NUMBER=6500 \
  -DLLAMA_BUILD_COMMIT=a7a98e0fffed794396b3fbad4dcdbbc184963645
cmake --build build --target llama-server
# NVIDIA GPU（卡 06a 在 L4 上的做法）：同上再加
#   -DGGML_CUDA=ON -DCMAKE_CUDA_ARCHITECTURES=89 ，用 CUDA 12.6 的 nvcc 和 GCC 13
```

**2. 放权重**：把 `config/model.yaml` 里列的 GGUF 文件放进 `model_dir`（默认 `~/edgeai_models`），或者设 `EDGEAI_MODEL_DIR`。权重不进仓库。

**3. 起服务**（只监听 127.0.0.1；先逐个校验 sha256，不对就不启动；日志第一行写明模型和后端）：

```bash
EDGEAI_LLAMA_SERVER=~/llama.cpp-a7a98e0/build/bin/llama-server \
python -m edgeai_mission_interpreter.model_server          # 装好包后也可以用 model_server
```

**4. 切 CPU / GPU、切模型、切模式**：都不用改代码，改 `config/model.yaml` 或设环境变量：

```bash
export EDGEAI_N_GPU_LAYERS=99     # 0 = 纯 CPU；99 = 全部层放 GPU
export EDGEAI_MODEL=A             # B = 7B（默认）；A = 1.5B（兜底）
export EDGEAI_MODEL_MODE=rule     # stacked / model / rule
```

**5. 跑一个用例文件**（冻结命令；服务要先起来）：

```bash
python scripts/predict_cases.py CASES.yaml PREDICTIONS.jsonl --mode model
```

输出给卡 08 的 `tools/score_report.py` 评分；旁边的 `.trace.jsonl` 记每条走的哪条路、模型原文、耗时和输出 token 数。路径里带 heldout 的文件，只有跑分的窗口带 `--scoring-window` 才能跑。

**ROS 节点**：解释在一个后台线程里做，一次一条，模型那几秒不会卡住提交服务和验证。规则答的，intake 的 `model_name` 仍是 `rule-baseline`；模型答的，写模型名、`llama.cpp-a7a98e0` 和提示词版本，`raw_model_output` 是模型原文。没有起模型服务时，规则能答的照常走，规则拒绝的返回 10。

## 局限

- 规则是对着 60 条难例和 420 条 dev 写的，这两份都是开发集；dev 上的分数不能说明没见过的说法会怎样。没见过的说法用另外保留的测试集（held-out，不在仓库里）评估。
- 只认 `T<数字>`、`TC<数字>` 形式的目标 ID；官方目标 ID 格式还没公布。
- 「不猜」只管约束词表里的词。一句话如果用表外的词表达先后或优先级（比如「T1 更 pressing」），解释器看不出来，可能给出缺约束的计划。词表要随新说法补。
- 「不猜」让拒绝变多。拒绝了的指令以后由本地模型来接。
