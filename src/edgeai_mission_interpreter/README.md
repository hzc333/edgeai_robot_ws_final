# edgeai_mission_interpreter

Task 2B 任务解释器：把一条自然语言指令变成候选步骤（`MissionStep` 的五项）。每条指令都先交给**本地模型**（llama.cpp 跑的 Qwen，默认 Qwen3-14B，`EDGEAI_MODEL=C` 切回 Qwen2.5-14B，`B` 是 7B），模型的原文照记；规则基线不再给计划，只在模型之后检查：规则认出的问题（注入、底层运动、条件或备选、「或」、目标没说清）可以否决模型的计划（默认 `model_veto`，卡 10a）。计划再过验证器。模型层见下面「本地模型」一节。

`mission_interpreter` ROS 节点提供异步提交服务 `/edge/submit_mission`；验证由独立的验证器执行。
本地启动和验收见仓库 `docs/task2b_local_ros2.md`。

## 文件清单

| 文件 | 作用 |
|---|---|
| `edgeai_mission_interpreter/interpreter.py` | 规则解释器：`interpret(instruction, registry, policy)` |
| `edgeai_mission_interpreter/policy.py` | 读取和检查策略表 |
| `config/policy.yaml` | 策略表：规则书和接口没定下来的四种情形怎么处理 |
| `edgeai_mission_interpreter/model.py` | 模型层：读配置、四种模式（model_veto / model / stacked / rule）、调本机 llama-server、出错退回 10/11/12、语义检查 13 |
| `edgeai_mission_interpreter/converter.py` | 中间格式 → 步骤的确定性转换：step_id、前置、priority 数值都由这里算 |
| `edgeai_mission_interpreter/model_server.py` | 启动本机 llama-server：校验权重 sha256，打印用的哪个后端 |
| `config/model.yaml` | 模型层配置：模式、模型、权重路径、GPU 层数、线程、超时 |
| `prompts/en-v*.txt` | 英文提示词，带版本号；默认 `en-v5`（卡 05d），`en-v5b` 是它的上一稿，留给 7B 比较 |
| `edgeai_mission_interpreter/stage3.py` | Stage 3（卡 10b）：给模型看的目标、步骤和机器人，输出约束，模型读出的意思 → Ye 的 update_json，调服务前的检查，计划的记忆 |
| `prompts/en-s3-v*.txt` | Stage 3 英文提示词；默认 `en-s3-v6`（v2 加「暂缓」，v3、v4 是在开发集上改的两轮，v5 加「加派几台」，v6 加途经点和「车退出」） |
| `scripts/predict_stage3.py` | 用模型和调用前检查跑一份 Stage 3 用例文件（卡 08g 格式，开发评测用） |
| `test/test_stage3.py` | 坐标换算、每条检查、车名别名、两个开关、暂缓、MODIFY 的完整定义、revision 和步骤的记忆；开关关着时每份 update_json 都过 Ye 的 `parse_update` |
| `scripts/predict_frozen.sh` | 冻结入口：启动本机 CPU 服务，调用 `predict_cases.py` 和验证器，输出一份 JSONL |
| `test/test_converter.py` | 顺序、并行、汇合、多重依赖、优先级的转换；格式错误一律拒绝；先后词、排除、按类别选目标；目标集合检查 |
| `test/test_model_layer.py` | 用模型替身测四种接法、10/11/12/13、请求里限定目标编号、配置和权重校验 |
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

规则基线看不懂就拒绝，不给可能错的计划。错计划结构合法，验证器拦不住。默认的 `model_veto` 模式下，规则不再自己给计划，它的拒绝理由只用来否决模型的计划（见「本地模型」）。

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
| `model_veto`（默认） | 每条指令先交模型。模型给出计划后，规则也读一遍：规则认出的问题（`stacked` 下规则直接返回的那些拒绝）否决这份计划，intake 的问题说明以「规则检查否决了模型的计划：」开头，后接规则原话；规则没读懂（「不猜」、指代没认出、自环）不否决。模型自己拒绝时不再问规则 |
| `model` | 每条指令只交模型，只有转换器的检查能拦下 |
| `stacked`（决赛不用） | 规则给出计划就交验证器，即使验证失败也不重试。只有「约束词没有被任何规则用上，不猜」和两种指代没认出的码 13（「前置条件没有指明是哪些目标」「先后关系没有指明目标」，比如 the first two、the others），以及规则得出了指令没说过的「等待自己」的步骤（卡 05e），才调模型。规则识别出的歧义、矛盾或不支持的内容直接返回 |
| `rule`（决赛不用） | 只用规则，和以前完全一样 |

决赛规则书草稿（12/03）4.1 要求用 LLM 理解指令，5.3 禁止硬编码回答、绕过 LLM，所以决赛只用 `model_veto` 或 `model`。`stacked` 和 `rule` 留着做对照。卡 10a 在 L4 上比较的数字见报告 10a：三组开发集合计 368 条，`model_veto` 和 `model` 通过数差 1 条，错计划少 5 条。

**中间格式**：模型不写 step_id、前置和 priority 数值，只输出「分组 + 每组等哪几组或哪几个目标 + 优先级分层」，或者「解释不了」（码 12、13），由 `converter.py` 算成步骤。格式说明写在 `converter.py` 开头。每次请求的 JSON schema 把目标编号限定为指令原文里出现过的那些；指令按类别或范围选目标时（all、the rest、normal、cooperative、T1 thru T5 等），再加上注册表里的全部目标。

转换器还替模型守几条（卡 05d）：
- 指令里一个表示先后的词都没有时，去掉模型给的先后关系（7B 常把「T3 最急」写成「T3 先做」）；
- 没排进优先级的目标放进最低一层；
- 原文照抄的时限和机器人，比较时忽略大小写、空格、`_` 和 `-`；原文没点名的机器人（"two bots" 被写成 robot_1）忽略并记一条备注；
- 互相等待成环时照样转换，交验证器报 105，和规则一样；
- 同一个目标出现在两组时，按策略 `duplicate_target=merge` 合并到第一次出现的位置（卡 10a）；
- 明确不救的目标（except、skip、scratch、don't touch、do not save 等）可以不在计划里；同一分句里有 before、after、until 的「don't rescue」是先后，不算。

**出错退回**，都不给计划、不崩溃，`notes` 里写明走的哪条路：

| 情况 | 问题码 |
|---|---|
| 模型服务连不上、回复格式不对 | 10 |
| 超过 `timeout_s` | 11 |
| 输出没正常结束、不是合法的中间格式 | 12 |
| 模型说解释不了（它选 12 或 13） | 12 / 13 |
| 计划里的目标集合和指令原文写的不一致（多了、少了、换了） | 13 |

最后一条有两个例外：指令明确跳过或取消的目标（except T5、skip TC1、scratch T3、don't touch t3；带 if 的跳过不算）可以不在计划里；按类别选目标时，计划可以用注册表里原文没写的目标。

### 编译与权重

使用卡 05a 固定的 llama.cpp b6500 源码包，提交 `a7a98e0fffed794396b3fbad4dcdbbc184963645`。在解压后的源码根目录用 Bash 执行。CPU 配置沿用 05a，L4 配置沿用 06a。L4 需要 CUDA 12.6、GCC 13 和 Yueer 批准的时段。

```bash
backend=cpu                      # 编 L4 版时设为 cuda
gpu_flags=(-DGGML_CUDA=OFF)
if [[ $backend == cuda ]]; then
  gpu_flags=(-DGGML_CUDA=ON -DCMAKE_CUDA_ARCHITECTURES=89
             "-DCMAKE_CUDA_COMPILER=$(command -v nvcc)"
             "-DCMAKE_CUDA_HOST_COMPILER=$(command -v g++)")
fi
cmake -S . -B "build-$backend" -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DGGML_NATIVE=OFF -DGGML_CPU=ON -DGGML_AVX2=ON -DGGML_AVX512=OFF \
  -DGGML_HIP=OFF -DGGML_VULKAN=OFF -DGGML_SYCL=OFF -DGGML_METAL=OFF \
  -DGGML_OPENCL=OFF -DGGML_RPC=OFF -DGGML_BLAS=OFF "${gpu_flags[@]}" \
  -DLLAMA_CURL=OFF -DLLAMA_BUILD_TESTS=OFF -DLLAMA_BUILD_EXAMPLES=OFF \
  -DLLAMA_BUILD_SERVER=ON -DLLAMA_BUILD_NUMBER=6500 \
  -DLLAMA_BUILD_COMMIT=a7a98e0fffed794396b3fbad4dcdbbc184963645
cmake --build "build-$backend" --target llama-server
export EDGEAI_LLAMA_SERVER="$PWD/build-$backend/bin/llama-server"
```

把模型 B 的两片 GGUF 放在同一目录，保留 `config/model.yaml` 中的文件名。模型 A 用表中的单个 GGUF。常规服务默认从 `~/edgeai_models` 读权重，本机评测副本在 `~/Downloads/edgeai-05a`。每次启动都会逐片核对表中的 SHA-256，校验失败会以退出码 2 停止。权重留在仓库外。

### 起服务、切换模式

Python 环境按团队仓库的 `pixi.lock` 复现。本机验证版本为 Python 3.12.14、PyYAML 6.0.3、jsonschema 4.26.0、pytest 8.4.2 和 setuptools 79.0.1。在包源码目录启动服务。

```bash
cd ~/edgeai_ws_card05b/src/edgeai_mission_interpreter
export EDGEAI_PYTHON="$HOME/edgeai_robot_ws/.pixi/envs/default/bin/python"
export EDGEAI_MODEL_DIR="$HOME/Downloads/edgeai-05a"
export EDGEAI_MODEL=B EDGEAI_MODEL_MODE=model_veto EDGEAI_N_GPU_LAYERS=0
# 用本机已编的 CPU 版时指定这一行；自己编译时沿用上一节的路径。
export EDGEAI_LLAMA_SERVER="$HOME/edgeai_llm_models/build/bin/llama-server"
"$EDGEAI_PYTHON" -m edgeai_mission_interpreter.model_server
```

启动日志先显示 B 的 `sha256 ok for 2 file(s)`，然后显示 `backend CPU`。L4 使用 CUDA 版可执行文件和 `EDGEAI_N_GPU_LAYERS=99`，核对服务端日志的 `offloaded 29/29 layers`。配置默认模型是 E（Qwen3-14B，12/09 从 C 换过来，见卡 11b），要放 GPU，服务端自动加 `--jinja` 和关掉思考模式的参数，日志是 `sha256 ok for 1 file(s)`；笔记本 CPU 上像上例一样设 `EDGEAI_MODEL=B`。切模型用 `EDGEAI_MODEL=A`、`B`、`C`、`D` 或 `E`（C 是 Qwen2.5-14B，D 是 Qwen3-8B），切提示词版本用 `EDGEAI_PROMPT_VERSION`，切模式用 `EDGEAI_MODEL_MODE=rule`、`model` 或 `stacked`。服务端和客户端用同一组设置，切模型或后端后重启服务。纯规则模式可直接运行客户端。线程数可用 `EDGEAI_MODEL_THREADS` 设置，单条超时由 `config/model.yaml` 的 `timeout_s` 控制。

### 冻结预测命令

在 Linux 上从源码运行。以下命令自动启动和关闭服务，只需提供一个 v1 YAML 用例文件和一个尚不存在的输出文件。它固定用提示词 en-v5、`model_veto` 模式和真实验证器，保留输入顺序并开启提示词缓存。模型默认是 C（14B），后端默认是 CPU 8 线程；在 GPU 上用 `EDGEAI_N_GPU_LAYERS=99` 和 CUDA 版 `EDGEAI_LLAMA_SERVER` 指定，在 CPU 上用 `EDGEAI_MODEL=B` 切回 7B，所用参数写进输出旁边的 `.meta.json`。卡 05d 冻结时用的命令见报告 05d。需要 Bash、unshare（允许用户和网络命名空间）、ip、curl 和上述 Python 环境。

```bash
~/edgeai_ws_card05b/src/edgeai_mission_interpreter/scripts/predict_frozen.sh CASES.yaml PREDICTIONS.jsonl
```

独立评分窗口在同一入口的两项路径前加 `--scoring-window`，每份隔离集各跑一次。输入、输出和评分明细均由评分窗口保管，只回传汇总。脚本在仅有 loopback 的网络命名空间中校验权重，等待服务就绪，完成后只留下预测 JSONL 和记录参数与哈希的 `.meta.json`（不含用例内容和模型原文）。本机默认 Python、权重、服务程序分别位于上例的 Pixi 环境、`~/Downloads/edgeai-05a`、`~/edgeai_llm_models/build/bin/llama-server`。其他机器可用上述路径变量指定本机副本。

开发评测可在已启动服务的另一个终端切到同一包目录，用 `"$EDGEAI_PYTHON" scripts/predict_cases.py CASES.yaml PREDICTIONS.jsonl --mode model` 单测模型。这个入口额外保存 `.trace.jsonl`（路由、耗时、token 和原文）及 `.meta.json`（参数和哈希）。卡 08 的 `tools/score_report.py` 可以直接读取预测 JSONL。

**ROS 节点**：解释在一个后台线程里做，一次一条，模型那几秒不会卡住提交服务和验证。规则答的，intake 的 `model_name` 仍是 `rule-baseline`；模型答的，写模型名、`llama.cpp-a7a98e0` 和提示词版本，`raw_model_output` 是模型原文。没有起模型服务时，规则能答的照常走，需要调模型的请求返回 10，规则识别出的问题保留原错误码。

### 部署时要注意

下面几条来自报告 06r（11/23 在 R1 测试容器上从新目录照本节装一遍）和报告 05c（12/01 接正式任务分配器的整链）。照上面几步做到一半会卡住的地方：

1. **llama.cpp 源码包**：用卡 05a 下载的 `llama.cpp-a7a98e0.tar.gz`，sha256 `4d78e6aa4a9124b58dff994416525294fbab2990fe905a640d4cbd26bf563a31`。R1 测试容器上系统自带的 GNU tar 1.35 解包会报 `Cannot open: Function not implemented`，改用 Python：`python -c "import tarfile,sys; tarfile.open(sys.argv[1]).extractall(sys.argv[2], filter='data')" 源码包 目标目录`。
2. **没有 sudo 时的 CUDA 12.6 和 GCC 13**：在自己的目录里用 conda-forge 装一套（`cuda-nvcc 12.6`、`cuda-cudart-dev 12.6`、`libcublas-dev 12.6`、`gxx_linux-64 13`，约 1.8 GB，要联网）。系统 GCC 15 不能给 CUDA 12.6 当主机编译器。
3. **起 CUDA 版服务前**：把装 cudart、cuBLAS 的目录加进库路径，比如 `export LD_LIBRARY_PATH=<那套 conda 环境>/lib`，否则 llama-server 找不到库。
4. **离线时的 Python 环境**：`pixi install` 要联网。离线时可以借一个现成的、Python 版本相同（3.12）且带 PyYAML 的环境起模型服务；ROS 节点要用带 rclpy 的 Jazzy 环境。
5. **借现成的 ROS 环境编工作区**：在仓库根目录 `export CONDA_PREFIX=<那个环境>; export PATH="$CONDA_PREFIX/bin:$PATH" ROS_DISTRO=jazzy; source tools/pixi_activate.sh; source "$CONDA_PREFIX/setup.bash"; colcon build --symlink-install`（12 个包约 40 秒）。
6. **`tools/task2b/env.sh` 的 `CONDA_PREFIX`**：没设时它默认用工作区自己的 `.pixi/envs/default`；那个目录不存在时 `setup.bash` 报 No such file，后面所有节点都起不来。用借来的环境时先 `export CONDA_PREFIX=...`。
7. **`set -u`**：Jazzy 的 `setup.bash` 引用未定义变量，在 `set -u` 的脚本里 source 会直接失败；source 前先 `set +u`。
8. **模型服务要单独起**：`tools/task2b/launch_mock.sh` 和正式启动都不会起 `model_server`。默认模式下每条指令都要模型，先起它，且和解释器节点在同一个网络命名空间（两边都只用 127.0.0.1）。没起时每条指令都得到问题码 10。`launch_mock.sh` 只测 ROS 链路，默认用 `rule` 模式，不需要模型；要连模型就先起服务，再设 `EDGEAI_MODEL_MODE=model_veto`。
9. **预热**：服务刚起来时第一条模型调用要先处理整段提示词。L4 上第一条 1.27 s，先发一条预热请求后第一条 0.81 s（报告 06r）；笔记本 CPU 上第一条实测 56.6 s（报告 05c），离 60 s 超时只差 3 s 多。服务起来后先发一条与比赛无关的指令预热，再开始比赛。
10. **超时 `timeout_s: 60`**：L4 上最慢一条 4.8 s，足够；笔记本 CPU 上 05b 评测里最慢一条 52.9 s（报告 05b；那次每轮新起服务，最慢的可能就是没预热的第一条，未核实）。换到 CPU 节点时按实测调大，并且一定先预热。

## Stage 3 任务更新（卡 10b）

决赛规则书的 Stage 3 会追加指令：给已有目标加派或改派机器人，按坐标或相对已知目标新建目标，修改进行中的任务。更新交 Ye 的 `/edge/submit_rescue_update`（`SubmitRescueUpdate.srv`，说明见仓库 `docs/stage3_rescue_integration.md`）。`config/model.yaml` 的 `output` 选路：

- `mission_plan`（默认）：Task 2B 的老路，计划交验证器节点，发 `/edge/mission_plan`。
- `rescue_update`：每条指令交模型（提示词 `stage3_prompt_version`，默认 `en-s3-v6`），读出的意思由 `stage3.build_update` 转成 update_json version 1，检查通过后调 Ye 的服务；intake 照旧发。规则在这条路上不答也不否决：它不认识 S1、C1、V1 这类编号，还把坐标和机器人名当成禁止内容。

**分工**：模型只写意思（哪个目标或新目标的位置、几台、点名的车、排除的车、从哪个目标调走、先后、优先级）。代码分配 V1、V2…，把相对位置换成 map 坐标（接口规定由调用侧换算），没有未完成步骤的目标写 `ADD`，有的写 `MODIFY` 并带完整的新定义，再填 `release_step_ids` 和 `predecessor_step_ids`。

**调用前的检查**（只用现有问题码）：目标不在冻结清单和本计划的虚拟目标里（102）；车不存在或名字有歧义（13）；坐标出地图（13）；车数超过上限（13，「人数超过上限」，上限是配置 `stage3_max_robots`，默认 3，和 Ye 的协调器一致；「加派一台」由代码按步骤现有人数或目标类型加 1）；同一虚拟目标的步骤有单车也有多车（13，两台和三台都算协同）；同一台车既点名又排除（13）；暂缓或暂停（13，语义还没定义，不当成取消）。13 的 detail 以检查名开头。

**车名**：系统内部只用 `robot_1`…`robot_4`。别名（例：Grumpy → robot_1）读仓库配置目录下的 `real_robot/robot_aliases.yaml`（`EDGEAI_CONFIG_DIR`，或节点参数 `config_dir`），文件不存在就当没有别名。大小写不同只在指向唯一一台车时算同一个名字，否则报歧义。组织方的官方车号（`R1`/`R1_grumpy`、`R2`/`R2_bashful`、`R3`/`R3_dopey`、`R4`/`R4_happy_wheels`，12-15 的提交说明）按队里的车名自动加成别名（`stage3.OFFICIAL_ROBOTS`），跟着 `robot_aliases.yaml` 里 Grumpy 等指向哪台 `robot_N` 走。

**两个开关**（`config/model.yaml`，默认开）：Ye 在共享分支 `feature/stage3-assignment-constraints`（1bdad3e）实现了步骤里的 `excluded_robot_ids`（排除车，系统 ID）和 `{"operation": "CANCEL", "step_id": ...}`（取消，只带这两项）。`stage3_excluded_robots`、`stage3_cancel` 打开时发这两样；关掉时这两类指令拒绝，原因写「接口不支持」。要取消的目标在计划里没有未完成步骤时拒绝。

**计划的记忆**：节点记住 `mission_id`（第一条用新 ID，或沿用正在执行的计划）、上次服务返回的 `revision`（下次的 `base_revision`；被拒时取回复里的当前版本）和自己提交过的完整步骤定义（`MODIFY` 要用）。`update_id` 是这条指令的 ID。`run_id`、`map_id`、`map_revision`、`target_revision` 取 `/competition/state`。

**导出**：`ros2 service call /edge/export_interpreter_records std_srvs/srv/Trigger '{}'` 把 `instructions.json` 和 `llm_outputs.json` 写到参数 `export_dir`（冻结清单在运行目录 `task1/` 下时默认 `<运行目录>/exports/interpreter`）。时间以 Stage 3（`PHASE_TASK2B`）开始为零点，用节点的 ROS 时钟，所以节点要和系统其他部分用同一个 `use_sim_time`。格式按组织方 12-15 的 Submission Interface Guide：两个文件都是 JSON 数组，`instructions.json` 每条 `{instruction_id, time_s, text}`（原文不改），`llm_outputs.json` 每条 `{instruction_id, time_s, output}`；`output` 里是模型原话 `model_text`、由它生成的更新 `update`（车号换成官方编号）和结果 `result`（accepted / refused 加 `reasons` / no_reply / pending）。完整记录（检查、每次提交和回复）另写 `interpreter_records.json`，不是提交文件。

**途经点和退出的车**（en-s3-v6，对接 Ye 的 fd40550）：任务的可选项 `via` 是按顺序要经过的点，写法和新目标的 `location` 一样（坐标、相对某目标、两目标中点），代码换算成地图坐标写进步骤的 `waypoints`，越界按「超出地图」拒绝；改已有步骤（MODIFY）时没写 `via` 就保留原来的途经点。顶层可选项 `unavailable` 是本阶段整体退出的车，写进 update_json 顶层的 `unavailable_robot_ids`；只有退车的指令 `tasks` 为空。和点名的车一样，指令里没提到的名字不算；同一条指令既让某车退出又点名派它，按「同一台车既点名又排除」拒绝。退出的车如果是其他未完成步骤的指定车，代码会顺带对这些步骤发 MODIFY，把它从指定车里去掉，不然协调器会一直等这台车。退回旧行为：`EDGEAI_PROMPT_VERSION_S3=en-s3-v5`。

**方向**：east = +x、west = −x、north = +y、south = −y（`stage3.DIRECTIONS`），按场地坐标系，不是真实地理方向；组织方 12-16 邮件确认。接口的字段名、操作和检查都集中在 `stage3.py` 开头一处。

## 局限

- 规则是对着 60 条难例和 420 条 dev 写的，这两份都是开发集；dev 上的分数不能说明没见过的说法会怎样。没见过的说法用另外保留的测试集（held-out，不在仓库里）评估。
- 只认 `T<数字>`、`TC<数字>` 形式的目标 ID；官方目标 ID 格式还没公布。
- 「不猜」只管约束词表里的词。一句话如果用表外的词表达先后或优先级（比如「T1 更 pressing」），解释器看不出来，可能给出缺约束的计划。词表要随新说法补。
- 「不猜」让规则的拒绝变多。默认模式下规则的「不猜」不否决模型的计划，只有规则认出的问题才否决。
