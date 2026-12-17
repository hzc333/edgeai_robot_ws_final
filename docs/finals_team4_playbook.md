# Team4 决赛手把手操作手册（2026-12-18 KTH R1 现场版）

> 这份文档面向非代码开发人员：**现场不需要懂代码，只要按顺序复制执行命令。**
> 对日常操作，只需要用 [`tools/finals.sh`](../tools/finals.sh) 这一套简短指令。

---

## 0. 一页总览（先看这 5 件事）

1. **队伍编号固定是 `Team4`**：12 月 17 日组织方通知 Team 2 退赛、我们的上场顺位提前一位，但队伍编号仍然叫 **`Team4`**（`tools/finals.sh` 已默认写死 `TEAM_ID=Team4`、`TEAM_DOMAIN=42`）。
2. **场地与朝向**：决赛场地是 **`5.4 × 5.4 m`**，左下角为原点 `(0, 0)`，`+X` 向东（右）、`+Y` 向北（上），**`yaw = 0.0` 一律朝 `+X`（东）**。
3. **4 台小车的官方映射与起点坐标**（`config/real_robot/robots.yaml` + `config/arenas/final_arena.yaml`）：

| 编号 | 实体车名 | 官方编号 | 组织方域 | Stage 1 起点 `(x, y)` | 车头朝向 | 默认分工 |
|---|---|---|---|---|---|---|
| `1` (`robot_1`) | **Grumpy** | `R1_grumpy` | domain `5` | `(0.40, 0.40)` | `+X` 东 (`yaw=0`) | 探索 + 建图 + 救援 |
| `2` (`robot_2`) | **Bashful** | `R2_bashful` | domain `0` | `(1.20, 0.40)` | `+X` 东 (`yaw=0`) | 探索 + 建图 + 救援 |
| `3` (`robot_3`) | **Dopey** | `R3_dopey` | domain `3` | `(0.40, 1.20)` | `+X` 东 (`yaw=0`) | Stage 1 待命，Stage 2 救援 |
| `4` (`robot_4`) | **Happy** | `R4_happy_wheels` | domain `2` | `(1.20, 1.20)` | `+X` 东 (`yaw=0`) | Stage 1 待命，Stage 2 救援 |

   - **现场如何快速区分 4 台车**：摆放成 `2 × 2` 方阵，全部面向 `+X`（东）。第一排（靠近下边 `y=0.40`）左 Grumpy、右 Bashful；第二排（靠近 `y=1.20`）左 Dopey、右 Happy。
   - **标记规则**：ArUco `DICT_4X4_50`，黑框边长 `0.16 m`，中心离地高度 `0.20 m`，ID **1–15**（`S1..S9` 为单车救援：1 台车进入 `0.5 m` 内停留 `10 s`；`C1..C6` 为双车协同：2 台车同时在 `0.7 m` 内停留 `10 s`）。
4. **三条安全红线（绝对不能碰）**：
   - **不要修改或删掉组织方的目录和进程**：`~/dd2419_ws`、`~/student_ws`、`~/student_release_20261211`、`~/robot_startup`、组织方 R1/R2 终端都不准动，也不要运行 `killall python` / `pkill ros2`。
   - **Happy 上禁用组织方的旧 Pixi 与 CUDA 变量**：`tools/finals.sh` 已自动 `unset CONDA_OVERRIDE_CUDA` 并优先使用 `~/.pixi/bin/pixi`（或离线 `~/edgeai_robot_ws/.bin/pixi`）；**千万不要**在我们的终端里把 `~/robot_startup/bin` 加进 `PATH`。
   - **没完成也必须导出、不打 ZIP**：每个阶段结束后直接由 `finals.sh` 把转换好的官方格式写入 Edge 容器的 **`/root/competition_submissions/Team4/stage_1/`、`stage_2/`、`stage_3/`**（组织方新规禁止只交 zip）。

---

## 1. 今晚（或赛前）5 分钟必做：双系统 Linux 打出本地离线缓存

> **为什么需要这一步？**
> 比赛现场 R1 展厅很可能只连内部比赛网、不能上外网。本仓库 `pixi.lock` 需要 `linux-64` 的 904 个 conda 软件包（下载约 1.5–2 GB）。Windows 无法直接安装并打包 Linux 的 `pixi` 软链接缓存，但你这台电脑是 **Windows + Linux 双系统**，且我们已经在 **`E:\edgeai_offline_cache\`** 放好了仓库源码包、静态 Linux `pixi` 程序和一键脚本。

今晚切到你的 **Linux 系统**，在终端执行下面两步（全程约 5 分钟，只需要这次联网）：

```bash
# 1. 找到 E 盘挂载目录（常见在 /mnt/e 或 /media/$USER/...，先确认一下）
ls /mnt /media/"$USER" 2>/dev/null

# 2. 进入挂载后的 edgeai_offline_cache 目录并运行脚本（把路径换成你实际看到的）
cd /mnt/e/edgeai_offline_cache
bash build_linux_pixi_cache.sh
```

看到输出 **`SUCCESS: Created .../pixi-cache-pkgs.tar.gz`** 后，说明 **`E:\edgeai_offline_cache\pixi-cache-pkgs.tar.gz`** 已准备完成，且已经验证过完整编译通过。明早不管在 Windows 还是 Linux 下带着这一个文件夹去现场，**100% 断网也能 1 分钟装好 Edge 容器和全部 4 台车**。

---

## 2. 到场后部署：把代码和环境装到 Edge 容器与 4 台车

> 先记下组织方现场分配给你的 5 个 SSH 登录信息：
> - Edge 容器：`<EDGE_USER>@<EDGE_IP>`
> - 4 台车：`Grumpy`、`Bashful`、`Dopey`、`Happy` 各自的 `<USER>@<IP>`（通常为 `ubuntu@<IP>` 或车名用户）。

### 方式 A：如果现场可以连外网（GitHub + prefix.dev）

分别 SSH 登录 **Edge 容器** 和 **每台车**，运行完全相同的 4 行（注意核对分支；如果队友已经在 GitHub 把代码合进了 `main`，把 `-b ...` 去掉直接 clone `main` 也可以，或者先用我们验证过的分支 `real-robot/2026-12-15-merged-main`）：

```bash
git clone -b real-robot/2026-12-15-merged-main https://github.com/hzc333/edgeai_robot_ws_final.git ~/edgeai_robot_ws
cd ~/edgeai_robot_ws
./tools/finals.sh install
```

### 方式 B：如果现场无外网（用 `E:\edgeai_offline_cache\` 离线安装）

在你的笔记本上打开终端，对 Edge 容器和每台能用的车各执行 **1 条命令**（脚本会通过 `scp` 自动把 `edgeai_robot_ws.tar.gz`、`pixi-cache-pkgs.tar.gz` 和静态 `pixi` 推上去并自动解压编译）：

- **在 Windows PowerShell 执行：**

```powershell
cd E:\edgeai_offline_cache
.\deploy_offline_from_windows.ps1 -Target root@<EDGE_IP>
.\deploy_offline_from_windows.ps1 -Target <GRUMPY_USER>@<GRUMPY_IP>
.\deploy_offline_from_windows.ps1 -Target <BASHFUL_USER>@<BASHFUL_IP>
.\deploy_offline_from_windows.ps1 -Target <DOPEY_USER>@<DOPEY_IP>
.\deploy_offline_from_windows.ps1 -Target <HAPPY_USER>@<HAPPY_IP>
```

- **如果你电脑启动在 Linux 执行：**

```bash
cd /mnt/e/edgeai_offline_cache
bash deploy_offline_from_linux.sh root@<EDGE_IP>
bash deploy_offline_from_linux.sh <GRUMPY_USER>@<GRUMPY_IP>
bash deploy_offline_from_linux.sh <BASHFUL_USER>@<BASHFUL_IP>
bash deploy_offline_from_linux.sh <DOPEY_USER>@<DOPEY_IP>
bash deploy_offline_from_linux.sh <HAPPY_USER>@<HAPPY_IP>
```

> **如果现场少车（例如 Dopey 坏了 / 不参与）怎么办？**
> 只需要 3 台车（Grumpy=1、Bashful=2、Happy=4）：在下面**所有** `./tools/finals.sh edge` 和 `./tools/finals.sh robot ...` 命令前面加上 `PARKED_ROBOTS=robot_4`！
> 如果只剩 2 台探索车（Grumpy=1、Bashful=2）：前面加上 `PARKED_ROBOTS=""`。

---

## 3. Edge 容器赛前检查与大模型（LLM）预启动

比赛 Stage 3 规定必须跑通本地大模型。在正式开始前 10 分钟，在 **Edge 容器** 上做下面两件事：

### 3.1 启动本地 `llama-server`（放到独立 `tmux` 窗口里常驻）

先向组织方或队友确认 Edge 容器上 **模型权重目录**（常见为 `~/edgeai_models`）和 **GPU 版 `llama-server` 路径**（常见为 `~/llama.cpp-a7a98e0/build/bin/llama-server`）：

```bash
tmux new -s llm
cd ~/edgeai_robot_ws
export EDGEAI_MODEL_DIR="${EDGEAI_MODEL_DIR:-$HOME/edgeai_models}"
export EDGEAI_LLAMA_SERVER="${EDGEAI_LLAMA_SERVER:-$HOME/llama.cpp-a7a98e0/build/bin/llama-server}"
export EDGEAI_MODEL=E EDGEAI_N_GPU_LAYERS=99 EDGEAI_MODEL_MODE=model_veto
pixi run --frozen python3 -m edgeai_mission_interpreter.model_server
```

- 正常会看到 `sha256 ok` 和 `offloaded .../29 layers`（如果报错找不到模型或权重路径不同，把 `EDGEAI_MODEL_DIR` / `EDGEAI_LLAMA_SERVER` 改成机器上真实路径；若 Edge 没有可用 GPU 只能跑 CPU 时，改用 `EDGEAI_MODEL=B EDGEAI_N_GPU_LAYERS=0` 并提前发一条指令预热）。
- 按 `Ctrl+B` 再按 `D` 让 `llm` 后台继续跑，不要关掉它。

### 3.2 一键检查提交目录权限与 LLM 连通性

在 Edge 容器新开一个终端：

```bash
cd ~/edgeai_robot_ws
./tools/finals.sh check
```

必须看到 **`writable: True`**（会测试 `/root/competition_submissions/Team4` 可写可读可删）和 **`LLM health: OK`**。

---

## 4. 正式上场手把手全流程（照着一步一步敲）

### 阶段 0：摆车 + 启动底盘 + 连上 Edge 与 4 台车

1. **摆车（2×2 网格，车头全部朝 `+X` 东，和组织方确认起点线）**：
   - `Grumpy (1)` 放 `(0.40, 0.40)`，`Bashful (2)` 放 `(1.20, 0.40)`，`Dopey (3)` 放 `(0.40, 1.20)`，`Happy (4)` 放 `(1.20, 1.20)`。
2. **确认组织方在每台车上的硬件栈已启动**：每台车已有组织方的 `robot_start.sh --all`（R1）与通信桥（R2）在跑。
3. **打开 7 个终端窗口（笔记本上分好组，推荐车端全进 `tmux` 防止 Wi-Fi 瞬断进程退出）**：
   - **终端 E1（Edge 启动窗口）**：
     ```bash
     cd ~/edgeai_robot_ws
     ./tools/finals.sh edge
     ```
     屏幕上会印出一行 **`RUN_ID : run-20261218T...-team4001`**，**立刻复制这个 `RUN_ID`**！
   - **终端 R1（SSH 连 Grumpy）**：
     ```bash
     tmux new -s bot
     cd ~/edgeai_robot_ws
     ./tools/finals.sh robot 1 <粘贴刚刚复制的RUN_ID>
     ```
   - **终端 R2（SSH 连 Bashful）**：
     ```bash
     tmux new -s bot
     cd ~/edgeai_robot_ws
     ./tools/finals.sh robot 2 <粘贴刚刚复制的RUN_ID>
     ```
   - **终端 R3（SSH 连 Dopey）**：
     ```bash
     tmux new -s bot
     cd ~/edgeai_robot_ws
     ./tools/finals.sh robot 3 <粘贴刚刚复制的RUN_ID>
     ```
   - **终端 R4（SSH 连 Happy）**：
     ```bash
     tmux new -s bot
     cd ~/edgeai_robot_ws
     ./tools/finals.sh robot 4 <粘贴刚刚复制的RUN_ID>
     ```
   - **终端 E2（Edge 操作员主控窗口）**：
     ```bash
     cd ~/edgeai_robot_ws
     ./tools/finals.sh status
     ```
     等几秒钟后确认状态就绪，没有报错。

---

### Stage 1：建图与目标识别（限时 6 分钟）

1. **裁判说开始，在 终端 E2 敲**：
   ```bash
   ./tools/finals.sh s1-start
   ```
   - `Grumpy (1)` 和 `Bashful (2)` 会开始自主探索建图并找 ArUco 标记；`Dopey (3)` 和 `Happy (4)` 会在原地待命。
2. **时间快到（剩最后 15–20 秒时，或已建图完成时），在 终端 E2 敲**：
   ```bash
   ./tools/finals.sh s1-end
   ```
   - 这一步会自动完成：结束探索（如果还在跑就发 `handover`） -> 冻结地图和目标清单（`finalize`） -> 转成官方格式写入 **`/root/competition_submissions/Team4/stage_1/`**。
3. **核对文件并通知组织方**：命令结尾会 `ls -lh` 列出 `stage_1/` 目录，确认里面有 `map.pgm`、`map.yaml`、`targets.csv`、`robots.csv`。然后告诉裁判/组织方：
   > “Team4 Stage 1 已完成，提交文件已写入 `/root/competition_submissions/Team4/stage_1/`。”

---

### 可选步骤：Stage 1 失败后的官方恢复（仅当 Stage 1 没建好且组织方批准时才做！）

如果 Stage 1 地图彻底失败或漏了重要目标，**不要强行用坏图跑 Stage 2**，立刻向裁判申请 Stage 1 Recovery：

1. 在组织方监督下，把 4 台车人工搬回各自 Stage 1 起点坐标（`(0.4,0.4)`, `(1.2,0.4)`, `(0.4,1.2)`, `(1.2,1.2)`，全部朝 `+X` 东）。
2. 确认 Edge 容器中 `/root/competition_recovery/Team4/stage_2/` 里组织方已经放好了 `map.yaml`、`map.pgm`、`targets.csv`（可以先 `ls -la /root/competition_recovery/Team4/stage_2/` 看一眼）。
3. 在 **终端 E2** 执行：
   ```bash
   ./tools/finals.sh recover Jingwei
   ```
   （如果批准的组织方负责人叫别的名字，把 `Jingwei` 换成对方名字。）

---

### Stage 2：自主协同救援（限时 8 分钟）

1. **裁判宣布 Stage 2 开始，在 终端 E2 敲**：
   ```bash
   ./tools/finals.sh s2-start
   ```
   - 系统会自动给 4 台车分派单车目标（`S*`）和双车协同目标（`C*`）。
2. **救援全部结束，或者倒计时剩最后 15–20 秒时，在 终端 E2 敲**：
   ```bash
   ./tools/finals.sh s2-end
   ```
   - 自动发送 `freeze` 让车队安全停稳，并导出官方格式到 **`/root/competition_submissions/Team4/stage_2/`**。
3. **核对文件并通知组织方**：确认目录里有 `task_allocation.csv`、`rescue_results.csv`、`robots.csv`，然后告诉组织方：
   > “Team4 Stage 2 已完成，提交文件已写入 `/root/competition_submissions/Team4/stage_2/`。”

---

### Stage 3：自然语言指令实时更新救援（限时 8 分钟）

1. **准备监控窗口：在 终端 E3（SSH 连 Edge）敲**：
   ```bash
   cd ~/edgeai_robot_ws
   ./tools/finals.sh watch
   ```
   这个窗口会实时打印模型解析出的内容和是否被接收。
2. **裁判宣布 Stage 3 开始，在 终端 E2 敲**：
   ```bash
   ./tools/finals.sh s3-start
   ```
3. **每当组织方发来一条英文指令时，在 终端 E2 原字复制粘贴发送**（注意保留外面的英文双引号，千万不要改指令里的单词，因为提交文件 `instructions.json` 必须记录原字文本）：
   ```bash
   ./tools/finals.sh say "Send R1_grumpy and R2_bashful to C1 via (2.0, 2.5)"
   ```
   - 看返回结果里的 `"accepted": true`；如果是 `false`，会在 `"message"` 和 终端 E3 里看到拒收原因（比如该车已退出、坐标出界等，属于规则允许的合法拒绝）。
   - 如果需要连发多条指令，等上一条返回后再发下一条（命令自带 75 秒等待回复）。
4. **倒计时剩最后 15–20 秒或全部完成时，在 终端 E2 敲**：
   ```bash
   ./tools/finals.sh s3-end
   ```
   - 自动完成 `finish`，把模型记录和救援结果导出到 **`/root/competition_submissions/Team4/stage_3/`**。
5. **核对文件并通知组织方**：确认目录里有 `instructions.json`、`llm_outputs.json`、`task_updates.json`、`rescue_results.csv`、`robots.csv`，然后告诉组织方：
   > “Team4 Stage 3 已完成，提交文件已写入 `/root/competition_submissions/Team4/stage_3/`。”

---

## 5. 现场急救手册（出事直接翻这里）

| 突发状况 | 立刻怎么处理 |
|---|---|
| **车要撞墙、要撞人、失控乱跑** | 在 终端 E2 立刻执行 `./tools/finals.sh stop`（发软件急停），同时按组织方实体急停/请组织方按远程 STOP |
| **某个阶段时间到了但节点卡死/已经崩了，怎么交文件？** | 不要慌，在 终端 E2 执行强行离线补交导出：`./tools/finals.sh force-export 1`（或 `2` / `3`），会用 `--no-call` 把磁盘里已有结果转成官方格式交上去 |
| **某台车的 SSH 窗口突然断线了** | 车在 `tmux` 里还会继续跑。重新 SSH 上去执行 `tmux attach -t bot` 就能看回原窗口 |
| **某台车彻底死机/失联，后续阶段只用剩下的车** | 如果必须在某阶段中途让某台车被剔除，可对 Stage 3 发自然语言声明某车不可用；若重开跑，在 Edge 和其余车前加 `PARKED_ROBOTS=robot_4`（3 车）或 `PARKED_ROBOTS=""`（2 车） |
| **Edge 需要全部重开** | 在 E1 按 `Ctrl+C`，去 4 台车 `tmux` 按 `Ctrl+C`，然后跑 `./tools/finals.sh edge` 拿到新 `RUN_ID`，再重新启动 4 台车 |

### 比赛结束：收尾与清理（必须做！）

1. 在 终端 E1 和 4 台车的 `tmux` 里按 `Ctrl+C` 停止我们自己的 ROS 节点（不要按组织方的 R1/R2 窗口）。
2. 在各台机器上执行清理前检查并把自己的 `~/edgeai_robot_ws/runs/` 拷贝回自己电脑留档：
   ```bash
   ros2 daemon stop
   pgrep -af edgeai_robot_ws   # 确认没有任何输出；如果有，用 kill -INT <PID>
   ```
3. 确认 `/root/competition_submissions/Team4/` 里的 `stage_1`、`stage_2`、`stage_3` 组织方都已经验收通过后，除非组织方明确同意保留，否则删除我们自己的工作目录并退出：
   ```bash
   cd ~ && rm -rf ~/edgeai_robot_ws && test ! -e ~/edgeai_robot_ws && echo removed
   ```

---

## 6. 明天上场能不能直接让 AI 连 SSH 帮你全权代操作？

说实话，**不要把这件事当作唯一方案，只能当作“有条件时的辅助”**：

1. **网络前提**：AI 运行在云端。明天只有当你的笔记本**同时满足两个条件**时，AI 才能像 12 月 15 日那样帮你连 SSH：
   - 你的电脑能上外网（例如手机 5G USB 共享 / 热点）；**且同时**
   - 你的电脑能连到比赛场地局域网 / Edge 容器与 4 台车的 SSH IP。
   一旦比赛内网隔绝外网、或笔记本 Wi-Fi 只能切一边，AI 会**完全失联**，哪怕你想问一句话都发不出去。
2. **计时风险**：Stage 1 只有 **6 分钟**、Stage 2 和 Stage 3 各只有 **8 分钟**。云端 AI 每走一轮“看输出 → 思考 → 调工具执行 SSH”要耗掉 10–30 秒甚至更久，中间一旦卡在等待命令或超时，非常容易错过在结束前 15 秒执行 `s1-end` / `s2-end` / `s3-end` 导出提交文件的窗口。
3. **最稳的做法**：
   - 今晚在 Linux 把 `E:\edgeai_offline_cache\pixi-cache-pkgs.tar.gz` 打出来；
   - 到现场如果能上网，可以让 AI 帮你快速看一眼环境检查或帮忙排错；
   - **真正进入 6 分钟 / 8 分钟比赛计时后，你自己按第 4 节照敲那几行 `./tools/finals.sh` 命令**——总共不到 10 个命令，每一条都是 1 秒触发、确定执行，比让 AI 隔着网络代敲稳得多。
