# 决赛：LLM 和 Stage 3 简明操作

下面所有命令都在 **Edge 容器**里运行。

## 怎么连 Edge

在你自己的电脑上打开终端：Windows 用 PowerShell，Linux 或 Mac 用系统终端。然后运行（IP 和密码找 Yueer）：

```bash
ssh root@<Edge IP>
```

- 第一次连接会问 `Are you sure you want to continue connecting`，输入 `yes` 回车。
- 输入密码时屏幕上不显示任何字符，这是正常的，输完直接回车。
- 登录后进入代码目录：

  ```bash
  cd ~/edgeai_robot_ws
  ```

- 需要几个终端，就开几个窗口，每个窗口都这样登录一次。

## 0. 先更新代码（比赛前做一次）

这些命令在 `real-robot/2026-12-15-merged-main` 分支上。

- Edge 容器能上网：在容器里运行 `git pull`。
- 用离线包部署：先在你电脑的仓库里 `git pull`，再重新打离线包。

## 1. 启动 LLM（Stage 1 之前做，只做一次）

```bash
./tools/finals.sh llm
```

- 加载大约要 1–3 分钟，看到 `LLM ready: OK` 就好了。
- 之后关掉这个终端也没关系，模型会一直在后台运行。
- 再检查一次：运行 `./tools/finals.sh check`，要看到 `LLM health: OK`。
- 不需要另外预热。**不要用 `say` 发测试指令**：`say` 发出的每一句都会写进提交记录，车也会真的去执行。想确认模型正常，用 `check` 就够了。
- 如果报错：把屏幕最后几行发给 Yueer。

## 2. Stage 1 和 Stage 2

照 `docs/finals_team4_playbook.md` 正常做，LLM 不参与这两个阶段。Stage 2 一定要先运行完 `./tools/finals.sh s2-end`，再进入 Stage 3。

## 3. Stage 3（8 分钟）

开两个终端，都登录 Edge 容器并进入 `~/edgeai_robot_ws`。

**终端 A**（看结果，可选）：

```bash
./tools/finals.sh watch
```

**终端 B**：

1. 裁判宣布开始：

   ```bash
   ./tools/finals.sh s3-start
   ```

2. 主办方每给一条英文指令，就发送一次：

   ```bash
   ./tools/finals.sh say "这里粘贴指令原文"
   ```

   - 原文复制粘贴，一个字都不要改，外面加英文双引号。如果指令本身带双引号，外面改用单引号。
   - 等它返回一行结果再发下一条。一般 10 秒左右，最多等 75 秒。
   - `"accepted": true`：接受了，车会自己去执行。
   - `"accepted": false`：系统拒绝了，例如指令做不到。这也是正常结果，会被记录下来。不要改写指令重发。

3. 剩 20 秒左右，或者所有指令都完成了：

   ```bash
   ./tools/finals.sh s3-end
   ```

   确认 `/root/competition_submissions/Team4/stage_3/` 里有文件，然后告诉裁判已完成。

规则：只能原样发送主办方给的指令。不能手动开车，不能修改 LLM 的结果，也不能手动给车分配任务。

## 4. 比赛结束

```bash
./tools/finals.sh llm-stop
```

关掉模型，把 GPU 让出来。

## 出问题时

| 现象 | 怎么办 |
|---|---|
| `say` 显示 `service unavailable` | Edge 端没在运行，检查 `./tools/finals.sh edge` 那个终端 |
| `say` 很久没返回，或者结果是 `no_reply` | 运行 `./tools/finals.sh check`。如果 LLM 不是 OK，再运行一次 `./tools/finals.sh llm`（1–3 分钟），然后重发同一条指令 |
| `llm` 报找不到模型 | 告诉 Yueer，模型文件路径和预期的不一样 |
