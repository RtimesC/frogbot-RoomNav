# RoomNav Bridge

[真实录像推理（M5.0B）](#video-m4) · 严格日志回放（M5.0A）

下文的 replay_m4 入口只做离线回放。RoomNav 复算并校验完整 M4 决策，ROS 2 发布状态和诊断。它不打开相机、不加载检测模型、不调用在线规划器，也不连接 Nav2 或发布底盘指令。M5.0A 是本仓库的迁移阶段，独立于算法仓库的 M5 跨场景研究。

## 一条命令验收

在 WSL Ubuntu 22.04 的 Frogbot 仓库根目录运行。要求 ROS 2 Humble、colcon、pytest 和已有的 RoomNav 虚拟环境。无须整车构建、固件子模块或 Jetson。

```bash
bash src/roomnav/roomnav_bridge/test/verify.sh
```

默认核心仓库为 `~/projects/room-sign-guided-navigation`，可传 `--root /path/to/room-sign-guided-navigation`。仅使用可信的本地仓库和环境。测试脚本在子进程中使用系统 ROS 工具、仅限本机的 DDS 和域 85。若域被占用，另设 `ROOMNAV_TEST_DOMAIN`。

脚本只构建本包，运行协议测试，再启动独立订阅端与已安装的 ROS 发布进程。验收使用本地 `outputs/m4-engineering/isaac-*/episode.jsonl`，原始素材不随本包提交。

| 目录 | 策略 | 事件数 | 帧数 |
|---|---|---:|---:|
| isaac-sequential | sequential | 89 | 64 |
| isaac-reviewed | rule | 86 | 64 |
| isaac-qwen | qwen | 90 | 64 |

基线为 RoomNav `bf38235`、Frogbot `e216ae1`。订阅端核对每条事件的序号、帧、时间、轨迹、状态和建议，检查三次回放的独立编号与零运动授权。三组历史终态均为 FAILED / simulation_frame_budget，正确复现该结果即通过回放测试。额外两个反例在临时目录截断日志、改写最后一个事件，均应以非零状态退出且不发布任何搜索状态。

## 手动回放

首次运行上面的验收命令后，在项目根目录打开终端。以下示例在系统 Python 环境中运行。需要订阅时，在其他终端也执行前两行，提前启动 `ros2 topic echo /roomnav/status` 或 `ros2 topic echo /roomnav/diagnostics`。

```bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=85
source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 run roomnav_bridge replay_m4 \
  ~/projects/room-sign-guided-navigation/outputs/m4-engineering/isaac-reviewed/episode.jsonl \
  --interval 0.1
```

默认不等待读者，命令行最终打印摘要。传 `--wait 15` 会等待两个话题各有订阅者，最长 15 秒。`--interval` 指事件间隔秒数，0 表示尽快发布。回放保留原始事件时间，不模拟真实相机帧率。

## 实现与边界

- `worker.py` 由核心仓库的 `.venv/bin/python -I -B` 运行，使用其 `src/roomnav/multidoor.py` 中的 replay。已验证 Python 3.13 的核心进程与 Python 3.10 的 ROS 进程隔离运行。仅回放已保存的模型响应。
- 两个进程使用私有 Unix socketpair 传输逐行 JSON。完整预检和缓冲适用于短离线 episode。跳过纯 telemetry 行，序号从 1 开始。未到终态、严格比对失败、授权异常或传输不完整时不发状态。回放校验验证决策一致性，不验证文件来源或数字签名。
- 两个话题均使用可靠、非持久的 std_msgs/msg/String，内容为 JSON。公共字段含 schema=roomnav.replay.v1、mode=replay、run_id、session_id、origin、target、policy 和 motion_authorized=false。同一历史 session_id 可重放多次，使用 run_id 区分。
- /roomnav/status 发布 seq、event、event_s、frame_id、capture_clock、source_s、state、active_track、active_landmark、advice、failure_reason。建议文本仅供观察。received_monotonic_ns 和 published_monotonic_ns 属于本次回放的本机时钟，不能用作原始相机延迟。
- /roomnav/diagnostics 发布 verified、complete 或 error。complete 表示回放发送完毕，terminal 与 reason 描述原实验结局。实际订阅接收量以验收脚本为准。
- 与现有 Makefile 的 launch-*、scripts/launch_with_logs.sh、system_explore.launch.py 和 master_params.yaml 无耦合。后续接相机时再单独验证图像输入、断流与延迟。

<a id="video-m4"></a>

## M5.0B 真实录像推理

`video_m4` 使用核心仓库的 iter_video、rgb_command、MultiDoorSearchSession 和 EpisodeLog。工作进程在 RoomNav 虚拟环境内逐帧执行 YOLOE、RapidOCR 和 Rule，按原始 PTS 保存原生 M4 日志，用 Unix socketpair 将事件传给 Humble。上面的 M5.0A 验收命令会一并构建此入口。

### 运行

准备可信的本地 RoomNav 仓库、可导入 roomnav 的 .venv、FFmpeg/ffprobe、YOLOE 权重、mobileclip_blt.ts 和 RapidOCR 缓存。先设置 VIDEO 为本机视频绝对路径。以下示例使用 GPU 0，无 CUDA 时改用 cpu。输出文件必须是新路径。

```bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=85
export OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=2 MKL_NUM_THREADS=2
source /opt/ros/humble/setup.bash && source install/setup.bash
CORE="$HOME/projects/room-sign-guided-navigation"
RUN="$(mktemp -d)"
ros2 run roomnav_bridge video_m4 "${VIDEO:?set VIDEO first}" --root "$CORE" --session route01 --target LSS119 --device 0 --stride 15 --output "$RUN/episode.jsonl"
```

- 默认每 15 帧抽一帧。调整 stride 时使源帧间隔小于 1.5 秒。可用 `--frames 6` 限定测试帧数，`--wait 15` 等待两个话题各有订阅者。
- `/roomnav/status` 的 `roomnav.video.v1` 消息标记为 `mode=video`，包含决策、原始帧号、时间戳、尺寸、RGB 哈希、检测框、OCR 原文和耗时。请使用独立本机域，避免将含有现场文字的日志或话题发到公共环境。
- `/roomnav/diagnostics` 先发布 started。逐帧消息在推理时发出，最后核对整份日志，通过后才发布 complete 和 strict_replay=true。出现 error 或缺少 complete 时，前缀不能当作已验证的实验。日志只允许新建。
- 不生成操作者反馈或实体门绑定。需要手动重选时按原版结束，保留 missing_operator_reacquisition。complete 仅代表传输和回放校验完成。该入口不接相机，不发运动命令，不代表达成实时帧率。

### 独立比对

从 Frogbot 仓库根目录沿用上面的环境。独立基准与订阅端分别进行模型推理，不读取对方的预测作为输入。比较忽略两次推理的运行耗时差异，输入（含检测与 OCR）和决策要求完全相同。不同硬件或模型版本可能出现数值差异。

```bash
VIDEO="$(realpath "$VIDEO")"
(cd "$CORE" && YOLO_OFFLINE=true .venv/bin/python -I -B -m roomnav.search_cli video "$VIDEO" --target LSS119 --session route01 --weights yoloe-11s-seg.pt --stride 15 --device 0 --output "$RUN/reference.jsonl")
/usr/bin/python3 src/roomnav/roomnav_bridge/test/verify_video.py "$VIDEO" "$RUN/reference.jsonl" "$RUN/new.jsonl" --device 0
```

### 同帧感知对照

使用原始 1920×1080 录像，不经过寻房状态机。对每个抽样点同时检查原图、等比例 720p 和 640×360 上下各补 60 黑像素的版本。输入各自独立，不将标注作为 OCR 结果。后者是软件模拟，实际 D455f 视场、安装角度和压缩均未验证。

```bash
PAIR="$PWD/src/roomnav/roomnav_bridge/test/compare_sizes.py"
(cd "$CORE" && YOLO_OFFLINE=true .venv/bin/python -I -B "$PAIR" "$VIDEO" "$RUN/paired.jsonl" --device 0)
```

### 重复画面回归

从仓库根目录运行 `bash src/roomnav/roomnav_bridge/test/verify_duplicate.sh "$CORE" 0`（最后一项为 GPU 编号，也支持 cpu）。在本地临时目录创建无损双帧样例和两份日志。检查第二条状态携带帧号 1、源时间 0.5 秒及 STOPPED / stale_duplicate_or_pre_feedback_frame，最终通过严格回放并发布 complete。相同图像可以具有不同 PTS，重复时间戳仍由接收端拒绝。

订阅验收逐条对照独立基准的目标、源时间和时钟类型，并以末条决策核验诊断终态和终止原因。单字段反例随 `test/verify.sh` 运行。
