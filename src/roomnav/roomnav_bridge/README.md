# RoomNav Bridge (M5.0A)

本包只做离线回放。RoomNav 复算并校验完整 M4 决策，ROS 2 发布状态和诊断。它不打开相机、不加载检测模型、不调用在线规划器，也不连接 Nav2 或发布底盘指令。M5.0A 是本仓库的迁移阶段，独立于算法仓库的 M5 跨场景研究。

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
