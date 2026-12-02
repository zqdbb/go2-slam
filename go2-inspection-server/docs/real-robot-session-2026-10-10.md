# Go2 实机联调记录（2026-10-10）

## 已验证

- Go2 Tailscale 地址：`100.107.65.42`
- 笔记本 Tailscale 地址：`100.125.19.17`
- Go2 可访问 `http://100.125.19.17:8000/health` 和任务 API。
- 机器人端 `go2_inspection.LaptopApi` 已完成任务读取和状态上报。
- 官方 `VideoClient.GetImageSample()` 通过宿主机 `/usr/bin/python3` 与 `eth0`
  成功获取 JPEG（测试帧约 98 KiB），并成功上传到任务 API。
- `/scan` 约 15 Hz；`/frontvideostream` 约 28.6 Hz。
- `/frontvideostream` 存在 ROS 反序列化异常，不应作为当前拍照主路径。
- Nav2 安全容器成功加载 `site_map.yaml`，地图尺寸 1220 x 1112，分辨率
  0.05 m/像素；`/navigate_to_pose` 等 action 已出现。
- 启动期间 `/cmd_vel` 连续 5 秒没有消息，没有发送任何运动目标。

## 当前停止状态

- `go2-nav-safe` 已停止但保留，便于查看配置和日志。
- 未启动巡检执行器。
- API 中没有 running 任务。
- 机器人状态已记录为 `stopped_low_battery`。
- 机器人仓库仍为 `real` 分支，相对 `origin/real` ahead 1；未推送。

## 已发现问题

1. AMCL 没有初始位姿，因此没有 `map -> odom`，导航生命周期无法全部激活。
2. `local_costmap` 的 `voxel_layer.origin_z` 默认是 `0.2`，雷达原点约为
   `z=0.13`，会被判定为越界。本次仅在运行时改为 `0.0`，尚未固化到配置。
3. 机器人宿主机的系统 Python 3.8 已安装 CycloneDDS，可使用官方 SDK；默认
   Conda Python 3.13 缺少 `cyclonedds`。
4. Humble 容器没有挂载 `unitree_sdk2_python`，所以执行器的 SDK 相机模式暂时应
   运行在宿主机 ROS Foxy 环境，或后续为容器补齐 SDK 环境。
5. 直接结束 Foxy 测试执行器时出现 `ActionClient` 析构顺序警告，需要显式销毁
   action client。

## 下次继续顺序

1. 充电并重新连接 Go2，确认 Tailscale 和 `/scan`。
2. 将 `voxel_layer.origin_z: 0.0` 固化并测试。
3. 在已知地图位置下设置 AMCL 初始位姿，只验证 TF 与生命周期。
4. 完成宿主机版执行器启动脚本，使用官方 SDK 相机。
5. 最后才在空旷环境发送一个短距离导航目标。
