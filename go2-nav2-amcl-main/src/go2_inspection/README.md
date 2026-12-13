# Go2 端巡检执行器

这个 ROS 2 包运行在 Go2 的 ROS 2 Humble 容器中，负责执行笔记本 API 中状态为 `running` 的任务：

`获取任务 -> NavigateToPose -> 到点拍照 -> 上传图片 -> 记录点位 -> 下一个点`

机器人不会等待云端视觉模型返回结果。导航失败默认重试一次，仍失败则记录并跳过该点，继续后续点位。

## 编译

```bash
cd /opt/go2_ws
colcon build --packages-select go2_inspection
source install/setup.bash
```

上面只适用于干净的工作空间。容器仅持久化 install，禁止在此卷中使用
`--symlink-install`。如果之前的卷已含失效链接，在宿主机工程目录运行
`bash docker/rebuild_nav_install.sh`，见[恢复步骤](../../../docs/PORTABLE_SETUP.md#恢复容器安装卷)。

## 启动

笔记本的 Tailscale 地址假设为 `100.x.y.z`：

```bash
ros2 launch go2_inspection inspection_executor.launch.py \
  api_url:=http://100.x.y.z:8000 \
  camera_mode:=sdk \
  sdk_interface:=enp2s0 \
  execution_enabled:=false
```

`execution_enabled` 默认为 `false`。默认模式只轮询 API、上报机器人就绪状态，
即使存在 `running` 任务也不会发送导航目标。只有完成地图定位、TF、Nav2 生命周期
和安全检查后，才应显式设置为 `true`。

默认 `camera_mode=sdk`，通过 Unitree SDK 的 `VideoClient.GetImageSample()` 获取前置相机图片。也支持订阅真机已有的 `/frontvideostream`（`unitree_go/msg/Go2FrontVideoData`）并解码 `video720p`：

```bash
camera_mode:=topic camera_topic:=/frontvideostream
```

也可以使用外部拍照命令（命令中用 `{output}` 表示输出 JPEG 路径）：

```bash
camera_mode:=command \
capture_command:='python3 /opt/tools/capture_go2_image.py --output {output}'
```

首次真机联调必须先启动 Nav2 并确认 `navigate_to_pose` action server、TF 和地图定位正常；执行器本身不会自动启动或驾驶机器人。

Go2 机载 Ubuntu 20.04/Foxy 可使用 `scripts/start_inspection_host.sh` 启动宿主机版
执行器。它固定使用系统 Python 3.8 和官方 SDK，默认仍为无运动监控模式。
