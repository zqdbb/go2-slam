# Go2 静态就绪联调记录（2026-10-13）

本轮约束：允许配置、构建、启动和静态验证，但不发送运动指令。

## 最终运行状态

- Go2 电量：96%。
- `go2-sensing-real` 正常运行，`/scan` 约 15.4 Hz。
- `odom -> base_link` 正常。
- 本机任务 API 已恢复，并通过 Tailscale 提供在 `100.125.19.17:8000`。
- `go2-nav-safe` 正常运行；未加载 `twist_bridge`，未启动巡检执行任务。
- API 机器人状态为 `ready_no_motion`，没有 `running` 任务。
- 连续 5 秒未观察到 `/cmd_vel` 消息。

## Nav2 静态验收

以下生命周期节点均为 `active [3]`：

- `map_server`
- `amcl`
- `controller_server`
- `smoother_server`
- `planner_server`
- `behavior_server`
- `bt_navigator`
- `waypoint_follower`
- `velocity_smoother`

`/navigate_to_pose` action server 已存在，`map -> base_link` TF 已建立。

AMCL 使用 `/reinitialize_global_localization` 建立了全局粒子分布，但静止状态下协方差
仍很大，因此当前 TF 仅证明链路可用，不能视为可靠定位结果，也不能用于运动。

## 本轮机器人端提交

- `f04f98b Fix Nav2 voxel layer height for Go2 lidar`
- `dc7ccb6 Harden inspection executor for safe host operation`
- `4799dd2 Add reproducible no-motion Nav2 workflow`

分支 `real` 当前相对 `origin/real` ahead 4，未推送。

## 关键修复

1. 将 `local_costmap.voxel_layer.origin_z` 从 `0.2` 固化为 `0.0`，修复雷达原点
   `z≈0.13` 被判定越界的问题。
2. 巡检执行器新增 `execution_enabled` 安全门，默认 `false`。即使 API 出现
   `running` 任务，也不会发送导航目标。
3. 导航超时时先取消旧 Nav2 目标，再进入重试，避免旧目标继续运行。
4. 退出时显式清理 ActionClient，并兼容重复 SIGINT。
5. 新增宿主机 Foxy + Unitree SDK 启动脚本，默认只读监控模式。
6. 新增可重复执行的无运动 Nav2 启停和验收脚本。

## D 盘备份

- 工作副本：`D:\codex\go2-robot-worktree`
- 部署归档：`D:\codex\go2-robot-patches\inspection-host-update.tar.gz`
- 三个 Git 补丁归档：`D:\codex\go2-robot-patches\go2-static-ready-patches.tar.gz`
- 补丁归档 SHA-256：
  `dee5ee80603137262804cc4b96ce90737ae919e9f3c446b945075f806d90636d`

## 下一步（仍不运动）

1. 由操作者在已知地图位置提供准确初始位姿，或在 RViz 使用 2D Pose Estimate。
2. 检查 AMCL 协方差显著下降且激光与静态地图正确重合。
3. 使用显式起终点调用纯规划 action，验证路径规划，不连接运动桥。
4. 增加 Web 管理界面和任务编辑能力。
