# 在另一台电脑运行巡检项目

## 获取 real 分支

```bash
git clone --branch real --single-branch https://github.com/zqdbb/go2-slam.git
cd go2-slam
```

已有副本先保存自己的修改，再 `git fetch origin`、`git switch real`、
`git pull --ff-only origin real`。不要强制覆盖。可迁移入口在 `real`，默认 `main` 不包含这些更新。
仓库可放在任意可写目录。不要复制旧电脑的 `.venv`。先安装 Git 和 Python 3.11/3.12，
用 `python --version` 确认；Windows 也可用 `py -3.12`。

## Windows 安装、检查和启动

在仓库根目录 PowerShell 执行：

```powershell
python scripts/bootstrap.py
.\.venv\Scripts\python.exe scripts/check_checkout.py
.\.venv\Scripts\python.exe scripts/smoke_test.py
python scripts/run_api.py
```

首次安装需要访问 Python 包源。只用任务服务时可加 `--api-only`。
打开 <http://127.0.0.1:8000/docs>，Ctrl+C 停止前台服务。无需激活虚拟环境或安装 ROS。

## Linux/macOS 电脑端

```bash
python3 scripts/bootstrap.py
.venv/bin/python scripts/check_checkout.py
.venv/bin/python scripts/smoke_test.py
python3 scripts/run_api.py
```

部分 Linux 发行版需先安装对应版本的 `python3-venv`。电脑端工具可运行于 x86-64/ARM64；
狗端 Dockerfile 是 ARM64 镜像，不代表 x86 电脑能原生运行该镜像。

## 数据和网络

- API 默认绑定 `127.0.0.1:8000`；`/docs` 是调试页面，完整 Web 地图编辑界面尚未完成。
- 数据在 `go2-inspection-server/data/`，首次启动自动创建数据库、图片目录。
  历史数据库、照片不在 Git 中，迁移历史记录时先停止旧服务，再单独备份复制。
- `scripts/smoke_test.py` 使用临时数据库和随机本机端口，不接触已有任务、不连接机器狗。
- 新电脑的 Tailscale IP 会变化。API 启动后可显式运行
  `tailscale serve --bg --tcp 8000 tcp://127.0.0.1:8000`，机器人端
  `GO2_INSPECTION_API_URL` 必须改成这台电脑的地址。
- API 当前没有鉴权，不要转发到公网；Tailscale 共享前确认 tailnet 访问范围。

## 目录对应关系

| 旧目录 | 本仓库位置 |
| --- | --- |
| `D:/codex/go2-inspection-server` | `go2-inspection-server/` |
| `D:/codex/go2-robot-worktree` 部分源码 | 整合进完整 `go2-nav2-amcl-main/`；巡检包在 `src/go2_inspection/` |
| `D:/codex/go2-localization` 可复用工具 | `go2-localization/`；历史数据自行指定路径 |
| `D:/codex/go2-robot-patches` | `go2-robot-patches/`，仅历史归档 |
| 狗端 `/home/unitree/go2_maps` 清理地图 | `maps/inspection/` |

## 狗端构建与启动

下面仅用于装有 Docker 的 ARM64 Linux/Go2 主机。电脑端 API 测试不需要这些步骤。
准备官方 `unitree_ros2` 源码，将 `GO2_UNITREE_SOURCE` 指向其 `cyclonedds_ws/src`。
来源：<https://github.com/unitreerobotics/unitree_ros2>。

```bash
cd go2-nav2-amcl-main
export GO2_UNITREE_SOURCE=/absolute/path/to/unitree_ros2/cyclonedds_ws/src
export GO2_MAP_DIR="$(cd ../maps/inspection && pwd)"
sudo --preserve-env=GO2_UNITREE_SOURCE,GO2_MAP_DIR docker compose -p go2-nav2-amcl-main -f docker-compose.real.yml build
sudo --preserve-env=GO2_UNITREE_SOURCE,GO2_MAP_DIR docker compose -p go2-nav2-amcl-main -f docker-compose.real.yml run --rm go2-humble true
```

第二条 Docker 命令只构建消息包和项目安装产物，不启动机器人 ROS 节点。
镜像和编译卷不由 Git 复制，这是生成 `/opt/go2_ws/install/setup.bash` 的步骤。
首次构建需要网络、ROS 依赖和磁盘空间；本次未在离线机器狗上验证全新构建。
原有编译卷不会被自动删除或重编译；机器人升级源码需审查并重编译相关包，
不能把 `git pull` 当成部署完成。

已有感知容器 `go2-sensing-real` 要先核对配置；新感知部署参考工程
`docs/真机部署.md`。静态导航入口：

```bash
bash docker/start_nav_safe.sh
bash tools/check_nav_safe.sh
```

默认地图在仓库 `maps/inspection`；使用狗端原地图需显式设置
`GO2_MAP_DIR=/home/unitree/go2_maps`。旧容器保留创建时的命令和挂载，脚本拒绝复用
地图不一致的容器，不会删除它。

宿主机巡检监控入口（默认 Foxy；可用 `GO2_ROS_SETUP` 指定已安装的 ROS setup）：

```bash
export GO2_INSPECTION_API_URL=http://YOUR_PC_TAILSCALE_IP:8000
export UNITREE_SDK_PYTHON=/absolute/path/to/unitree_sdk2_python
GO2_INSPECTION_EXECUTION_ENABLED=false bash src/go2_inspection/scripts/start_inspection_host.sh
```

相机 SDK 来源：<https://github.com/unitreerobotics/unitree_sdk2_python>。
巡检执行器、速度桥默认不启用运动，扫描监控默认不输出速度，安全外廓仍未实测验收。
PC 测试通过不代表实机导航可安全运行。

## 常见缺文件

| 报错 | 处理 |
| --- | --- |
| `.venv/.../python` 不存在 | 在新电脑运行 `scripts/bootstrap.py` |
| `No module named go2_inspection_server` | 用仓库虚拟环境，重新运行安装入口 |
| `collada` / `numpy` 缺失 | 安装完整依赖，不使用 `--api-only` |
| `map_clean.pgm` 不存在 | 核对 `maps/inspection` 和 `check_checkout.py` |
| 官方模型不存在 | 运行 `scripts/fetch_go2_model.py` 或指定 `--model-repo` |
| `/opt/ros/...` 不存在 | 使用了狗端脚本；电脑端用 `scripts/run_api.py` |
| `/opt/go2_ws/install/setup.bash` 不存在 | ROS 项目尚未在 Docker 编译卷中成功构建 |

GitHub Actions 的 `portable-pc.yml` 检查 Windows/Linux、Python 3.11/3.12。
请以该次提交的运行日志为准；该检查不执行机器人动作。
