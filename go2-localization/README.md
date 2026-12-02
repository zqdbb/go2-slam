# 离线定位和诊断工具

在仓库根目录执行 `python scripts/bootstrap.py` 安装依赖，包括模型分析需要的 pycollada。
Windows 使用 `.venv\Scripts\python.exe`，Linux/macOS 使用 `.venv/bin/python`。
以下用 `PYTHON` 表示该虚拟环境解释器。

## 不连接机器人验证

```text
PYTHON -m unittest discover -s go2-localization -p "test_*.py"
```

测试自行生成合成地图和扫描，不依赖旧采集目录。它验证算法行为，不代表实机定位精度。

## 使用已有扫描

```text
PYTHON go2-localization/match_scan.py PATH_TO_CAPTURE --aggregate --map map_clean_metric --map-yaml maps/inspection/map_clean_metric.yaml --map-image maps/inspection/map_clean.pgm
```

采集目录中需要 `snapshot.json`，包含 scans（激光、时间戳、base_from_scan）及 odom。
输出候选 JSON/PNG 写入该目录。历史扫描不是程序安装必需资源，未批量上传点云、照片或数据库。

## 只读采集新扫描

先 `ssh unitree@YOUR_GO2_IP` 核对主机密钥；采集器不会自动信任未知主机。
机器人必须已经运行感知容器，采集器不会自动启动 ROS 或运动程序。

```text
PYTHON go2-localization/capture_remote.py --host YOUR_GO2_IP --out go2-localization/captures/new-session --no-clouds
```

可指定 `--user`、`--container`、`--remote-maps`、`--remote-project`。密码交互输入，不保存；
当前远端 sudo 步骤使用同一登录密码。`--snapshot-only` 只抓扫描，匹配时显式指定仓库地图。
旧的 `run_candidate5_trial.py` 等含历史初始位姿的部署脚本未作为新电脑入口迁入。

## 可选：官方模型分析

先下载固定版本的官方模型（需要 Git 和网络，保留上游许可）：

```text
python scripts/fetch_go2_model.py
PYTHON go2-localization/analyze_official_go2.py
```

模型放在仓库 `third-party/unitree_ros/`，不依赖 `D:/codex/third-party`。
也可传 `--model-repo`、`--project-urdf`、`--feedback`、`--out`。
输出默认在 `go2-localization/output/model-audit/`，不会修改机器人配置。
模型外廓不代替负载、摆腿和实际停车距离测量。
