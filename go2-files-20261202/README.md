# Go2 相关文件打包（2026-12-02）

本包由本机（Windows，计算机名见下）全盘扫描 `*go2*` 后整理，包含本机全部与 Go2（宇树 Go2 四足机器人）项目直接相关的文件。

- 打包时间：2026-12-02 10:20（Asia/Shanghai）
- 来源计算机：`DESKTOP`（Windows 10 专业版 19045，x64）
- 原始总大小：324.9 MB（6,449 个文件，共 7,638 个条目含目录）
- 包内文件数为打包时快照；清单见 `MANIFEST.csv`

## 包内结构

| 包内目录 | 内容 | 原始位置 | 文件数 | 大小 |
|---|---|---|---|---|
| `go2-localization/` | Go2 定位项目：AMCL 静态/候选试验、地图切换、碰撞审计、多组采集数据、脚本（含 `.venv`） | `D:\codex\go2-localization` | 4,415 | 227.0 MB |
| `go2-inspection-server/` | Go2 巡检服务：源码、测试、脚本、文档、配置（含 `.git` 与 `.venv`） | `D:\codex\go2-inspection-server` | 1,863 | 29.0 MB |
| `go2-robot-worktree/` | Go2 机器人工作树：源码、配置、docker、工具 | `D:\codex\go2-robot-worktree` | 25 | 0.1 MB |
| `go2-robot-patches/` | Go2 机器人补丁与同步包（tar.gz、patch） | `D:\codex\go2-robot-patches` | 4 | 0.0 MB |
| `go2-api-check-1c29c9327ae0418b8f568ac18bf1d1da/` | 巡检服务 API 兼容性核查用例 | `D:\codex\go2-api-check-1c29c9327ae0418b8f568ac18bf1d1da` | 4 | 0.1 MB |
| `go2-opening-report-20261103/` | 开题报告：正文 docx、模板、构建脚本、排版 QA 与 PDF | `D:\codex\go2-opening-report-20261103` | 48 | 10.6 MB |
| `unitree_ros_go2/` | 宇树官方 Go2 ROS 描述包（URDF/DAE 网格），定位与碰撞审计的模型依据 | `D:\codex\third-party\unitree_ros_go2` | 76 | 56.8 MB |
| `notes/` | 与 Go2 相关的历史规划笔记、Canvas 方案稿 | `C:\Users\Administrator\.codex\...`、`.cursor\...` | 3 | < 0.1 MB |
| `records/` | 2026-12-02 清理/去重台账中与 Go2 相关的 CSV（记录压缩前后大小与校验值） | `D:\文件整理_20261121\整理记录\清理与去重` | 10 | 1.1 MB |
| `extra/` | 开题报告所使用的学院通用模板（原件） | `D:\working\go\...` | 1 | < 0.1 MB |

## 清单文件 `MANIFEST.csv`

UTF-8（含 BOM，可直接用 Excel 打开）字段：

- `No`：序号
- `Group`：分组标识（与上表目录对应）
- `Type`：`file` / `dir`
- `ZipPath`：包内相对路径
- `SourcePath`：本机原始绝对路径
- `Bytes`：文件字节数（目录为空）
- `Modified`：最后修改时间

## 还原方法

1. 解压到任意目录（含中文路径，建议用 Bandizip / 7-Zip 解压；Windows 资源管理器亦可，最长路径 197 字符）。
2. 若要还原到原位，按 `MANIFEST.csv` 的 `SourcePath` 逐项拷回；`ZipPath` 去掉第一级目录名后即对应 `SourcePath` 的末段路径。

## 注意事项

- `go2-localization` 与 `go2-inspection-server` 的 `.venv` 一并打包（合计约 209 MB）。虚拟环境内的 `pyvenv.cfg`、`Scripts\*.exe` 记录的是绝对路径，换目录后不能直接使用，请按各自 `requirements.txt` / `pyproject.toml` 重建。
- `go2-inspection-server\.git` 一并打包，保留了版本历史。
- 2026-12-02 的清理台账显示，部分大文件（`unitree_ros_go2` 的 `.dae` 网格、部分采集日志）此前已被“原位压缩”，**包内是压缩后的当前状态**，不是压缩前的原始体积。
- `D:\文件整理_20261121\其他项目及参考\Go2` 目录下只有指向上述目录的快捷方式（`.lnk`），不含实际文件，故未单独打包；其指向的内容已全部包含在本包中。
- 全盘扫描中另有若干同名误匹配（如 Tk 自带的 `pwrdLogo200.gif`、VS Code 图标 `go2.svg`、terminfo `go225` 等），与 Go2 项目无关，未纳入。

## 校验

同目录下的 `go2-all-files-20261202.zip.sha256` 记录本压缩包的 SHA-256，可用 `certutil -hashfile <zip> SHA256` 复核。
