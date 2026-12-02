# Go2 Inspection Server

新电脑优先从仓库根目录运行 `python scripts/bootstrap.py` 和 `python scripts/run_api.py`。
详见 [跨电脑安装](../docs/PORTABLE_SETUP.md)。下面的独立安装仍有效，但需新建虚拟环境。

Unitree Go2 EDU 自主巡检系统的任务与证据 API。当前版本优先兼容机器人端
`go2_inspection` 执行器使用的接口：

- `GET /api/tasks`
- `POST /api/tasks/{task_id}/points/{point_id}/status`
- `POST /api/tasks/{task_id}/points/{point_id}/image`
- `POST /api/robot/status`

同时提供任务创建、启动、暂停、取消和查询接口。数据默认保存在
`data/inspection.db`，图片保存在 `data/images/`。

## 本地启动

```powershell
python -m venv .venv
.\.venv\Scripts\python -m pip install -e ".[dev]"
.\.venv\Scripts\python -m uvicorn go2_inspection_server.app:app --host 0.0.0.0 --port 8000
```

打开 `http://127.0.0.1:8000/docs` 查看和调用 API。

也可以使用项目脚本启动。它会让服务只监听本机，并通过 Tailscale Serve
安全地转发到当前电脑的 Tailscale 地址：

```powershell
powershell -ExecutionPolicy Bypass -File .\scripts\start-server.ps1
```

停止服务及 Tailscale 转发：

```powershell
powershell -ExecutionPolicy Bypass -File .\scripts\stop-server.ps1
```

## 测试

```powershell
.\.venv\Scripts\python -m pytest
```

服务启动后，可运行不含任何导航命令的全链路模拟联调：

```powershell
.\.venv\Scripts\python .\scripts\simulate_robot.py
```

## 当前边界

这是第一阶段的最小闭环服务。任务租约、鉴权、多机器人并发、Web 管理界面、
异常识别与报告生成将在后续阶段加入。

实机联调记录见 [`docs/real-robot-session-2026-10-10.md`](docs/real-robot-session-2026-10-10.md)。

最新静态就绪记录见 [`docs/real-robot-session-2026-10-13.md`](docs/real-robot-session-2026-10-13.md)。
