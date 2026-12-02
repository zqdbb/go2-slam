from __future__ import annotations

import os
import uuid
from contextlib import asynccontextmanager
from pathlib import Path

from fastapi import FastAPI, File, HTTPException, UploadFile
from fastapi.staticfiles import StaticFiles

from .schemas import PointStatusUpdate, RobotStatusUpdate, TaskCreate
from .store import Store


MAX_IMAGE_BYTES = 10 * 1024 * 1024
ALLOWED_IMAGE_TYPES = {"image/jpeg": ".jpg", "image/png": ".png"}


def create_app(
    database_path: str | Path | None = None,
    upload_directory: str | Path | None = None,
) -> FastAPI:
    data_directory = Path(os.getenv("GO2_INSPECTION_DATA", "data")).resolve()
    db_path = Path(database_path or data_directory / "inspection.db").resolve()
    uploads = Path(upload_directory or data_directory / "images").resolve()
    store = Store(db_path)

    @asynccontextmanager
    async def lifespan(_: FastAPI):
        uploads.mkdir(parents=True, exist_ok=True)
        store.initialize()
        yield

    app = FastAPI(
        title="Go2 Inspection API",
        version="0.1.0",
        lifespan=lifespan,
    )
    app.state.store = store
    app.state.upload_directory = uploads
    app.mount("/uploads", StaticFiles(directory=uploads, check_dir=False), name="uploads")

    @app.get("/health")
    def health() -> dict[str, str]:
        return {"status": "ok"}

    @app.post("/api/tasks", status_code=201)
    def create_task(payload: TaskCreate):
        return store.create_task(payload.name, payload.points)

    @app.get("/api/tasks")
    def list_tasks():
        return store.list_tasks()

    @app.get("/api/tasks/{task_id}")
    def get_task(task_id: str):
        try:
            return store.get_task(task_id)
        except KeyError as exc:
            raise HTTPException(status_code=404, detail="task not found") from exc

    @app.post("/api/tasks/{task_id}/start")
    def start_task(task_id: str):
        return _set_task_status(store, task_id, "running")

    @app.post("/api/tasks/{task_id}/pause")
    def pause_task(task_id: str):
        return _set_task_status(store, task_id, "paused")

    @app.post("/api/tasks/{task_id}/cancel")
    def cancel_task(task_id: str):
        return _set_task_status(store, task_id, "cancelled")

    @app.post("/api/tasks/{task_id}/points/{point_id}/status")
    def update_point(task_id: str, point_id: str, payload: PointStatusUpdate):
        try:
            return store.update_point(
                task_id,
                point_id,
                payload.status,
                payload.message,
                payload.error,
            )
        except KeyError as exc:
            raise HTTPException(status_code=404, detail="point not found") from exc

    @app.post("/api/tasks/{task_id}/points/{point_id}/image")
    async def upload_image(task_id: str, point_id: str, image: UploadFile = File(...)):
        suffix = ALLOWED_IMAGE_TYPES.get(image.content_type or "")
        if suffix is None:
            raise HTTPException(status_code=415, detail="only JPEG and PNG images are accepted")
        contents = await image.read(MAX_IMAGE_BYTES + 1)
        if not contents:
            raise HTTPException(status_code=400, detail="empty image")
        if len(contents) > MAX_IMAGE_BYTES:
            raise HTTPException(status_code=413, detail="image exceeds 10 MiB")
        filename = f"{task_id}-{point_id}-{uuid.uuid4().hex}{suffix}"
        target = uploads / filename
        target.write_bytes(contents)
        try:
            return store.set_point_image(task_id, point_id, f"/uploads/{filename}")
        except KeyError as exc:
            target.unlink(missing_ok=True)
            raise HTTPException(status_code=404, detail="point not found") from exc

    @app.post("/api/robot/status")
    def update_robot(payload: RobotStatusUpdate):
        return store.update_robot(payload.robot_id, payload.state, payload.message)

    @app.get("/api/robot/status")
    def get_robot(robot_id: str = "go2-edu"):
        status = store.get_robot(robot_id)
        if status is None:
            raise HTTPException(status_code=404, detail="robot status not found")
        return status

    return app


def _set_task_status(store: Store, task_id: str, status: str):
    try:
        return store.set_task_status(task_id, status)
    except KeyError as exc:
        raise HTTPException(status_code=404, detail="task not found") from exc


app = create_app()
