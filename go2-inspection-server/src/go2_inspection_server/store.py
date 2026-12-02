from __future__ import annotations

import sqlite3
import uuid
from datetime import UTC, datetime
from pathlib import Path
from typing import Any

from .schemas import PointCreate


TERMINAL_POINT_STATES = {"recorded", "skipped"}


def utc_now() -> str:
    return datetime.now(UTC).isoformat()


class Store:
    def __init__(self, database_path: Path):
        self.database_path = database_path

    def connect(self) -> sqlite3.Connection:
        connection = sqlite3.connect(self.database_path, timeout=10)
        connection.row_factory = sqlite3.Row
        connection.execute("PRAGMA foreign_keys = ON")
        return connection

    def initialize(self) -> None:
        self.database_path.parent.mkdir(parents=True, exist_ok=True)
        with self.connect() as db:
            db.executescript(
                """
                CREATE TABLE IF NOT EXISTS tasks (
                    id TEXT PRIMARY KEY,
                    name TEXT NOT NULL,
                    status TEXT NOT NULL,
                    created_at TEXT NOT NULL,
                    updated_at TEXT NOT NULL
                );

                CREATE TABLE IF NOT EXISTS points (
                    id TEXT PRIMARY KEY,
                    task_id TEXT NOT NULL REFERENCES tasks(id) ON DELETE CASCADE,
                    sequence INTEGER NOT NULL,
                    name TEXT NOT NULL,
                    x REAL NOT NULL,
                    y REAL NOT NULL,
                    yaw REAL NOT NULL,
                    priority INTEGER NOT NULL DEFAULT 0,
                    status TEXT NOT NULL,
                    message TEXT,
                    error TEXT,
                    image_url TEXT,
                    updated_at TEXT NOT NULL,
                    UNIQUE(task_id, sequence)
                );

                CREATE TABLE IF NOT EXISTS robot_status (
                    robot_id TEXT PRIMARY KEY,
                    state TEXT NOT NULL,
                    message TEXT,
                    updated_at TEXT NOT NULL
                );

                CREATE TABLE IF NOT EXISTS events (
                    id INTEGER PRIMARY KEY AUTOINCREMENT,
                    task_id TEXT,
                    point_id TEXT,
                    event_type TEXT NOT NULL,
                    status TEXT,
                    message TEXT,
                    error TEXT,
                    created_at TEXT NOT NULL
                );
                """
            )

    def create_task(self, name: str, points: list[PointCreate]) -> dict[str, Any]:
        task_id = uuid.uuid4().hex
        now = utc_now()
        with self.connect() as db:
            db.execute(
                "INSERT INTO tasks(id, name, status, created_at, updated_at) VALUES (?, ?, 'pending', ?, ?)",
                (task_id, name, now, now),
            )
            for sequence, point in enumerate(points):
                db.execute(
                    """
                    INSERT INTO points(
                        id, task_id, sequence, name, x, y, yaw, priority,
                        status, updated_at
                    ) VALUES (?, ?, ?, ?, ?, ?, ?, ?, 'pending', ?)
                    """,
                    (
                        uuid.uuid4().hex,
                        task_id,
                        sequence,
                        point.name,
                        point.x,
                        point.y,
                        point.yaw,
                        point.priority,
                        now,
                    ),
                )
            self._event(db, task_id, None, "task_created", "pending", "任务已创建", None)
        return self.get_task(task_id)

    def list_tasks(self) -> list[dict[str, Any]]:
        with self.connect() as db:
            rows = db.execute(
                "SELECT * FROM tasks ORDER BY created_at DESC"
            ).fetchall()
            return [self._task_from_row(db, row) for row in rows]

    def get_task(self, task_id: str) -> dict[str, Any]:
        with self.connect() as db:
            row = db.execute("SELECT * FROM tasks WHERE id = ?", (task_id,)).fetchone()
            if row is None:
                raise KeyError(task_id)
            return self._task_from_row(db, row)

    def set_task_status(self, task_id: str, status: str) -> dict[str, Any]:
        now = utc_now()
        with self.connect() as db:
            result = db.execute(
                "UPDATE tasks SET status = ?, updated_at = ? WHERE id = ?",
                (status, now, task_id),
            )
            if result.rowcount == 0:
                raise KeyError(task_id)
            self._event(db, task_id, None, "task_status", status, None, None)
        return self.get_task(task_id)

    def update_point(
        self,
        task_id: str,
        point_id: str,
        status: str,
        message: str | None,
        error: str | None,
    ) -> dict[str, Any]:
        now = utc_now()
        with self.connect() as db:
            result = db.execute(
                """
                UPDATE points
                SET status = ?, message = ?, error = ?, updated_at = ?
                WHERE id = ? AND task_id = ?
                """,
                (status, message, error, now, point_id, task_id),
            )
            if result.rowcount == 0:
                raise KeyError(point_id)
            self._event(db, task_id, point_id, "point_status", status, message, error)
            self._recalculate_task_status(db, task_id, now)
            row = db.execute(
                "SELECT * FROM points WHERE id = ? AND task_id = ?",
                (point_id, task_id),
            ).fetchone()
            return dict(row)

    def set_point_image(self, task_id: str, point_id: str, image_url: str) -> dict[str, Any]:
        now = utc_now()
        with self.connect() as db:
            result = db.execute(
                "UPDATE points SET image_url = ?, updated_at = ? WHERE id = ? AND task_id = ?",
                (image_url, now, point_id, task_id),
            )
            if result.rowcount == 0:
                raise KeyError(point_id)
            self._event(db, task_id, point_id, "image_uploaded", "uploaded", image_url, None)
            row = db.execute(
                "SELECT * FROM points WHERE id = ? AND task_id = ?",
                (point_id, task_id),
            ).fetchone()
            return dict(row)

    def update_robot(self, robot_id: str, state: str, message: str | None) -> dict[str, Any]:
        now = utc_now()
        with self.connect() as db:
            db.execute(
                """
                INSERT INTO robot_status(robot_id, state, message, updated_at)
                VALUES (?, ?, ?, ?)
                ON CONFLICT(robot_id) DO UPDATE SET
                    state = excluded.state,
                    message = excluded.message,
                    updated_at = excluded.updated_at
                """,
                (robot_id, state, message, now),
            )
            row = db.execute(
                "SELECT * FROM robot_status WHERE robot_id = ?", (robot_id,)
            ).fetchone()
            return dict(row)

    def get_robot(self, robot_id: str) -> dict[str, Any] | None:
        with self.connect() as db:
            row = db.execute(
                "SELECT * FROM robot_status WHERE robot_id = ?", (robot_id,)
            ).fetchone()
            return dict(row) if row else None

    @staticmethod
    def _task_from_row(db: sqlite3.Connection, row: sqlite3.Row) -> dict[str, Any]:
        task = dict(row)
        task["points"] = [
            dict(point)
            for point in db.execute(
                """
                SELECT * FROM points
                WHERE task_id = ?
                ORDER BY priority DESC, sequence ASC
                """,
                (row["id"],),
            ).fetchall()
        ]
        return task

    @staticmethod
    def _event(
        db: sqlite3.Connection,
        task_id: str | None,
        point_id: str | None,
        event_type: str,
        status: str | None,
        message: str | None,
        error: str | None,
    ) -> None:
        db.execute(
            """
            INSERT INTO events(task_id, point_id, event_type, status, message, error, created_at)
            VALUES (?, ?, ?, ?, ?, ?, ?)
            """,
            (task_id, point_id, event_type, status, message, error, utc_now()),
        )

    @staticmethod
    def _recalculate_task_status(db: sqlite3.Connection, task_id: str, now: str) -> None:
        statuses = {
            row["status"]
            for row in db.execute(
                "SELECT status FROM points WHERE task_id = ?", (task_id,)
            ).fetchall()
        }
        if statuses and statuses <= TERMINAL_POINT_STATES:
            db.execute(
                "UPDATE tasks SET status = 'completed', updated_at = ? WHERE id = ?",
                (now, task_id),
            )
