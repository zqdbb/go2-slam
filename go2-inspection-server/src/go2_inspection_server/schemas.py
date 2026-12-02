from __future__ import annotations

from typing import Literal

from pydantic import BaseModel, Field, field_validator


TaskStatus = Literal["pending", "running", "paused", "completed", "cancelled"]
PointStatus = Literal[
    "pending",
    "navigating",
    "arrived",
    "capturing",
    "uploaded",
    "recorded",
    "nav_failed",
    "upload_failed",
    "skipped",
]


class PointCreate(BaseModel):
    name: str = Field(min_length=1, max_length=120)
    x: float
    y: float
    yaw: float = 0.0
    priority: int = Field(default=0, ge=-1000, le=1000)

    @field_validator("x", "y", "yaw")
    @classmethod
    def finite_coordinates(cls, value: float) -> float:
        if value != value or value in (float("inf"), float("-inf")):
            raise ValueError("coordinate must be finite")
        return value


class TaskCreate(BaseModel):
    name: str = Field(min_length=1, max_length=120)
    points: list[PointCreate] = Field(min_length=1, max_length=200)


class PointStatusUpdate(BaseModel):
    status: PointStatus
    message: str | None = Field(default=None, max_length=500)
    error: str | None = Field(default=None, max_length=2000)


class RobotStatusUpdate(BaseModel):
    state: str = Field(min_length=1, max_length=80)
    message: str | None = Field(default=None, max_length=500)
    robot_id: str = Field(default="go2-edu", min_length=1, max_length=120)
