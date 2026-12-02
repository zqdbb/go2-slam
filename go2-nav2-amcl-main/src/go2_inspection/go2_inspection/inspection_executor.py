from __future__ import annotations

import json
import math
import mimetypes
import os
import shlex
import subprocess
import sys
import tempfile
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
import uuid
from dataclasses import dataclass
from pathlib import Path

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


TERMINAL_POINT_STATES = {"recorded", "skipped"}


@dataclass
class RuntimePoint:
    task_id: str
    point: dict
    attempts: int = 0
    stage: str = "pending"
    goal_future: object | None = None
    goal_handle: object | None = None
    result_future: object | None = None
    cancel_future: object | None = None
    failure_message: str | None = None
    retry_after: float = 0.0
    started_at: float = 0.0


class LaptopApi:
    """Small stdlib-only HTTP client so the robot package needs no pip dependency."""

    def __init__(self, base_url: str, timeout: float = 5.0):
        self.base_url = base_url.rstrip("/")
        self.timeout = timeout

    def request(self, method: str, path: str, payload=None):
        body = None
        headers = {"Accept": "application/json"}
        if payload is not None:
            body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
            headers["Content-Type"] = "application/json"
        request = urllib.request.Request(self.base_url + path, data=body, headers=headers, method=method)
        with urllib.request.urlopen(request, timeout=self.timeout) as response:
            return json.loads(response.read().decode("utf-8"))

    def list_tasks(self):
        return self.request("GET", "/api/tasks")

    def update_point(self, task_id: str, point_id: str, status: str, message: str | None = None, error: str | None = None):
        payload = {"status": status}
        if message:
            payload["message"] = message
        if error:
            payload["error"] = error
        return self.request("POST", f"/api/tasks/{task_id}/points/{point_id}/status", payload)

    def update_robot(self, state: str, message: str | None = None):
        payload = {"state": state}
        if message:
            payload["message"] = message
        return self.request("POST", "/api/robot/status", payload)

    def upload_image(self, task_id: str, point_id: str, image_path: Path):
        boundary = f"----go2inspection{uuid.uuid4().hex}"
        data = image_path.read_bytes()
        filename = image_path.name
        content_type = mimetypes.guess_type(filename)[0] or "image/jpeg"
        body = (
            f"--{boundary}\r\n"
            f'Content-Disposition: form-data; name="image"; filename="{filename}"\r\n'
            f"Content-Type: {content_type}\r\n\r\n"
        ).encode("utf-8") + data + f"\r\n--{boundary}--\r\n".encode("ascii")
        request = urllib.request.Request(
            self.base_url + f"/api/tasks/{task_id}/points/{point_id}/image",
            data=body,
            headers={"Accept": "application/json", "Content-Type": f"multipart/form-data; boundary={boundary}"},
            method="POST",
        )
        with urllib.request.urlopen(request, timeout=max(self.timeout, 15.0)) as response:
            return json.loads(response.read().decode("utf-8"))


class CameraAdapter:
    """Capture one JPEG from Go2's video topic, SDK, or an explicit command."""

    def __init__(self, node: Node):
        self.node = node
        self.mode = str(node.get_parameter("camera_mode").value)
        self.topic = str(node.get_parameter("camera_topic").value)
        self.interface = str(node.get_parameter("sdk_interface").value)
        self.sdk_path = str(node.get_parameter("sdk_python_path").value)
        self.command = str(node.get_parameter("capture_command").value)
        self.client = None
        self._sdk_initialized = False
        self._latest_video = None
        self._video_condition = __import__("threading").Condition(__import__("threading").Lock())
        self._subscription = None
        if self.mode == "topic":
            try:
                from unitree_go.msg import Go2FrontVideoData
                self._subscription = node.create_subscription(
                    Go2FrontVideoData, self.topic, self._video_callback, 10
                )
                node.get_logger().info(f"camera topic enabled: {self.topic}")
            except ImportError as exc:
                raise RuntimeError("camera_mode=topic 但 unitree_go 消息不可用") from exc

    def _video_callback(self, message):
        payload = bytes(message.video720p or message.video360p or message.video180p)
        if not payload:
            return
        with self._video_condition:
            self._latest_video = payload
            self._video_condition.notify_all()

    def capture(self, target: Path) -> None:
        if self.mode == "topic":
            self._capture_topic(target)
            return
        if self.mode == "command":
            if not self.command:
                raise RuntimeError("camera_mode=command 但 capture_command 为空")
            command = self.command.format(output=shlex.quote(str(target)))
            result = subprocess.run(command, shell=True, timeout=15, capture_output=True, text=True)
            if result.returncode != 0:
                raise RuntimeError(result.stderr.strip() or f"拍照命令退出码 {result.returncode}")
            if not target.exists() or target.stat().st_size == 0:
                raise RuntimeError("拍照命令未生成图片")
            return

        if self.sdk_path and self.sdk_path not in sys.path:
            sys.path.insert(0, self.sdk_path)
        try:
            from unitree_sdk2py.core.channel import ChannelFactoryInitialize
            from unitree_sdk2py.go2.video.video_client import VideoClient
        except ImportError as exc:
            raise RuntimeError(
                "未找到 unitree_sdk2py；请挂载 SDK，或设置 camera_mode=command"
            ) from exc
        if not self._sdk_initialized:
            if self.interface:
                ChannelFactoryInitialize(0, self.interface)
            else:
                ChannelFactoryInitialize(0)
            self.client = VideoClient()
            self.client.SetTimeout(3.0)
            self.client.Init()
            self._sdk_initialized = True
        code, data = self.client.GetImageSample()
        if code != 0 or not data:
            raise RuntimeError(f"GetImageSample 失败，返回码 {code}")
        target.write_bytes(bytes(data))

    def _capture_topic(self, target: Path) -> None:
        try:
            import cv2
            import numpy as np
        except ImportError as exc:
            raise RuntimeError("camera_mode=topic 需要 python3-opencv 和 numpy") from exc
        deadline = time.monotonic() + 10.0
        with self._video_condition:
            while self._latest_video is None and time.monotonic() < deadline:
                self._video_condition.wait(timeout=0.5)
            payload = self._latest_video
        if not payload:
            raise RuntimeError(f"等待 {self.topic} 图像超时")
        frame = cv2.imdecode(np.frombuffer(payload, dtype=np.uint8), cv2.IMREAD_COLOR)
        if frame is None or frame.size == 0:
            raise RuntimeError("无法解码 Go2 video720p 数据")
        if not cv2.imwrite(str(target), frame, [int(cv2.IMWRITE_JPEG_QUALITY), 90]):
            raise RuntimeError("JPEG 写入失败")


class InspectionExecutor(Node):
    def __init__(self):
        super().__init__("go2_inspection_executor")
        self.declare_parameter("api_url", "http://127.0.0.1:8000")
        self.declare_parameter("poll_interval_sec", 2.0)
        self.declare_parameter("nav_timeout_sec", 180.0)
        self.declare_parameter("max_nav_retries", 1)
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("camera_mode", "sdk")
        self.declare_parameter("camera_topic", "/frontvideostream")
        self.declare_parameter("sdk_interface", "")
        self.declare_parameter("sdk_python_path", "")
        self.declare_parameter("capture_command", "")
        self.declare_parameter("execution_enabled", False)
        self.api = LaptopApi(str(self.get_parameter("api_url").value))
        self.nav_client = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.camera = CameraAdapter(self)
        self.poll_interval = float(self.get_parameter("poll_interval_sec").value)
        self.nav_timeout = float(self.get_parameter("nav_timeout_sec").value)
        self.max_retries = int(self.get_parameter("max_nav_retries").value)
        self.map_frame = str(self.get_parameter("map_frame").value)
        self.execution_enabled = bool(self.get_parameter("execution_enabled").value)
        self.current: RuntimePoint | None = None
        self.current_task_id: str | None = None
        self.last_poll = 0.0
        self.last_robot_update = 0.0
        self.busy = False
        self.create_timer(0.1, self.tick)
        mode = "enabled" if self.execution_enabled else "monitor-only (no motion)"
        self.get_logger().info(
            f"inspection executor ready, API={self.api.base_url}, execution={mode}"
        )
        if not self.execution_enabled:
            self._safe_robot_update("ready_no_motion", "巡检执行器只读监控，运动执行未启用")

    def tick(self):
        try:
            if self.current is not None:
                self._advance_current()
                return
            if time.monotonic() - self.last_poll < self.poll_interval:
                return
            self.last_poll = time.monotonic()
            self._poll_for_task()
        except Exception as exc:
            self.get_logger().error(f"巡检执行器异常: {exc}")
            self._safe_robot_update("error", str(exc))

    def _poll_for_task(self):
        try:
            tasks = self.api.list_tasks()
        except (urllib.error.URLError, TimeoutError, OSError) as exc:
            self.get_logger().warning(f"无法连接笔记本 API: {exc}")
            return
        for task in tasks:
            if task.get("status") != "running":
                continue
            if not self.execution_enabled:
                self.get_logger().warning(
                    f"发现 running 任务 {task.get('name', task.get('id'))}，"
                    "但 execution_enabled=false，未发送导航目标"
                )
                self._safe_robot_update("ready_no_motion", "存在运行任务，但运动执行未启用")
                return
            points = [point for point in task.get("points", []) if point.get("status") not in TERMINAL_POINT_STATES]
            if not points:
                continue
            self.current_task_id = task["id"]
            point = points[0]
            self.current = RuntimePoint(task_id=task["id"], point=point)
            self._safe_robot_update("inspection", f"执行任务 {task.get('name', task['id'])}")
            self.get_logger().info(f"开始巡检点 {point.get('name', point['id'])}")
            self._send_navigation_goal()
            return

    def _send_navigation_goal(self):
        if self.current is None:
            return
        point = self.current.point
        self.current.attempts += 1
        self.current.stage = "waiting_goal"
        self._safe_point_status("navigating", f"前往巡检点 {point.get('name', point['id'])}")
        if not self.nav_client.wait_for_server(timeout_sec=3.0):
            raise RuntimeError("navigate_to_pose action server 不可用")
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = self.map_frame
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(point["x"])
        goal.pose.pose.position.y = float(point["y"])
        yaw = float(point.get("yaw", 0.0))
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
        self.current.goal_future = self.nav_client.send_goal_async(goal)

    def _advance_current(self):
        current = self.current
        if current is None:
            return
        if current.stage == "waiting_goal":
            if not current.goal_future.done():
                return
            goal_handle = current.goal_future.result()
            if not goal_handle or not goal_handle.accepted:
                self._navigation_failed("Nav2 拒绝目标")
                return
            current.stage = "navigating"
            current.goal_handle = goal_handle
            current.result_future = goal_handle.get_result_async()
            current.started_at = time.monotonic()
            return
        if current.stage == "retry_wait":
            if time.monotonic() >= current.retry_after:
                self._send_navigation_goal()
            return
        if current.stage == "cancelling":
            if current.cancel_future is None or not current.cancel_future.done():
                return
            try:
                response = current.cancel_future.result()
                if not response or not response.goals_canceling:
                    self.get_logger().warning("Nav2 未确认取消超时目标")
            except Exception as exc:
                self.get_logger().warning(f"取消 Nav2 目标失败: {exc}")
            message = current.failure_message or "导航已取消"
            current.goal_handle = None
            current.result_future = None
            current.cancel_future = None
            current.failure_message = None
            self._navigation_failed(message)
            return
        if current.stage == "navigating":
            if time.monotonic() - current.started_at > self.nav_timeout:
                self._cancel_current_goal("导航超时")
                return
            if not current.result_future.done():
                return
            result = current.result_future.result()
            if result.status != GoalStatus.STATUS_SUCCEEDED:
                self._navigation_failed(f"Nav2 失败，状态码 {result.status}")
                return
            current.stage = "capturing"
            self._safe_point_status("arrived", "已到达巡检点")
            self._capture_and_upload()

    def _cancel_current_goal(self, message: str):
        current = self.current
        if current is None:
            return
        if current.goal_handle is None:
            self._navigation_failed(message)
            return
        current.failure_message = message
        current.stage = "cancelling"
        current.cancel_future = current.goal_handle.cancel_goal_async()
        self.get_logger().warning(f"{message}，正在取消当前 Nav2 目标")

    def _capture_and_upload(self):
        current = self.current
        if current is None:
            return
        point = current.point
        self._safe_point_status("capturing", "正在采集现场图片")
        try:
            with tempfile.TemporaryDirectory(prefix="go2-inspection-") as directory:
                image_path = Path(directory) / f"{point['id']}.jpg"
                self.camera.capture(image_path)
                self._safe_point_status("uploaded", "图片已采集，正在上传")
                self.api.upload_image(current.task_id, point["id"], image_path)
            self._safe_point_status("recorded", "巡检点已记录")
            self.get_logger().info(f"巡检点完成: {point.get('name', point['id'])}")
            self.current = None
            self.current_task_id = None
            self.last_poll = 0.0
        except Exception as exc:
            self.get_logger().error(f"图片采集或上传失败: {exc}")
            self._safe_point_status("upload_failed", error=str(exc))
            self._safe_point_status("skipped", "图片失败，跳过该点", error=str(exc))
            self.current = None
            self.current_task_id = None

    def _navigation_failed(self, message: str):
        current = self.current
        if current is None:
            return
        if current.attempts <= self.max_retries:
            self.get_logger().warning(f"{message}，准备第 {current.attempts + 1} 次尝试")
            self._safe_point_status("pending", message)
            current.stage = "retry_wait"
            current.retry_after = time.monotonic() + 2.0
            current.goal_future = None
            current.goal_handle = None
            current.result_future = None
            return
        self.get_logger().error(f"{message}，达到重试上限，跳过巡检点")
        self._safe_point_status("nav_failed", error=message)
        self._safe_point_status("skipped", "导航失败，跳过该点", error=message)
        self.current = None
        self.current_task_id = None

    def shutdown(self):
        if self.current is not None and self.current.goal_handle is not None:
            try:
                self.current.goal_handle.cancel_goal_async()
                self.get_logger().warning("执行器退出，已请求取消当前 Nav2 目标")
            except Exception as exc:
                self.get_logger().warning(f"退出时取消 Nav2 目标失败: {exc}")
        try:
            self.nav_client.destroy()
        except (KeyboardInterrupt, ExternalShutdownException):
            pass

    def _safe_point_status(self, status: str, message: str | None = None, error: str | None = None):
        if self.current is None:
            return
        try:
            self.api.update_point(self.current.task_id, self.current.point["id"], status, message, error)
        except Exception as exc:
            self.get_logger().warning(f"更新巡检点状态失败: {exc}")

    def _safe_robot_update(self, state: str, message: str | None = None):
        if time.monotonic() - self.last_robot_update < 1.0 and state == "inspection":
            return
        self.last_robot_update = time.monotonic()
        try:
            self.api.update_robot(state, message)
        except Exception as exc:
            self.get_logger().debug(f"更新机器人状态失败: {exc}")


def main(args=None):
    rclpy.init(args=args)
    node = InspectionExecutor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
