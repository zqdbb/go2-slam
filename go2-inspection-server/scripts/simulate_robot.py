from __future__ import annotations

import argparse
import json
import struct
import urllib.request
import uuid
import zlib
from datetime import UTC, datetime


def request(base_url: str, method: str, path: str, payload: dict | None = None):
    body = None if payload is None else json.dumps(payload).encode("utf-8")
    headers = {"Accept": "application/json"}
    if body is not None:
        headers["Content-Type"] = "application/json"
    req = urllib.request.Request(base_url + path, data=body, headers=headers, method=method)
    with urllib.request.urlopen(req, timeout=10) as response:
        return json.loads(response.read().decode("utf-8"))


def make_png() -> bytes:
    def chunk(kind: bytes, data: bytes) -> bytes:
        value = kind + data
        return struct.pack(">I", len(data)) + value + struct.pack(">I", zlib.crc32(value))

    raw_pixel = b"\x00\x1f\x7a\xc9"
    return (
        b"\x89PNG\r\n\x1a\n"
        + chunk(b"IHDR", struct.pack(">IIBBBBB", 1, 1, 8, 2, 0, 0, 0))
        + chunk(b"IDAT", zlib.compress(raw_pixel))
        + chunk(b"IEND", b"")
    )


def upload_image(base_url: str, task_id: str, point_id: str) -> dict:
    boundary = f"----go2sim{uuid.uuid4().hex}"
    prefix = (
        f"--{boundary}\r\n"
        'Content-Disposition: form-data; name="image"; filename="simulated.png"\r\n'
        "Content-Type: image/png\r\n\r\n"
    ).encode()
    body = prefix + make_png() + f"\r\n--{boundary}--\r\n".encode()
    req = urllib.request.Request(
        base_url + f"/api/tasks/{task_id}/points/{point_id}/image",
        data=body,
        headers={"Accept": "application/json", "Content-Type": f"multipart/form-data; boundary={boundary}"},
        method="POST",
    )
    with urllib.request.urlopen(req, timeout=10) as response:
        return json.loads(response.read().decode("utf-8"))


def main() -> None:
    parser = argparse.ArgumentParser(description="Exercise the API without sending robot navigation commands.")
    parser.add_argument("--base-url", default="http://127.0.0.1:8000")
    args = parser.parse_args()
    base_url = args.base_url.rstrip("/")

    health = request(base_url, "GET", "/health")
    assert health["status"] == "ok"
    task = request(
        base_url,
        "POST",
        "/api/tasks",
        {
            "name": f"API模拟联调 {datetime.now(UTC).isoformat(timespec='seconds')}",
            "points": [{"name": "模拟点位", "x": 0.0, "y": 0.0, "yaw": 0.0}],
        },
    )
    task_id = task["id"]
    point_id = task["points"][0]["id"]
    request(base_url, "POST", f"/api/tasks/{task_id}/start")
    request(base_url, "POST", "/api/robot/status", {"state": "simulation", "message": "无导航命令"})
    for status in ("navigating", "arrived", "capturing"):
        request(
            base_url,
            "POST",
            f"/api/tasks/{task_id}/points/{point_id}/status",
            {"status": status, "message": "模拟机器人回报"},
        )
    upload_image(base_url, task_id, point_id)
    request(
        base_url,
        "POST",
        f"/api/tasks/{task_id}/points/{point_id}/status",
        {"status": "recorded", "message": "模拟巡检完成"},
    )
    completed = request(base_url, "GET", f"/api/tasks/{task_id}")
    assert completed["status"] == "completed"
    assert completed["points"][0]["image_url"]
    print(json.dumps({"result": "ok", "task_id": task_id, "status": completed["status"]}, ensure_ascii=False))


if __name__ == "__main__":
    main()
