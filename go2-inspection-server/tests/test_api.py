from pathlib import Path

from fastapi.testclient import TestClient

from go2_inspection_server import create_app


def make_client(tmp_path: Path) -> TestClient:
    app = create_app(tmp_path / "inspection.db", tmp_path / "images")
    return TestClient(app)


def create_sample_task(client: TestClient) -> dict:
    response = client.post(
        "/api/tasks",
        json={
            "name": "一楼巡检",
            "points": [
                {"name": "配电柜", "x": 1.2, "y": 2.3, "yaw": 0.5},
                {"name": "消防通道", "x": 4.0, "y": 1.0, "yaw": -1.57},
            ],
        },
    )
    assert response.status_code == 201
    return response.json()


def test_robot_compatible_task_flow(tmp_path: Path):
    with make_client(tmp_path) as client:
        task = create_sample_task(client)
        task_id = task["id"]
        point_ids = [point["id"] for point in task["points"]]

        started = client.post(f"/api/tasks/{task_id}/start")
        assert started.status_code == 200
        assert started.json()["status"] == "running"

        listed = client.get("/api/tasks")
        assert listed.status_code == 200
        assert listed.json()[0]["status"] == "running"

        for point_id in point_ids:
            for status in ("navigating", "arrived", "capturing", "uploaded", "recorded"):
                updated = client.post(
                    f"/api/tasks/{task_id}/points/{point_id}/status",
                    json={"status": status, "message": f"state={status}"},
                )
                assert updated.status_code == 200
                assert updated.json()["status"] == status

        completed = client.get(f"/api/tasks/{task_id}")
        assert completed.json()["status"] == "completed"


def test_image_upload_and_robot_status(tmp_path: Path):
    with make_client(tmp_path) as client:
        task = create_sample_task(client)
        point = task["points"][0]
        response = client.post(
            f"/api/tasks/{task['id']}/points/{point['id']}/image",
            files={"image": ("frame.jpg", b"fake-jpeg-data", "image/jpeg")},
        )
        assert response.status_code == 200
        image_url = response.json()["image_url"]
        assert image_url.startswith("/uploads/")
        assert (tmp_path / "images" / image_url.rsplit("/", 1)[-1]).exists()

        robot = client.post(
            "/api/robot/status",
            json={"state": "inspection", "message": "执行任务"},
        )
        assert robot.status_code == 200
        assert robot.json()["robot_id"] == "go2-edu"

        fetched = client.get("/api/robot/status")
        assert fetched.status_code == 200
        assert fetched.json()["state"] == "inspection"


def test_rejects_invalid_image_type(tmp_path: Path):
    with make_client(tmp_path) as client:
        task = create_sample_task(client)
        point = task["points"][0]
        response = client.post(
            f"/api/tasks/{task['id']}/points/{point['id']}/image",
            files={"image": ("note.txt", b"not-an-image", "text/plain")},
        )
        assert response.status_code == 415
