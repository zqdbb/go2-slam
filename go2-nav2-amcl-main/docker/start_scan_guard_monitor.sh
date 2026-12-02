#!/usr/bin/env bash
set -euo pipefail
# Diagnostic deployment only. This process cannot publish Twist messages.
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="${GO2_PROJECT_ROOT:-$(cd "$SCRIPT_DIR/.." && pwd)}"
IMAGE="${GO2_IMAGE:-go2-slam:humble-arm64}"
NAME=go2-scan-guard-monitor
if sudo docker container inspect "$NAME" >/dev/null 2>&1; then
  echo "Refusing to replace an existing $NAME; inspect it explicitly." >&2
  exit 2
fi
exec sudo docker run -d --name "$NAME" --restart unless-stopped \
  --network host --ipc host \
  -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
  -v "$PROJECT_ROOT/tools:/opt/go2_safety:ro" \
  --entrypoint /bin/bash "$IMAGE" -lc '
    source /opt/ros/humble/setup.bash
    exec /usr/bin/python3 /opt/go2_safety/scan_health_guard.py --ros-args \
      -p output_enabled:=false -p require_localization:=true
  '
