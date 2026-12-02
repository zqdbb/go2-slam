#!/usr/bin/env bash
set -eo pipefail

# ROS setup scripts reference optional variables, so enable nounset afterwards.
ROS_SETUP="${GO2_ROS_SETUP:-/opt/ros/foxy/setup.bash}"
if [[ ! -f "$ROS_SETUP" ]]; then
  echo "ROS setup missing: $ROS_SETUP. This entry runs on a ROS-equipped Linux host; see docs/PORTABLE_SETUP.md." >&2
  exit 2
fi
source "$ROS_SETUP"
set -u

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="${GO2_PROJECT_ROOT:-$(cd "$SCRIPT_DIR/../../.." && pwd)}"
SDK_ROOT="${UNITREE_SDK_PYTHON:-/home/unitree/unitree_sdk2_python}"
API_URL="${GO2_INSPECTION_API_URL:?Set GO2_INSPECTION_API_URL to the API address of your current PC}"
SDK_INTERFACE="${GO2_SDK_INTERFACE:-eth0}"
EXECUTION_ENABLED="${GO2_INSPECTION_EXECUTION_ENABLED:-false}"

case "$EXECUTION_ENABLED" in
  true|false) ;;
  *)
    echo "GO2_INSPECTION_EXECUTION_ENABLED must be true or false" >&2
    exit 2
    ;;
esac

export PYTHONPATH="$SDK_ROOT:$PROJECT_ROOT/src/go2_inspection${PYTHONPATH:+:$PYTHONPATH}"

exec /usr/bin/python3 \
  "$PROJECT_ROOT/src/go2_inspection/go2_inspection/inspection_executor.py" \
  --ros-args \
  -p "api_url:=$API_URL" \
  -p camera_mode:=sdk \
  -p "sdk_interface:=$SDK_INTERFACE" \
  -p "sdk_python_path:=$SDK_ROOT" \
  -p "execution_enabled:=$EXECUTION_ENABLED"
