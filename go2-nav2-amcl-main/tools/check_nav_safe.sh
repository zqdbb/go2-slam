#!/usr/bin/env bash
set -euo pipefail

CONTAINER_NAME="${GO2_NAV_CONTAINER:-go2-nav-safe}"

sudo docker exec "$CONTAINER_NAME" bash -lc '
  set -eo pipefail
  source /opt/ros/humble/setup.bash
  source /opt/unitree_ws/install/setup.bash
  source /opt/go2_ws/install/setup.bash
  export ROS2CLI_NO_DAEMON=1

  failed=0
  for node in map_server amcl controller_server smoother_server planner_server \
      behavior_server bt_navigator waypoint_follower velocity_smoother; do
    state="$(timeout 5 ros2 lifecycle get "/$node" 2>/dev/null || true)"
    printf "%s: %s\n" "$node" "$state"
    case "$state" in
      "active [3]") ;;
      *) failed=1 ;;
    esac
  done

  echo "--- map -> base_link ---"
  timeout 5 ros2 run tf2_ros tf2_echo map base_link 2>&1 | sed -n "1,8p" || failed=1

  echo "--- navigate_to_pose ---"
  action_info="$(timeout 5 ros2 action info /navigate_to_pose 2>&1 || true)"
  printf "%s\n" "$action_info"
  grep -q "Action servers: 1" <<<"$action_info" || failed=1

  echo "--- cmd_vel silence (5 seconds) ---"
  output="$(timeout 5 ros2 topic hz /cmd_vel 2>&1 || true)"
  if grep -q "average rate" <<<"$output"; then
    printf "unexpected /cmd_vel traffic:\n%s\n" "$output" >&2
    failed=1
  else
    echo "no /cmd_vel messages observed"
  fi

  exit "$failed"
'
