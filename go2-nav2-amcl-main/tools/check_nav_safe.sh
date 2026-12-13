#!/usr/bin/env bash
set -euo pipefail

CONTAINER_NAME="${GO2_NAV_CONTAINER:-go2-nav-safe}"
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)
sudo docker inspect --format '{{.Name}} status={{.State.Status}} restarts={{.RestartCount}}{{range .Mounts}}{{println}}{{.Destination}} <- {{.Source}}{{end}}' "$CONTAINER_NAME"
if ! sudo docker exec -i "$CONTAINER_NAME" bash -s < "$here/../docker/verify_install.sh"; then
  echo "Container or workspace check failed. Last Nav2 logs:" >&2
  sudo docker logs --tail 50 "$CONTAINER_NAME" >&2
  exit 2
fi

sudo docker exec "$CONTAINER_NAME" bash -lc '
  set -eo pipefail
  source /opt/ros/humble/setup.bash
  source /opt/unitree_ws/install/setup.bash
  source /opt/go2_ws/install/setup.bash
  echo "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0} RMW=${RMW_IMPLEMENTATION:-default}"

  failed=0
  for node in map_server amcl controller_server smoother_server planner_server \
      behavior_server bt_navigator waypoint_follower velocity_smoother; do
    rc=0
    state="$(timeout 5 ros2 lifecycle get "/$node" 2>&1)" || rc=$?
    if ((rc)); then
      printf "%s: query failed (exit %s) %s\n" "$node" "$rc" "$state"
      failed=1
      continue
    fi
    printf "%s: %s\n" "$node" "$state"
    case "$state" in
      "active [3]") ;;
      *) failed=1 ;;
    esac
  done

  echo "--- map -> base_link ---"
  tf_report="$(timeout 5 ros2 run tf2_ros tf2_echo map base_link 2>&1 || true)"
  printf "%s\n" "$tf_report" | tail -n 12
  grep -q "Translation:" <<<"$tf_report" || failed=1

  echo "--- navigate_to_pose ---"
  action_info="$(timeout 5 ros2 action info /navigate_to_pose 2>&1 || true)"
  printf "%s\n" "$action_info"
  grep -Eq "^Action servers: 1[[:space:]]*$" <<<"$action_info" || failed=1

  echo "--- cmd_vel silence (5 seconds) ---"
  rc=0
  output="$(timeout 5 ros2 topic echo /cmd_vel geometry_msgs/msg/Twist --once 2>&1)" || rc=$?
  if ((rc == 0)) || grep -q "linear:" <<<"$output"; then
    printf "unexpected /cmd_vel traffic:\n%s\n" "$output" >&2
    failed=1
  elif ((rc == 124)); then
    echo "No /cmd_vel sample received in 5 seconds."
  else
    echo "Could not observe /cmd_vel (exit $rc): $output" >&2
    failed=1
  fi

  exit "$failed"
'
