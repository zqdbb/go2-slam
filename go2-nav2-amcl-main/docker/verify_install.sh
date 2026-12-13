#!/usr/bin/env bash
# Run in a runtime container, with neither build directory mounted.
set -eo pipefail
cd /opt/go2_ws
bad=0
for prefix in /opt/unitree_ws/install /opt/go2_ws/install; do
  if [[ ! -r "$prefix/setup.bash" ]]; then
    echo "Missing $prefix/setup.bash" >&2
    bad=1
    continue
  fi
  broken=$(find "$prefix" -xtype l -print)
  if [[ -n "$broken" ]]; then
    echo "Broken install links (first 12):" >&2
    head -n 12 <<<"$broken" >&2
    bad=1
  fi
done
for pkg in go2_core go2_driver go2_perception go2_slam go2_navigation2; do
  hook="/opt/go2_ws/install/$pkg/share/$pkg/local_setup.bash"
  if [[ ! -r "$hook" ]]; then
    echo "Missing $hook" >&2
    bad=1
  fi
done
if ((bad)); then
  echo "Incomplete ROS install. On the host run bash docker/rebuild_nav_install.sh" >&2
  exit 2
fi
# colcon may print 'not found' and still return success.
status=0
report=$(
  {
    source /opt/ros/humble/setup.bash || exit 2
    source /opt/unitree_ws/install/setup.bash || exit 2
    source /opt/go2_ws/install/setup.bash || exit 2
    for pkg in unitree_api unitree_go go2_core go2_driver go2_perception go2_slam go2_navigation2 go2_inspection nav2_bringup; do
      ros2 pkg prefix "$pkg" || exit 2
    done
    /usr/bin/python3 -c 'import go2_inspection.inspection_executor'
  } 2>&1
) || status=$?
printf '%s\n' "$report"
if ((status)); then
  echo "ROS package or dependency check failed (see above)." >&2
  exit "$status"
fi
if grep -Eiq 'not found:|No such file or directory|pythonpath_develop\.sh' <<<"$report"; then
  echo "ROS setup reported a missing hook. Run bash docker/rebuild_nav_install.sh on the host." >&2
  exit 2
fi
echo "ROS install check passed."
