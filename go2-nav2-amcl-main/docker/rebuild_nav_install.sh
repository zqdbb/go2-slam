#!/usr/bin/env bash
# Build only. Old volumes and containers are never modified or restarted.
set -euo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)
root=$(cd "$here/.." && pwd -P)
image=${GO2_IMAGE:-go2-slam:humble-arm64}
src=${GO2_UNITREE_SOURCE:-/home/unitree/unitree_ros2/cyclonedds_ws/src}
[[ -d "$src" && -f "$root/src/go2_inspection/package.xml" ]] || {
  echo "Check GO2_UNITREE_SOURCE ($src) and the real branch checkout ($root/src)." >&2
  exit 2
}
src=$(cd "$src" && pwd -P)
sudo docker image inspect "$image" >/dev/null
id="go2_$(date -u +%Y%m%dT%H%M%SZ)_$$"
echo "New install volumes: ${id}_unitree and ${id}_project"
for volume in "${id}_unitree" "${id}_project"; do
  if sudo docker volume inspect "$volume" >/dev/null 2>&1; then
    echo "Refusing to overwrite $volume" >&2
    exit 2
  fi
  sudo docker volume create "$volume" >/dev/null
done
common=(--rm --network none --entrypoint /bin/bash)
sudo docker run "${common[@]}" \
  -v "$src:/opt/unitree_src:ro" \
  -v "$root/src:/opt/go2_ws/src/go2-nav2-amcl-main/src:ro" \
  -v "${id}_unitree:/opt/unitree_ws/install" \
  -v "${id}_project:/opt/go2_ws/install" \
  -e CMAKE_BUILD_PARALLEL_LEVEL=2 "$image" -ec '
    source /opt/ros/humble/setup.bash
    mkdir -p /opt/unitree_ws/src
    cd /opt/unitree_ws
    cp -a /opt/unitree_src/. src/
    colcon build --executor sequential --base-paths src --packages-select unitree_api unitree_go
    source install/setup.bash
    cd /opt/go2_ws
    # Some Python builds write egg-info in the source tree. Use a writable copy.
    cp -a src/go2-nav2-amcl-main/src /tmp/go2-src
    colcon build --executor sequential --base-paths /tmp/go2-src --cmake-args -DBUILD_TESTING=OFF
  '
# A second container makes stale links into the discarded build tree observable.
sudo docker run "${common[@]}" -i \
  -v "${id}_unitree:/opt/unitree_ws/install:ro" \
  -v "${id}_project:/opt/go2_ws/install:ro" \
  "$image" -s < "$here/verify_install.sh"
echo "Build verified. No services changed. For a new navigation container use:"
echo "export GO2_INSTALL_ID=$id"
echo "export GO2_NAV_CONTAINER=nav-$id"
