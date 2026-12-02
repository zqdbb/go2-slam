#!/usr/bin/env bash
set -euo pipefail

IMAGE="${GO2_IMAGE:-go2-slam:humble-arm64}"
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="${GO2_PROJECT_ROOT:-$(cd "$SCRIPT_DIR/.." && pwd)}"
MAP_DIRECTORY="${GO2_MAP_DIR:-$PROJECT_ROOT/../maps/inspection}"
UNITREE_SOURCE="${GO2_UNITREE_SOURCE:-/home/unitree/unitree_ros2/cyclonedds_ws/src}"
MAP_FILE="${GO2_MAP_FILE:-/root/go2_maps/map_clean_metric.yaml}"
CONTAINER_NAME="${GO2_NAV_CONTAINER:-go2-nav-safe}"
if [[ ! -f "$MAP_DIRECTORY/$(basename "$MAP_FILE")" || ! -f "$MAP_DIRECTORY/map_clean.pgm" ]]; then
  echo "Map assets missing under $MAP_DIRECTORY. Restore maps/inspection or set GO2_MAP_DIR." >&2
  exit 2
fi
MAP_DIRECTORY="$(cd "$MAP_DIRECTORY" && pwd -P)"

if sudo docker container inspect "$CONTAINER_NAME" >/dev/null 2>&1; then
  existing_command="$(sudo docker inspect --format '{{json .Config.Cmd}}' "$CONTAINER_NAME")"
  existing_map_directory="$(sudo docker inspect --format '{{range .Mounts}}{{if eq .Destination "/root/go2_maps"}}{{.Source}}{{end}}{{end}}' "$CONTAINER_NAME")"
  if [[ "$existing_map_directory" != "$MAP_DIRECTORY" ]]; then
    echo "Refusing to reuse $CONTAINER_NAME: map mount is $existing_map_directory, requested $MAP_DIRECTORY." >&2
    echo "Inspect the map first; set GO2_MAP_DIR to the verified existing directory to reuse it." >&2
    exit 2
  fi
  if [[ "$existing_command" != *"map:=$MAP_FILE "* && "$existing_command" != *"map:=$MAP_FILE\\n"* ]]; then
    echo "Refusing to reuse $CONTAINER_NAME: its saved launch command uses a different map." >&2
    echo "Back up/recreate that container explicitly; restarting it does not change its map." >&2
    exit 2
  fi
fi

if sudo docker ps --format '{{.Names}}' | grep -Fxq "$CONTAINER_NAME"; then
  echo "$CONTAINER_NAME is already running"
  exit 0
fi

if sudo docker ps -a --format '{{.Names}}' | grep -Fxq "$CONTAINER_NAME"; then
  exec sudo docker start "$CONTAINER_NAME"
fi

if [[ ! -d "$UNITREE_SOURCE" ]]; then
  echo "Unitree ROS source missing: $UNITREE_SOURCE. Set GO2_UNITREE_SOURCE; see docs/PORTABLE_SETUP.md." >&2
  exit 2
fi
if ! sudo docker image inspect "$IMAGE" >/dev/null 2>&1; then
  echo "Docker image missing: $IMAGE. Build the ARM64 robot environment first; see docs/PORTABLE_SETUP.md." >&2
  exit 2
fi
for volume in go2-nav2-amcl-main_go2_build go2-nav2-amcl-main_unitree_build; do
  if ! sudo docker volume inspect "$volume" >/dev/null 2>&1; then
    echo "Build volume missing: $volume. Run the documented build step before starting Nav2." >&2
    exit 2
  fi
done

exec sudo docker run -d \
  --name "$CONTAINER_NAME" \
  --restart unless-stopped \
  --network host \
  --ipc host \
  --privileged \
  -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" \
  -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
  -v "$PROJECT_ROOT:/opt/go2_ws/src/go2-nav2-amcl-main:ro" \
  -v go2-nav2-amcl-main_go2_build:/opt/go2_ws/install \
  -v go2-nav2-amcl-main_unitree_build:/opt/unitree_ws/install \
  -v "$UNITREE_SOURCE:/opt/unitree_src:ro" \
  -v "$MAP_DIRECTORY:/root/go2_maps:ro" \
  --entrypoint /bin/bash \
  "$IMAGE" -lc '
    source /opt/ros/humble/setup.bash
    source /opt/unitree_ws/install/setup.bash
    source /opt/go2_ws/install/setup.bash
    exec ros2 launch nav2_bringup bringup_launch.py \
      map:='"$MAP_FILE"' \
      params_file:=/opt/go2_ws/src/go2-nav2-amcl-main/src/go2_navigation2/config/nav2_params.yaml \
      use_sim_time:=false \
      autostart:=true \
      use_composition:=False \
      use_respawn:=False
  '
