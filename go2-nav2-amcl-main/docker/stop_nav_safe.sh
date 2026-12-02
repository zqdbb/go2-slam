#!/usr/bin/env bash
set -euo pipefail

CONTAINER_NAME="${GO2_NAV_CONTAINER:-go2-nav-safe}"

if ! sudo docker ps --format '{{.Names}}' | grep -Fxq "$CONTAINER_NAME"; then
  echo "$CONTAINER_NAME is not running"
  exit 0
fi

exec sudo docker stop -t 20 "$CONTAINER_NAME"
