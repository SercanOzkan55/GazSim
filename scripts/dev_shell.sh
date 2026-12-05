#!/usr/bin/env bash
set -euo pipefail

# Allow local Docker containers to open Gazebo / RViz GUI windows
if command -v xhost >/dev/null 2>&1; then
  xhost +local:docker >/dev/null 2>&1 || true
fi

DOCKER_CMD="docker"
if ! docker info >/dev/null 2>&1; then
  DOCKER_CMD="sudo docker"
fi

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "${SCRIPT_DIR}/.."

if [ "${1:-}" = "--build" ]; then
  $DOCKER_CMD compose build
fi

$DOCKER_CMD compose up -d
$DOCKER_CMD compose exec gazsim bash
