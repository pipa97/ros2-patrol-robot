#!/bin/bash
set -e
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
xhost +local:docker
docker compose -f "${SCRIPT_DIR}/docker-compose.yml" up -d
