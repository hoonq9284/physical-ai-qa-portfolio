#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
# 로봇을 움직이지 않고 계산식과 판정 로직을 검증한다.
docker compose exec -T simulator /ros_entrypoint.sh python3 -m unittest discover -s tests -v
