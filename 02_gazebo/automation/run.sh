#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
# 실행 중인 시뮬레이터에 명령을 한 번 전송한다. 결과 파일은 따로 저장하지 않는다.
docker compose exec -T simulator /ros_entrypoint.sh python3 -m automation.cli "$@"
