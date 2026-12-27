#!/bin/sh
set -eu

# 어느 폴더에서 실행해도 이 스크립트 옆의 check.py를 찾는다.
# 현재 작업 폴더는 그대로 두므로 --recording에 지정한 상대 경로도 유지된다.
script_directory=$(CDPATH= cd -P "$(dirname "$0")" && pwd)

# 옵션이 없으면 저장 기록을 검증한다. --live를 지정하면 새 주행을 시작한다.
# "$@"로 입력한 옵션을 그대로 넘기고, 검증 결과의 종료 코드도 유지한다.
exec python3 -B "$script_directory/check.py" "$@"
