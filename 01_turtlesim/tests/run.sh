#!/bin/sh
set -eu

# 터미널의 현재 위치와 관계없이 이 스크립트가 있는 폴더에서 테스트를 찾는다.
script_directory=$(CDPATH= cd -P "$(dirname "$0")" && pwd)

# test*.py 파일을 자동으로 찾아 각 테스트의 이름과 결과를 표시한다.
# 추가 옵션은 "$@"로 전달하고, 실패하면 Python의 종료 코드를 그대로 돌려준다.
exec python3 -B -m unittest discover -s "$script_directory" -v "$@"
