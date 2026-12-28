#!/usr/bin/env bash
set -eo pipefail
# 가상 디스플레이 위에 실제 Gazebo 창을 띄운다. 웹 브라우저는 화면과 입력만 전달한다.
Xvfb "$DISPLAY" -screen 0 1920x1080x24 -nolisten tcp &
timeout 10 bash -c 'until xdotool getdisplaygeometry 2>/dev/null; do sleep 0.2; done'
gz sim -g --gui-config /workcell/config/view.config &
x11vnc -display "$DISPLAY" -localhost -forever -shared -nopw -rfbport 5900 -quiet &
websockify --web /usr/share/novnc 6080 localhost:5900 &
# Gazebo가 실제 화면을 만든 뒤 Qt에 창 번호를 전달해 로그와 함께 배치한다.
GAZEBO_WINDOW=$(timeout 60 xdotool search --sync --onlyvisible --limit 1 --name '^Gazebo Sim$')
export GAZEBO_WINDOW
QT_SCALE_FACTOR=1.25 python3 -m services.panel &
wait -n
