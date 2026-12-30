#!/usr/bin/env bash
set -eo pipefail
rm -f /tmp/ready /tmp/camera-display
# Xacro는 반복되는 부품 정의와 계산식을 펼쳐 시뮬레이터에 전달할 파일을 만든다.
xacro models/workcell.sdf.xacro > /tmp/workcell.sdf
xacro models/arm.urdf.xacro > /tmp/arm.urdf

# 서버는 그래픽 없이 실행한다. /clock을 통해 ROS 제어기와 Gazebo의 시계를 맞춘다.
# 가상 카메라가 화면 없는 서버에서도 깊이 영상을 렌더링하도록 한다.
# 컨테이너 재시작 시 이전 화면의 잠금 파일을 피해 빈 번호를 자동 선택한다.
Xvfb -displayfd 3 -screen 0 320x240x24 -nolisten tcp 3>/tmp/camera-display &
timeout 10 bash -c 'until test -s /tmp/camera-display; do sleep 0.1; done'
export DISPLAY=":$(cat /tmp/camera-display)"
LIBGL_ALWAYS_SOFTWARE=1 LP_NUM_THREADS=2 gz sim -s -r /tmp/workcell.sdf &
ros2 run ros_gz_bridge parameter_bridge '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock' \
    '/workcell/depth@sensor_msgs/msg/Image[gz.msgs.Image' &
ros2 run robot_state_publisher robot_state_publisher --ros-args -p robot_description:="$(cat /tmp/arm.urdf)" -p use_sim_time:=true &

# 로봇을 삽입하면 모델에 연결된 gz_ros2_control 플러그인이 제어기 관리자를 만든다.
timeout 40 ros2 run ros_gz_sim create -world workcell -file /tmp/arm.urdf -name arm
ros2 run controller_manager spawner joint_state_broadcaster workcell_controller --controller-manager-timeout 30
timeout 12 ros2 topic echo --once /joint_states sensor_msgs/msg/JointState --field position
# 자동 시험은 화면을 닫아도 끝까지 수행하도록 물리 서버에서 관리한다.
python3 -m services.runner &
touch /tmp/ready
wait -n
