#!/usr/bin/env bash
set -eo pipefail
rm -f /tmp/ready
# Xacro는 반복되는 부품 정의와 계산식을 펼쳐 시뮬레이터에 전달할 파일을 만든다.
xacro models/workcell.sdf.xacro > /tmp/workcell.sdf
xacro models/arm.urdf.xacro > /tmp/arm.urdf

# 서버는 그래픽 없이 실행한다. /clock을 통해 ROS 제어기와 Gazebo의 시계를 맞춘다.
gz sim -s -r /tmp/workcell.sdf &
ros2 run ros_gz_bridge parameter_bridge '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock' &
ros2 run robot_state_publisher robot_state_publisher --ros-args -p robot_description:="$(cat /tmp/arm.urdf)" -p use_sim_time:=true &

# 로봇을 삽입하면 모델에 연결된 gz_ros2_control 플러그인이 제어기 관리자를 만든다.
timeout 40 ros2 run ros_gz_sim create -world workcell -file /tmp/arm.urdf -name arm
ros2 run controller_manager spawner joint_state_broadcaster workcell_controller --controller-manager-timeout 30
timeout 12 ros2 topic echo --once /joint_states sensor_msgs/msg/JointState --field position
# 자동 시험은 화면을 닫아도 끝까지 수행하도록 물리 서버에서 관리한다.
python3 -m services.runner &
touch /tmp/ready
wait -n
