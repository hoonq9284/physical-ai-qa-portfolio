FROM ros:jazzy-ros-base
# Gazebo Harmonic, ROS 2 제어기, 제조사의 UR5e 모델 및 로컬 화면용 패키지를 설치한다.
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
    ros-jazzy-ur-description ros-jazzy-xacro ros-jazzy-robot-state-publisher \
    ros-jazzy-ros-gz-sim ros-jazzy-ros-gz-bridge ros-jazzy-gz-ros2-control \
    ros-jazzy-joint-state-broadcaster ros-jazzy-joint-trajectory-controller \
    ros-jazzy-ros2controlcli \
    xvfb x11vnc novnc websockify libgl1-mesa-dri fonts-dejavu-core \
    fonts-nanum python3-pyqt5 python3-numpy xdotool && rm -rf /var/lib/apt/lists/*
WORKDIR /workcell
