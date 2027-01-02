FROM ros:jazzy-ros-base
# Gazebo Harmonic, ROS 2 제어기, 제조사의 UR5e 모델 및 로컬 화면용 패키지를 설치한다.
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
    ros-jazzy-ur-description ros-jazzy-xacro ros-jazzy-robot-state-publisher \
    ros-jazzy-ros-gz-sim ros-jazzy-ros-gz-bridge ros-jazzy-gz-ros2-control \
    ros-jazzy-joint-state-broadcaster ros-jazzy-joint-trajectory-controller \
    ros-jazzy-ros2controlcli \
    xvfb x11vnc novnc websockify libgl1-mesa-dri fonts-dejavu-core \
    fonts-nanum python3-pyqt5 python3-numpy xdotool && rm -rf /var/lib/apt/lists/*
# Python에서 MoveIt 2의 PlanningScene과 실제 로봇의 충돌 형상을 사용한다.
RUN apt-get update -qq && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends ros-jazzy-moveit-py && rm -rf /var/lib/apt/lists/*
# 산업용 팔의 이송 구간에 MoveIt 2의 OMPL 경로 계획기를 사용한다.
RUN apt-get update -qq && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends ros-jazzy-moveit-planners-ompl && rm -rf /var/lib/apt/lists/*
COPY services/planning_context /tmp/planning_context
RUN . /opt/ros/jazzy/setup.sh && \
    cmake -S /tmp/planning_context -B /tmp/planning_context/build && \
    cmake --build /tmp/planning_context/build --target install && \
    rm -rf /tmp/planning_context
WORKDIR /workcell
