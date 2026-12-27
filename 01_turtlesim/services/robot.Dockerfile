# 제어 노드도 turtlesim 패키지의 Pose 메시지 정의가 필요하다.
# 두 이미지가 설치 계층을 공유하되, 실행 프로세스와 파일은 분리한다.
# ROS 2 Jazzy에 Turtlesim 실행 파일과 위치 메시지 형식을 한 번 설치한다.
FROM ros:jazzy-ros-base AS common
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends ros-jazzy-turtlesim && rm -rf /var/lib/apt/lists/*

# docker-compose.yml에서 simulator를 선택한 컨테이너만 가상 서빙 로봇을 실행한다.
FROM common AS simulator
CMD ["ros2", "run", "turtlesim", "turtlesim_node"]

# controller 쪽은 같은 설치 환경 위에서 직접 작성한 제어 노드와 판정 함수를 실행한다.
FROM common AS controller
WORKDIR /workspace
COPY automation/restaurant.py automation/evaluation.py automation/scenarios.py pages/scenarios.json ./
COPY services/controller/ ./
CMD ["python3", "-u", "controller.py"]
