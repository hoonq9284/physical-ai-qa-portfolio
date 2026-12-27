# ROS 2로 가상 서빙 로봇 움직이기

[실습 안내](../README.md) · **ROS 2** · [통신](COMMUNICATION.md) · [운동학](KINEMATICS.md) · [경로 계획](NAVIGATION.md) · [판정 기준](EVALUATION.md)

**화면에서 전진을 누르면 누가 로봇의 위치를 바꿀까?** 제어기는 속도를 보내고, Turtlesim이 움직임을 계산한다. 제어기는 바뀐 위치와 방향을 수신해 대시보드에 전달한다.

```text
         /motion_controller                         /turtlesim
         +----------------+                         +----------------+
         | 속도 발행      | -- /turtle1/cmd_vel --> | 이동 계산      |
         | 자세 수신      | <-- /turtle1/pose ----- | 자세 발행      |
         | 초기화 요청    | ------ /reset --------> | 초기화 후 응답 |
         +----------------+                         +----------------+
```

## 그림에 등장하는 용어

| 용어 | 이 프로젝트에서 하는 일 |
|---|---|
| ROS 2 (Robot Operating System 2) | 프로그램이 이름과 자료형을 정해 데이터를 주고받도록 돕는다. 이 실습은 Jazzy 버전을 사용한다. |
| 노드 (Node) | 통신에 참여하는 실행 단위다. 제어 노드와 시뮬레이터 노드가 위 그림의 두 상자다. |
| 토픽 (Topic) | 연속해서 보낼 메시지에 붙인 통신 경로다. 속도와 자세는 각각 다른 토픽을 쓴다. |
| 발행자 (Publisher) | 토픽에 메시지를 보낸다. 제어기는 속도를, 시뮬레이터는 자세를 발행한다. |
| 구독자 (Subscriber) | 관심 있는 토픽에서 메시지를 받는다. 같은 노드가 발행자와 구독자 역할을 함께 맡을 수 있다. |
| 콜백 (Callback) | 메시지를 받거나 타이머가 울릴 때 실행할 함수다. `receive_pose()`가 자세와 수신 시각을 갱신한다. |
| 서비스 (Service) | 요청을 보내고 응답을 받는다. 회차 시작 시 `/reset`을 호출하고 새 자세를 기다린다. |

## 20 ms마다 무엇이 달라질까?

[제어 노드](../services/controller/controller.py)의 `update()`는 0.02초마다 실행되도록 설정돼 있다. 목표 주기는 `1 ÷ 0.02 = 초당 50회`다. 실제 호출 간격과 자세 수신 간격은 각각 달라질 수 있다.

```text
가정한 시각       0 ms       20 ms       40 ms       60 ms
자세 수신         A            B           ·           C
제어기가 읽은 값   A            B           B           C
값을 받은 뒤 경과  0 ms         0 ms        20 ms       0 ms
```

40 ms에 제어기는 한 번 더 실행됐지만 최신 자세는 여전히 B다. 그래서 주행 기록에는 **표본을 만든 시각**(`elapsed_seconds`)과 **마지막 자세 수신 후 경과 시간**(`pose_age_seconds`)이 따로 있다. 이 시간은 제어기가 수신한 시점을 기준으로 하며 센서의 촬영 시각을 뜻하지 않는다.

## 직접 확인하기

`01_turtlesim`에서 [실행 환경](../README.md#직접-실행)을 시작한 뒤 터미널에서 아래 명령을 실행한다. 조회만 하므로 새 주행은 시작되지 않는다.

```sh
docker compose exec controller bash -lc 'source /opt/ros/jazzy/setup.bash && ros2 node list'
docker compose exec controller bash -lc 'source /opt/ros/jazzy/setup.bash && ros2 topic list -t'
docker compose exec controller bash -lc 'source /opt/ros/jazzy/setup.bash && ros2 topic echo /turtle1/pose --once'
```

첫 번째 출력에서 두 노드 이름을 찾고, 두 번째 출력에서 속도와 자세가 다른 자료형을 쓰는지 확인한다. 마지막 출력의 `x`와 `y`는 시뮬레이터 좌표다. 지도에서는 출발 위치를 빼서 (0, 0)부터 표시한다.

**복습** · [수신 지연 시험](../tests/test_motion.py)에서 `test_observation_gap_distinguishes_scheduler_and_pose`를 찾아보자. 표본 간격이 20 ms인데 마지막 자세가 81 ms 전 값이라면, 수집 주기는 정상 범위이고 자세가 오래된 경우다.
