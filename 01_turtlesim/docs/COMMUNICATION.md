# 실행 버튼부터 주행 결과까지

[실습 안내](../README.md) · [ROS 2](ROS2.md) · **통신** · [운동학](KINEMATICS.md) · [경로 계획](NAVIGATION.md) · [판정 기준](EVALUATION.md)

**실행 요청에 성공했다면 로봇도 움직였을까?** 웹 응답은 명령이 접수됐다는 뜻이다. 이동은 로봇이 보낸 위치 변화로 확인한다.

```text
브라우저 또는 자동 검증 도구
   |  HTTP 요청 · JSON 데이터
   v
dashboard  (Nginx, 127.0.0.1:8766)
   |  경로에 따라 화면 파일을 제공하거나 controller:8080으로 전달
   v
controller (웹 요청 처리 -> 명령 대기열 -> 제어 노드)
   |                          ^
   |  속도 명령               |  자세와 실측 속도
   v                          |
turtlesim --------------------+
```

## 웹에서 주고받는 요청

HTTP는 웹에서 요청과 응답을 주고받는 규약이다. JSON은 여기서 좌표와 설정값 등을 표현하는 텍스트 형식이다.

| 요청 | 확인할 내용 |
|---|---|
| `POST /plan` | 목표에 접근할 경로를 미리 계산한다. 명령 대기열에 주행을 넣지 않는다. |
| `POST /commands/run` | 실행 조건을 검사하고 접수하면 202와 실험 번호(`experiment_id`)를 돌려준다. |
| `POST /commands/reset` | 수동 주행에 사용할 매장 배치를 보내고 출발 위치로 초기화한다. |
| `POST /commands/forward` | 수동 전진을 요청한다. 화면에서 보낸 배치와 제어기에 적용된 배치가 다르면 거절한다. |
| `POST /commands/stop` | 정지를 요청한다. 이미 끝난 회차의 결과는 유지한다. |
| `GET /state` | 현재 상태, 경로 표시용 표본, 회차별 판정과 현재 로그를 조회한다. |
| `GET /runs` | 현재 실험에서 완료된 회차의 전체 표본을 받는다. 자동 검증 도구가 이 표본으로 다시 판정한다. |

**실습** · 아래 요청은 1 m 전진 경로를 미리 본다. `X-Lab: motion`은 이 로컬 서버가 요청을 구분하기 위해 확인하는 헤더다.

```sh
curl -sS http://127.0.0.1:8766/plan \
  -H 'X-Lab: motion' -H 'Content-Type: application/json' \
  -d '{"scenario":"forward","distance":1,"linear_speed":1}'
```

고정 경로 전진은 별도 우회 계획이 없어 정상 응답이 `{}`일 수 있다. `distance`를 −1로 바꾸면 잘못된 전진 거리이므로 400으로 거절된다.

## 제어기와 시뮬레이터 사이

| 경로 | 자료형 | 주로 읽는 값 |
|---|---|---|
| `/turtle1/cmd_vel` | `geometry_msgs/msg/Twist` | `linear.x`는 전후 이동 속도, `angular.z`는 평면에서 회전하는 각속도다. `cmd_vel`은 Command Velocity를 줄인 토픽 이름이다. |
| `/turtle1/pose` | `turtlesim/msg/Pose` | `x`, `y`, `theta`는 위치와 방향이다. `linear_velocity`와 `angular_velocity`는 시뮬레이터가 보고한 속도다. |
| `/reset` | `std_srvs/srv/Empty` | 요청과 응답에 별도 데이터 필드가 없다. 응답 후 새로 수신한 자세가 출발 기준이 된다. |

수동 주행 중 방향키를 누르면 화면은 약 110 ms마다 명령을 보낸다. 마지막 명령 접수 후 350 ms가 지나면 제어기가 정지를 지시한다. 키를 놓는 순간 브라우저가 보낸 정지 요청이 유실돼도 이전 명령을 계속 수행하지 않도록 하기 위해서다.

## 어떤 시점에 무엇을 검증할까?

- **접수** · 첫 실험이 진행 중일 때 새 실행을 요청하면 409로 거절한다. 정지는 허용한다.
- **실행** · 실험 번호와 회차 번호(`iteration`)를 대조한다. 같은 명령이 여러 번 전송되므로 명령 개수만으로 이동 거리를 계산할 수 없다.
- **완료** · 완료 후 자세 수신이 끊겨도 결과는 `completed`로 유지되고 `pose_available`만 거짓으로 바뀐다. 새 주행은 수신 복구를 기다린다.

**관련 코드** · [웹 요청](../pages/controls.js) → [Nginx 전달 규칙](../services/dashboard/default.conf) → [서버와 명령 대기열](../services/controller/web_interface.py) → [제어 노드](../services/controller/controller.py)

**검증** · [웹 요청 테스트](../tests/test_web_interface.py)의 `test_accepted_is_not_completed`는 202가 반환된 직후에도 상태가 그대로인지 확인한다. [로그 테스트](../tests/test_drive_log.py)는 표준 출력과 화면에서 읽은 원문을 대조한다.
