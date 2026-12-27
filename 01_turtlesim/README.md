# 01. 가상 서빙 로봇 주행 검증 · ROS 2와 Turtlesim

[![가상의 SW 플랫폼(웹 브라우저) 터미널에서 시작한 명령이 웹 서버와 제어 노드를 거쳐 Turtlesim 컨테이너에 도달하고, 수신한 자세로 경로를 표시하고 검증하는 구조](docs/architecture.svg)](docs/architecture.svg)

<details>
<summary>주행 제어 노드와 Turtlesim 사이 통신 아키텍처</summary>

```text
+------------------------------------------------------------------------+
|                    ROS 2 (Robot Operating System 2)                    |
|                                                                        |
|   +--------------------+                      +--------------------+   |
|   | Motion Controller  |                      |     Turtlesim      |   |
|   | /motion_controller |                      |     /turtlesim     |   |
|   +--------------------+                      +--------------------+   |
|   |                    |   /turtle1/cmd_vel   |                    |   |
|   |  Publish velocity  | -------------------> |  Receive velocity  |   |
|   |                    |                      |         |          |   |
|   |                    |                      |         v          |   |
|   |                    |                      | Move serving robot |   |
|   |                    |                      |         |          |   |
|   |                    |    /turtle1/pose     |         v          |   |
|   |  Receive pose      | <------------------- |  Publish pose      |   |
|   |         |          |                      |                    |   |
|   |         v          |                      |                    |   |
|   |  Evaluate motion   |                      |                    |   |
|   +--------------------+                      +--------------------+   |
|                                                                        |
+------------------------------------------------------------------------+

    주행 제어 노드  ------ 속도 명령 (Command Velocity) ----->  가상 서빙 로봇
    주행 제어 노드  <----- 위치와 방향 (Pose) -----------------  가상 서빙 로봇
```

</details>

[전체 실습 목차](../README.md) · [직접 실행](#직접-실행) · [자동 검증](#자동-검증) · [통신 흐름](#통신-흐름) · [학습 문서](docs/ROS2.md)

**서빙 로봇이 테이블 사이를 지나 지정한 자리에 도착하고, 사람이 지나가면 정지할까?** ROS 2 Jazzy와 Turtlesim으로 주행 명령과 실제 수신 위치를 비교한다. 1칸은 1m 거리로 가정하고, 매장과 보행자는 제어 프로그램에서 계산하며 카메라나 물리 센서는 이 시뮬레이션에서는 사용하지 않는다.

![가상 서빙 로봇 주행 검증 대시보드에서 매장 경로와 보행자 정지 거리, 회차별 결과, 주행 로그를 확인하는 화면](image.png)

*보행자 횡단 중인 4회차 화면. 3회차는 정지 반응 시간이 119.7 ms로 기준을 충족했지만, 횡단 지점까지 남은 거리가 1.479 m로 기준인 1.5 m보다 짧아 FAIL로 판정됐다.*

## 직접 실행

Docker Compose를 사용할 수 있는 환경에서 저장소 최상위 폴더를 연다. 터미널 자동 검증에는 Python 3.9 이상이 필요하다.

```sh
cd 01_turtlesim
docker compose up -d --build
```

1. [자동 주행 검증](http://127.0.0.1:8766/)에서 **매장 설정**을 연다. 가로·세로와 테이블 수를 입력한 뒤 드래그 또는 방향키로 테이블을 배치한다.
2. **서빙 주행**에서 **랜덤 주행**을 켜면 좌표를 입력하지 않아도 매 회차 접근 가능한 테이블을 자동으로 선택한다. 후보가 여러 개면 직전 테이블은 건너뛴다. 랜덤 주행을 끄고 테이블을 누르면 선택한 면 앞을 목표로 잡는다. 가운데를 누르면 출발대 쪽 면을 고른다. 빈 바닥은 직접 목적지로 지정할 수 있다.
3. **실험 실행**을 누른다. 주황색 점선은 계획 경로, 청록색 선은 수신한 좌표다. 랜덤 주행에서는 회차 시작 시 목표 좌표와 경로가 표시된다. **장애물**을 켜면 보행자가 횡단할 수 있는 경로만 후보로 쓴다.
4. 반복 실행하면 **실제 주행결과**에 완료된 회차가 한 줄씩 쌓인다. 랜덤 주행에서는 테이블 번호도 표시한다. **전체 보기**에서 회차별 수치를 비교한다. 실험이 끝나면 행을 눌러 해당 회차의 경로와 로그를 확인하고 **목록**으로 돌아온다. 상세 화면의 속도 행을 누르면 명령과 수신값을 비교할 수 있다.
5. 실험을 마친 뒤 새로고침하거나 새 탭을 열면 이전 결과는 표시되지 않는다. 전체 회차가 끝나면 **결과 저장**으로 한 파일을 내려받을 수 있다. 중간에 정지하면 완료된 회차는 화면에서만 확인한다. 주행 완료 후 자세 수신이 일시적으로 끊겨도 같은 화면에서 결과를 확인할 수 있다.

장애물을 켜면 보행자의 횡단 위치와 방향이 회차마다 달라진다. **정지 신호 지연**(기본 0 ms, 최대 4,000 ms)은 보행자가 경로에 진입한 뒤 제어기가 신호를 받기까지의 시간을 모의한다. 실제 통신 지연이나 기계식 제동을 측정하는 실험은 아니다. 보행자가 횡단할 공간이나 정지 거리가 부족한 경로는 실행 전에 안내한다.

**비교 실험**　전진 3 m, 선속도 1.5 m/s에서 지연을 0 → 150 → 1,200 ms로 바꿔 본다. 등속 주행 중 150 ms면 약 0.225 m를 더 간다(1.5 × 0.15). 반응이 200 ms 이내여도 남은 거리가 1.5 m 미만이면 실패한다. 지연이 더 길면 신호를 받기 전에 충돌할 수도 있다. 판정에는 수신한 로봇 좌표와 속도, 가상 보행자의 좌표를 사용한다.

지도 상단의 눈금 한 줄은 1 m이며 가운데 표시는 0.5 m다. 보라색 치수선은 정지한 로봇 중심과 보행자 횡단 지점 사이의 직선거리다. 로봇 아이콘의 흰 점은 중심, 화살표는 로봇이 바라보는 방향이다. 아이콘은 식별하기 쉽게 확대했으며 충돌 판정에는 중심 좌표와 별도의 크기 기준을 사용한다.

**수동 주행 검증**에서는 방향키로 주행하고 키를 놓거나 스페이스 키를 눌러 정지한다. 벽과 테이블 앞에서 보호 정지가 작동하는지 확인한다. 매장 배치를 적용하거나 수동 모드로 전환하면 출발대로 돌아간다. 제어기가 재시작되면 매장 배치를 다시 적용한 후 이동을 허용한다. 실습을 마치면 `docker compose down`으로 종료한다.

<details>
<summary>경로 계산과 주행 로그</summary>

```text
매장 배치 + 목표 지점
        |
        +--- POST /plan ---------> restaurant.py ------> 경로 미리보기
        |
        +--- POST /commands/run -> controller.py <----> navigation.py
                                        |                 경유점 추종
                                        |
                       /turtle1/cmd_vel |   ^ /turtle1/pose
                                        v   |
                                       Turtlesim

drive_log.py ---+--- 표준 출력 -----------------> Docker
                +--- raw_log ---> /state ------> 진행 중인 회차
                             +--> /runs -------> 회차 선택과 결과 저장
```

가로와 세로는 각각 4~10 m, 테이블은 최대 12개다. 각 테이블은 1 × 1 m이고 통로 폭은 최소 0.8 m다. 허용 수량은 매장 크기와 배치에 따라 달라진다. 로봇은 중심에서 각 축으로 0.2 m를 차지한다고 가정한다. 경로 계산에는 0.12 m의 여유를 더한다. 테이블 모서리 사이를 통과할 수 있는 선분으로 연결하고 다익스트라 알고리즘으로 짧은 경로를 찾는다. 서빙 시에는 테이블 면에서 0.4 m 떨어진 지점에 로봇 중심을 맞춘다.

로그 패널 왼쪽 경계선을 드래그하면 너비가 바뀐다. 모바일에서는 위쪽 손잡이로 높이를 조절한다. 손잡이를 더블클릭하거나 선택한 뒤 Enter를 누르면 기본 크기로 돌아간다.

주행 로그는 제어 노드가 표준 출력에 쓴 JSON 원문이다. **JSON 정렬**은 화면 표시만 바꾼다. `experiment_id`와 `iteration`으로 회차를 구분한다.

- `destination_selected`는 랜덤 주행에서 선택한 테이블 번호, 정차할 면, 목표 좌표와 방향을 기록한다. 재검증할 때는 테이블 배치와 정차할 면으로 목표를 다시 계산한다.
- `crossing_entered` → `stop_signal_received` → `command_sent` → `stop_confirmed` 순으로 보행자 진입, 신호 수신, 정지 명령, 두 속도가 모두 0이 된 시점을 확인한다. 신호 수신 로그에 설정 지연, 실제 대기 시간, 대기 중 변위가 남는다. 정지 반응 시간은 보행자 진입부터 실제 정지 확인까지다.
- `collision`에는 충돌 시 두 중심 좌표와 거리, 신호 수신 여부가 남는다. 신호보다 충돌이 먼저면 신호 수신 이벤트 없이 종료된다.
- `connection_lost`는 ROS 2 연결이 끊겼거나 0.5초 넘게 자세를 받지 못해 주행을 중단했음을 뜻한다. 연결이 복구되어도 자동으로 재출발하지 않는다. 중단 전에 완료한 회차만 집계한다.
- `observation_gap`과 `observation_resumed`는 관측 공백의 시작과 해소를 기록한다. 표본 간격과 마지막 자세 수신 후 경과 시간을 비교한다. 재출발을 확인하고 보행자가 사라진 뒤의 공백은 완료된 정지 시험에 소급하지 않는다. 전체 주행은 공백이 있으면 보류하며 확인된 실패가 우선한다.

```sh
docker compose logs --follow --no-color --no-log-prefix controller
```

</details>

## 자동 검증

```sh
./tests/run.sh
./automation/run.sh
./automation/run.sh --live --scenario delivery --random-table --repetitions 3
./automation/run.sh --live --scenario delivery --target-x 4 --target-y 3 --obstacle
./automation/run.sh --live --scenario delivery --repetitions 3 --output serving.json
./automation/run.sh --recording serving.json
```

처음 두 명령은 Docker 없이 실행된다. `--live`는 시뮬레이터를 사용한다. `--layout`으로 `{"width":8,"height":6,"tables":[{"x":2,"y":0}]}` 형식의 JSON 파일 경로를 지정할 수 있다.

| 시험 | 검사 기준 |
|---|---|
| 서빙 주행 | 120초 미만에 도착, 위치 오차 ≤ 0.15 m, 방향 오차 ≤ 3°, 마지막 0.4초 정차 |
| 벽·테이블 | 매장 내 연속된 두 위치를 잇는 선분마다 충돌 확인. 충돌이나 보호 정지로 끝난 자동 주행은 실패 |
| 보행자 횡단 | 정지 시 로봇 중심과 횡단 지점의 직선거리 ≥ 1.5 m, 반응 ≤ 200 ms, 정지 유지 ≥ 0.5초, 횡단 후 재출발 |
| 보행자 충돌 | 움직이는 보행자와 로봇의 중심 간 거리가 0.30 m 이하면 즉시 주행 종료 및 FAIL |
| 선속도·각속도 | 같은 이동·회전 명령이 80 ms 이상 유지되면 Turtlesim이 보낸 속도 크기를 설정값과 비교한다. 정속 구간에서 한 표본이라도 ±2%를 벗어나거나 회전 방향이 반대면 FAIL |
| 동작 시험 | 전진·후진·좌우 회전·복합·곡선·정지 유지의 시점별 위치와 방향 비교. 정지 유지 시험은 1초간 수신한 선속도와 각속도도 모두 0이어야 함 |
| 관측 공백 | 매장 주행 중 표본 간격 또는 자세 수신 경과 시간이 80 ms를 넘으면 무충돌 판정 보류 |

<details>
<summary>동작 시험과 결과 읽기</summary>

전진·회전·곡선 등 동작 시험은 지정한 시간 동안 속도 명령을 보낸다. 명령 전환과 자세 수신 시점에 따라 같은 조건에서도 오차가 달라질 수 있다. 실패한 회차는 그대로 집계한다.

예를 들어 각속도 90°/s의 허용 범위는 88.2~91.8°/s다. Turtlesim이 `/turtle1/pose`에 보낸 각속도를 라디안/초에서 도/초로 변환한다. 서빙 중 목표에 접근하며 감속할 때는 속도 상한만 검사한다. 회전이 없는 서빙 경로는 각속도를 평가하지 않는다. 짧은 서빙에서 정속 구간이 없으면 명령과 실측의 최고 속도를 상한과 비교한다. 속도 수신값이 누락되거나 고정 속도 동작 시험에서 정속 표본이 없으면 판정을 보류한다. 이 기준은 시뮬레이션용으로 정했다.

```sh
./automation/run.sh --live --scenario route --distance 3 --target-y -2
./automation/run.sh --live --scenario forward --distance 3 --linear-speed 1.5 --obstacle --stop-signal-delay-milliseconds 1200
./automation/run.sh --live --scenario left --angular-speed 90
./automation/run.sh --live --scenario arc --linear-speed 1 --angular-speed 45
```

`delivery`는 서빙 주행이다. `route`는 X축을 따라 이동한 뒤 Y축으로 방향을 바꾼다. `forward`와 `backward`는 X축, `left`와 `right`는 제자리 회전, `arc`는 원호, `stop`은 1초 정지를 시험한다. 터미널에서 동작 시험의 매장을 지정하려면 `--layout`을 사용한다.

회차별 최대 오차의 평균, 표준편차, 최댓값과 95백분위를 확인할 수 있다. 신호 지연을 1,200 ms로 설정한 전진 예시로 정지 실패를 검출할 수 있다. 종료 코드는 통과 0, 실패 1, 판정 보류 2, 도구 오류(잘못된 입력·기록, 연결 실패 등) 3이다. 여러 회차에 실패와 보류가 섞여 있으면 실패를 우선한다. `--live --save`는 기본 서빙 주행이 통과했을 때만 예시 파일을 교체한다.

</details>

## 통신 흐름

웹 요청은 Nginx를 거쳐 명령 대기열에 들어간다. 주행 제어 노드가 속도 명령(`/turtle1/cmd_vel`)을 발행하면 Turtlesim이 움직이고, 자세(`/turtle1/pose`)를 별도로 발행한다. **명령 접수**는 웹 응답으로, **실제 이동**은 수신한 좌표로 확인한다.

<details>
<summary>웹 요청 · 전진 명령과 상태 조회</summary>

```text
Browser                     dashboard             controller
pages/controls.js           Nginx                 web_interface.py
      |                        |                         |
      | POST /commands/forward |                         |
      |----------------------->|------------------------>|
      |                        |                         |---> queue
      |<-----------------------|<------------------------|
      | 202 Accepted           |                         |
      |                        |                         |
      | GET /state             |                         |
      |----------------------->|------------------------>|
      |<-----------------------|<------------------------|
      | 200 OK + JSON          |                         |
      v
pages/trajectory.js
```

</details>

<details>
<summary>자동 검증 · 새 주행과 저장 파일 비교</summary>

`GET /state`로 진행 상황을 확인한다. 완료 화면에는 경로를 간추린 표본과 판정에 쓰인 지점의 측정값을 표시한다. 완료 후 `GET /runs`로 전체 기록을 받는다. 각 회차의 표본으로 재계산한 결과를 저장된 판정과 대조한다.

```text
automation/run.sh  ---->  check.py
                            |
          +-----------------+-------------------+
          | --live                              | default
          v                                     v
   POST /commands/run                     fixtures/run.json
   GET  /state                                  |
          |                                     |
          +----------> samples + report <-------+
                          |         |
                  samples |         | report
                          v         |
                  evaluation.py     |
                          |         |
                          v         v
                    reports_agree()
                          |
                          v
                 PASS / FAIL / INCOMPLETE
```

</details>

<details>
<summary>폴더와 파일별 역할</summary>

| 위치 | 주요 파일 |
|---|---|
| [실행 환경](docker-compose.yml) | `docker-compose.yml`로 컨테이너 3개를 연결한다. `.dockerignore`가 빌드 대상을 제한하고 `services/robot.Dockerfile`이 제어 프로그램과 시뮬레이터를 준비한다. |
| [docs/](docs/) | 구조도와 [ROS 2](docs/ROS2.md) · [통신](docs/COMMUNICATION.md) · [운동학](docs/KINEMATICS.md) · [경로 계획](docs/NAVIGATION.md) · [판정 기준](docs/EVALUATION.md) 학습 문서 |
| [pages/](pages/) | `index.html`, `style.css`가 화면을 구성한다. `app.js`가 실행 조건을 읽고 `controls.js`가 주행 명령을 전송한다. `restaurant.js`는 매장 배치, `trajectory.js`는 경로와 판정, `drive-log.js`는 로그 원문을 표시한다. `scenarios.json`은 화면과 제어기가 함께 읽는 실행 조건이다. |
| [services/dashboard/](services/dashboard/) | `Dockerfile`로 웹 서버를 만들고 `default.conf`에서 제어 노드로 보낼 요청을 구분한다. |
| [services/controller/](services/controller/) | `web_interface.py`가 명령을 접수하고 `motion.py`가 동작과 속도를 정한다. `navigation.py`는 경유점을 추종하고 `crossing.py`는 횡단 가능한 서빙 경로와 보행자 위치를 계산한다. `controller.py`가 ROS 2 통신과 반복 주행을 담당한다. `drive_log.py`는 같은 이벤트를 표준 출력과 회차 기록에 남긴다. |
| [automation/](automation/) | `run.sh`가 `check.py`를 실행한다. `restaurant.py`가 매장 경로와 충돌을 검사하고 `scenarios.py`는 입력을 검사한다. `evaluation.py`는 오차와 통계를 계산한다. `fixtures/run.json`은 기본 서빙 주행 예시다. |
| [tests/](tests/) | `run.sh`로 `test_restaurant.py`의 매장·경로 검사, `test_motion.py`의 주행·판정·종료 코드 검사, `test_controller.py`의 정지·초기화 검사, `test_web_interface.py`의 요청·응답 테스트, `test_drive_log.py`의 이벤트 정합성 테스트를 실행한다. |

</details>

환경 구성과 코드 작성에 인공지능 도구를 사용했다. 측정값은 2차원 시뮬레이터에서 얻었다.
