# Gazebo 제조 작업대 · Pick and Place

```text
   Browser (noVNC)                    Terminal
   +-------------------+              +-------------------+
   | panel.py          |              | automation/run.sh |
   | manual.py         |              | cli.py            |
   +---------+---------+              +---------+---------+
             | /workcell/manual                 | /workcell/start
             | /workcell/start                  |
             +------------------+---------------+
                                v
                    runner.py ----------------> /workcell/events
                          |                            |
                          v                            v
     vision.py ---> cycle.py + plan.py           panel.py + cli.py
         ^                |                         |
         |                |                         +--> execution_log.py
   point_cloud.py         v
         |          workcell.py  ----------> assessment.py
         |                  |        ^
    depth/points            |        | /joint_states
         | joint_trajectory |        |
         |                  v        |
         |               ros2_control
         |                  |        ^
         |                  v        |
         +------------ Gazebo Harmonic
                      |
                      +<-- create / remove <--- rotation_capture.py <-- rotation_view.py
                      +<-- set_pose_vector -------------+                    |
                      |                                 |                    ^
                      +--> pose/info + depth/points --->+--> rotation.py ----+
                      |
                      +--> /workcell/depth/points --> point_cloud.py --> cloud_view.py
                      |                                      |               |
                      |                                      |               +--> cloud_filters.py
                      |                                      +---------------> clustering.py
                      |
                      +--> /world/workcell/dynamic_pose/info --> workcell.py
                      |                   |
                      |                   +--> depth_reference.py <--- /workcell/camera_info
                      |                                |
                      |                                +----------+
                      |                                           v
                      +--> /workcell/depth --> ros_gz_bridge --> depth.py
                                                                    |
                                                                    v
                                                          depth_verification.py

   path_view.py -----> path_check.py --------> MoveIt 2 PlanningScene
       |                      ^                         ^
       | /workcell/start      |                  arm.urdf.xacro + arm.srdf
       +--> runner.py --> cycle.py --> transfer.py --> MoveIt 2 (RRTConnect)
                             |             |
                             |      JointTrajectory (201 points)
                             v             v
                         workcell.py --> ros2_control --> Gazebo

   conveyor_view.py --> /workcell/start --> runner.py --> cycle.py
                                                             |
   Gazebo -- depth/points --> vision.py ----------------> conveyor.py
      ^                                                      |
      +-- TrackController <-- track_cmd_vel -----------------+
      +-- ros2_control <----- workcell.py <--- plan.py <-----+
```

![두 번째 이송 중 부품을 든 UR5e와 첫 회차 검증 결과](docs/pick-and-place.png)

UR5e가 작업대 위의 주황색 부품을 파란 출발점에서 초록 도착점으로 옮긴다. 명령한 관절 각도와 실제 관절값을 비교하고, 부품의 위치를 별도로 읽어 파지·상승·이송·배치·복귀를 판정한다.

## 실행

Docker가 실행 중인 상태에서 이 폴더에서 시작한다.

```bash
docker compose build simulator
docker compose --profile display up -d
```

[실습 화면 열기](http://127.0.0.1:6080/vnc.html?autoconnect=1&resize=scale&quality=9) · 1920×1080 · noVNC 화질 9

1. **자동 이송 검증**에서 닫힘 목표 36mm, 반복 횟수 1회로 **이송 검증 시작**을 누른다. 각 회차의 시작 시점에 부품과 두 표시판의 위치가 설정된다.
2. 주황색 부품이 손가락 사이에서 올라오는지 지켜본다. 회차 행을 누르면 파지 폭, 이송 중 최저 상승 거리, 복귀 오차를 확인할 수 있다.
3. **닫힘 목표를 50mm**로 바꿔 실행한다. 폭 40mm 부품을 잡지 못해 파지 단계에서 실패해야 한다. 다음 실행이 수락되면 이전 결과표와 화면 로그가 비워진다.

[이송과 마찰 실습](docs/verification.md#이송과-마찰-실습) · [수동 조작](#관절-수동-조작) · [판정 기준과 실패 재현](docs/verification.md)

## 비전 기반 파지

**자동 이송 검증 → 비전 기반 파지**에서 주황색 부품의 각도를 30°로 놓고 **이송 검증 시작**을 누른다. 출발 좌표와 각도는 시험 장면을 만드는 값이다. 매 회차 새로 촬영한 윗면의 중심과 긴 변 방향으로 로봇의 목표를 계산한다.

| 실습 조건 | 확인할 동작 |
|---|---|
| 30° · 닫힘 목표 36mm | 윗면 좌표와 점 수를 보고 기준각 → 추정각 → 목표각 → 하강 후 실제 각도를 비교한다. |
| 135° · 출발 X 520, Y 220mm | 부품의 180° 대칭 때문에 약 −45°로도 같은 방향으로 잡을 수 있다. |
| 45° · 닫힘 목표 50mm | 부품 폭이 40mm라 파지 단계에서 FAIL을 기록하고 상승 전에 복귀한다. |

회차 행에서 인식·제어 오차와 파지 결과를 확인한다. 측정 영역에 마우스를 올리면 목표 설정 오차가 보인다. [측정 기준과 좌표 변환](docs/verification.md#비전-기반-파지)을 참고한다.

## 깊이 카메라

오른쪽 **깊이 카메라 → 부품 중심 자동 검증**을 열면 노란 사각형과 십자선이 윗면과 중심을 표시한다. 관측 전용 기능으로 로봇의 목표 위치나 이송 판정은 바꾸지 않는다.

- **자동 검증**　깊이 영상에서 윗면을 찾고 중심을 카메라 좌표에서 로봇 베이스 좌표로 변환한다. 표의 ‘로봇 베이스’와 ‘Gazebo 기준’을 비교해 3차원 오차가 2mm 이하면 PASS, 초과하면 FAIL이다. 가림이나 기준 좌표 누락 등으로 신뢰할 수 없으면 판정을 보류한다. [계산식과 검증 범위](docs/verification.md#깊이-영상의-부품-중심-검증)
- **두 지점 수동 측정**　파란 작업대와 청록색 부품 윗면을 차례로 클릭한다. 첫 클릭으로 영상 한 장을 고정하며 로봇은 계속 움직인다. 깊이 차이를 설계 높이 60mm와 비교하고 **다시 측정**을 누르면 실시간 영상으로 돌아간다.

## 포인트 클라우드

**포인트 클라우드** 탭을 열면 왼쪽에 Gazebo가 발행하는 실제 3차원 점이 표시된다. 왼쪽 버튼으로 드래그하면 회전하고 오른쪽 버튼으로 드래그하면 화면이 이동한다. 휠로 확대·축소한다. 카메라의 설치 위치와 로봇 동작은 바뀌지 않는다.

1. **전체**에서 유효한 점과 무효한 칸의 합이 320 × 240 = 76,800인지 확인한다.
2. **부품만**에서 노란색 윗면과 주황색 옆면을 비교한다. 점이 없는 곳은 카메라가 관측하지 못한 영역이다. 회전해도 뒷면이나 바닥면에 점이 새로 생기지 않는다.
3. **윗면만 → 위에서 보기**로 윗면의 점을 확인한다. **시점 초기화**로 원래 각도와 배율로 돌아간다.

**부품만**과 **윗면만**은 주황색 이송 부품 한 개를 대상으로 한다. [깊이 카메라의 윗면 검출 기준](docs/verification.md#깊이-영상의-부품-중심-검증)과 베이스 기준 높이를 활용한다. 높이 0 ± 2mm는 작업대, 62mm를 넘는 점은 로봇 팔로 추정한다. 윗면 중심 주변에서 높이 2~58mm 사이에 있는 점은 옆면으로 추정한다. 이송 중에는 들어 올린 부품도 로봇 팔 영역에 포함될 수 있다. 영역별 개수는 원본 점 기준이다.

### 객체 분리 실습

**포인트 클라우드 → 객체 분리**를 누르면 보라색 고정 부품 3개의 윗면을 위에서 본다. 같은 프레임에서 연결 거리를 바꿔 색과 번호, 묶음별 점 개수를 비교한다. **원본 보기**로 분리 전 위치를 확인하고 **전체**로 실시간 화면에 복귀한다.

| 연결 거리 | 기본 배치에서 기대하는 결과 |
|---|---|
| 5mm | 3개가 따로 보인다. |
| 20mm | 왼쪽과 가운데가 연결되어 2묶음이 된다. |
| 40mm | 가운데를 거쳐 3개가 한 묶음으로 연결된다. |

로봇 베이스 기준 X 650~760mm, Y −160~40mm, Z 28~32mm 영역만 사용한다. 두 점 사이의 3차원 거리가 설정값 이하면 연결한다. 모델 이름, 색상, 정답 개수는 분리에 사용하지 않는다. 설계상 부품 사이 틈은 12mm와 32mm이며 카메라가 측정한 가장 가까운 점 사이 거리는 픽셀 간격의 영향을 받는다. 점을 삭제하는 과정이 없으므로 모든 묶음의 점 수 합이 선택 영역의 점 수와 같아야 한다. 이 실습은 관측 전용이며 로봇이 옮기는 대상은 주황색 부품이다.

### 점군 필터 실습

**부품만**을 선택하고 다음 필터 중 하나를 누르면 현재 점군 한 장이 고정된다. 필터를 바꿀 때마다 선택 영역의 원본에서 다시 계산한다. **원본 보기**와 **결과 보기**를 번갈아 누르면 같은 시점과 각도에서 비교할 수 있다. **실시간**을 누르거나 탭을 닫으면 고정한 점군을 버린다. 로봇과 시뮬레이션은 계속 움직인다.

| 필터 | 조작 | 확인할 내용 |
|---|---|---|
| 높이 범위 | 부품만 → 58~62mm | 베이스 기준 Z가 두 경계를 포함한 범위에 드는 점만 남는다. |
| 복셀 격자 | 부품만 → 5, 10, 20mm | 한 칸의 점들을 평균 위치 하나로 대체한다. 색상은 칸 안에서 가장 많은 영역으로 정한다. |
| 고립점 제거 | 윗면만 → 위에서 보기 → 반경 3, 4mm | 자신을 제외한 이웃이 반경 안에 3개 미만인 점을 제거한다. 정상 모서리도 사라질 수 있다. |

영역별 개수는 필터 전 원본이고, 화살표 오른쪽 수치는 필터 적용 후 남은 점 수다. 선택 영역 안에서만 이웃을 계산하므로 같은 반경도 영역에 따라 결과가 달라진다.

## 회전 검증

**회전 검증 → 적용 및 측정**에서 보라색 부품 A·B·C의 회전각(0~360°), 길이(30~100mm), 폭(15~80mm), 높이(10~50mm)를 각각 지정한다. 폭은 길이 이하여야 한다. 치수를 바꾸면 입력한 크기의 시각·충돌 형상을 가진 임시 Gazebo 모델을 사용한다. 부품이 회전해도 겹치지 않게 가장 긴 대각선에 10mm 여유를 둔다. 최소 중심 간격은 84mm다.

**기본값 복원**은 입력과 실제 시편을 60 × 40 × 30mm, 0°로 되돌린다. 탭을 나가면 임시 모델을 제거하고 원래 배치를 복원하며 입력값은 다시 적용할 수 있다. 주황색 이송 부품과 로봇에는 명령을 보내지 않는다.

1. 기본 각도 0°·45°·90°로 측정한다. 위의 주황색 상자는 로봇 X·Y축 기준 범위다. 아래의 청록색 상자는 같은 점을 감싸는 최소 면적 직사각형이다. 부품 B에서 두 상자의 차이를 비교한다.
2. 흰 십자선은 회전 경계 상자의 중심이다. 오른쪽 표에 중심 X·Y와 윗면 높이 Z를 mm로 표시한다. 카메라의 픽셀 간격과 가장자리 관측 때문에 길이와 폭이 설계값 60 × 40mm와 다를 수 있다.
3. **각도 판정**은 긴 변의 추정 방향과 Gazebo 자세의 차이가 3° 이하면 PASS다. 직사각형 윗면은 앞뒤를 구별할 수 없어 0°와 180°를 같은 방향으로 본다. 정사각형 또는 두 변의 측정 차이가 2.5mm 미만이면 방향만 보류한다. 치수와 중심은 비교용 측정값이다.
4. B를 80 × 50 × 40mm로 바꿔 측정한다. B의 중심 Z가 40mm 부근으로 올라가는지 확인한다. 중심 간격이 자동 조정되면 B·C의 Y좌표도 바뀐다.

**작은 부품의 해상도 영향**　3°를 초과한 각도 오차는 실측 긴 변의 양 끝이 반대 방향으로 한 픽셀씩 어긋날 때의 각도와 비교한다. 이 실습에서 보류 구간의 상한은 `atan2(2 × 윗면의 픽셀 간격, 관측 길이)`를 도로 환산한 값이다. 오차가 3°를 넘고 이 상한 이하면 추정값과 오차를 표시하고 판정을 보류한다. 두 기준을 모두 초과하면 FAIL이다. 판정에 마우스를 올리면 개별 기준이 표시된다. 이 구간은 측정 불확실성을 설명하기 위한 경험적 기준이다.

설정 반영은 `/world/workcell/pose/info`에서 확인한다. 그 뒤 0.3초 이상 지난 카메라 프레임에서 부품별 설정 높이 ±2mm 범위를 선택하고 5mm 연결 거리로 분리한다. 3개가 분리되지 않거나 점 수와 위치가 부품에 대응하지 않으면 판정을 보류한다. 설정을 바꾼 뒤에는 다시 적용해 측정한다.

## 경로 검증

![펜스 위로 손가락은 지나가지만 주황색 부품이 겹치는 이송 경로](docs/path-check.png)

**경로 검증**에서 펜스 높이를 190mm로 설정하고 **기본 경로**의 진행률을 0% → 50% → 100%로 바꾼다. 같은 자세에서 **로봇만** 검사할 때와 **부품 포함** 결과를 비교한다. 위쪽 그림은 높이 비교용 개념도다. 아래 두 줄의 빨간 구간은 MoveIt 2가 충돌을 검출한 자세다.

| 펜스 높이 | 기본 경로 | 30mm 상승 | 60mm 상승 |
|---|---|---|---|
| 150mm | 통과 | 통과 | 통과 |
| 190mm | 부품 충돌 | 통과 | 통과 |
| 220mm | 로봇도 충돌 | 부품 충돌 | 통과 |
| 300mm | 로봇도 충돌 | 로봇도 충돌 | 로봇도 충돌 |

**Gazebo 자동 계획 및 이송**을 누르면 카메라로 파지 위치를 다시 측정하고, 펜스 위로 10mm 여유를 두어 접근부터 복귀까지 검사한다. 위 표는 이송 구간의 미리보기다. 실행기는 미리보기에서 선택한 행과 관계없이 세 높이 중 통과한 가장 낮은 후보를 사용한다.

![높이 220mm의 노란 펜스와 60mm 높인 이송 경로를 실행하는 로봇](docs/fence-transfer.png)

1. **220mm**에서 실행하면 +60mm 경로로 노란 펜스를 넘는다. 종료 후 펜스 위에서 관측한 부품의 높이 차이와 배치 오차를 확인한다.
2. **300mm**에서는 세 후보 모두 제외된다. 이송 상태가 `BLOCKED`이고 관절 명령이 0건이면 차단 테스트는 통과다.
3. **240mm**에서는 +60mm가 미리보기를 통과하지만, 10mm 여유를 포함한 실행 검사에서 차단된다. [계획과 실행의 검증 범위](docs/verification.md#이송-경로-충돌-검사)

## 컨베이어

![벨트 위의 이동 부품을 들어 올린 UR5e와 카메라 추정 속력, 파지 중심 오차](docs/conveyor.png)

**컨베이어**에서 아래 시험 번호를 누르면 벨트 속력 15mm/s와 지연·보상 값이 입력된다. 예상 접촉 위치를 확인하고 **이동 부품 이송 시작**을 누른다. 주황색 부품이 X 680mm에서 청록색 파지선 X 515mm를 향해 움직인다. 깊이 카메라가 촬영한 여러 장의 점군으로 도착 시각을 예측한다.

**파지 지연**은 요청 후 닫힘 명령을 보내기까지 더 기다리는 시간이다. **지연 보상**은 그만큼 요청을 앞당기는 설정이다. 설정상 시간 차이 = 파지 지연 − 지연 보상.

| 시험 | 파지 지연 | 지연 보상 | 설정만 고려한 접촉 위치 |
|---|---:|---:|---|
| TC-005 · 보상 없음 | 500ms | 0ms | 파지선을 7.5mm 지난 지점 |
| TC-006 · 일치 | 500ms | 500ms | 파지선 위 |
| TC-007 · 보상 부족 | 500ms | 200ms | 파지선을 4.5mm 지난 지점 |
| TC-008 · 과보상 | 200ms | 500ms | 파지선에 도달하기 4.5mm 전 |

**접촉 추정 시점 X**를 파지선 X 515mm와 비교한다. 작은 값이면 파지선을 지났고 큰 값이면 도달 전이다. 손가락 간격으로 접촉 시점을 추정하므로 [실측 오차와 이송 판정](docs/verification.md#컨베이어-이동-부품-파지)을 함께 확인한다. 반복 실행은 첫 실패나 미완료에서 멈춘다.

## 실행 로그

화면 하단에는 실행기가 Docker 로그에도 출력하는 `/workcell/events` JSON 원문이 표시된다. `start`는 실행 조건, `measurement`는 단계별 실측값, `result`는 회차별 판정, `end`는 실행 종료를 나타낸다. 주기적인 연결 상태(`state`)는 제외한다.

- **결과표 행**을 누르면 해당 회차만 보인다. **전체 회차**를 누르면 이번 실행의 모든 로그로 돌아간다.
- **JSON 정렬**은 들여쓰기를 전환한다. **자동 스크롤**을 끄면 새 로그를 받으면서 이전 내용을 읽을 수 있다.
- 경계선을 위아래로 드래그해 높이를 바꾼다. **전체 화면**에서 **화면 복원**이나 `Esc`로 돌아온다.

화면에서 수신한 로그는 파일에 저장하지 않는다. 화면을 열기 전의 기록은 아래 Docker 로그 명령으로 확인한다.

## 터미널 자동 검증

화면이 필요 없으면 `docker compose up -d simulator`로 시작한다. 화면과 터미널은 동일한 실행기를 사용하며 동시 요청은 거절된다.

```bash
./automation/run.sh --repeats 3
./automation/run.sh --vision-guided --part-angle 30 --repeats 2
./automation/run.sh --vision-guided --part-angle 30 --fence-height 220
./automation/run.sh --vision-guided --part-angle 30 --fence-height 300  # 차단 시 종료 코드 3
./automation/run.sh --conveyor-speed 15 --pick-x 515 --pick-y 150
./automation/run.sh --conveyor-speed 15 --pick-x 515 --pick-y 150 --grip-delay-ms 500
./automation/run.sh --conveyor-speed 15 --pick-x 515 --pick-y 150 --grip-delay-ms 500 --grip-compensation-ms 500
./automation/run.sh --vision-guided --part-angle 135 --pick-x 520 --pick-y 220
./automation/run.sh --transfer-seconds 1.0 --mass-grams 200 --friction-coefficient 1.0
./automation/run.sh --pick-x 520 --pick-y 220 --place-x 490 --place-y -220
./automation/run.sh --grip-width 40   # 부품 폭과 동일한 목표로 접촉 근거 부족 재현
./automation/run.sh --grip-width 50   # 파지 실패 재현, 종료 코드 1
./tests/run.sh                        # 로봇을 움직이지 않는 단위 테스트
docker compose logs -f simulator     # 단계별 측정값 및 결과 원문
```

이미지를 빌드한 뒤에는 시뮬레이터를 띄우지 않고도 `./tests/run.sh`로 단위 테스트를 실행할 수 있다.

종료 코드 0은 전체 통과, 1은 실패 발생, 2는 판정 미완료 또는 요청 오류, 3은 후보 경로 충돌로 인한 차단이다. 터미널을 닫아도 이미 수락한 회차는 서버에서 실행된다. 실습을 종료하려면 `docker compose --profile display down`을 실행한다.

## 관절 수동 조작

자동 시험이 끝나면 **관절 수동 조작** 탭에서 베이스를 30°, 그리퍼 폭을 40mm로 지정한다. **이동 실행** 후 실제값을 확인하고 **초기 자세 복귀**를 누른다. 원본 메시지의 단위는 라디안과 미터다.

```bash
docker compose exec simulator /ros_entrypoint.sh ros2 topic echo /joint_states --once
```

<details>
<summary>관절 수동 조작 화면</summary>

![관절 목표와 실제값](docs/manual-control.png)
</details>

## 구성과 범위

| 구성 | 역할 |
|---|---|
| [작업대](models/workcell.sdf.xacro) · [팔과 그리퍼](models/arm.urdf.xacro) | 작업대와 자유 물체, UR5e, 평행 그리퍼 모델 |
| [시뮬레이터](services/simulator.sh) · [제어기](config/controllers.yaml) | 물리 계산과 관절 제어, 상태 발행 |
| [화면](services/panel.py) · [실행기](services/runner.py) | 수동·자동 명령 분리와 회차별 결과 표시 |
| [깊이 카메라](services/depth.py) · [기준 좌표](services/depth_reference.py) · [중심 검증](automation/depth_verification.py) | 깊이 영상과 부품 위치를 같은 시각에 비교 |
| [점 데이터](services/point_cloud.py) · [3차원 화면](services/cloud_view.py) · [점군 필터](services/cloud_filters.py) | Gazebo 점 배열 해석, 영역 구분, 회전·확대 |
| [객체 분리](services/clustering.py) · [검증 코드](tests/test_clustering.py) | 검사 구역 선택, 거리 기반 묶음 계산, 경계값과 점 수 보존 확인 |
| [회전 화면](services/rotation_view.py) · [시편 배치와 수신](services/rotation_capture.py) · [회전 측정](automation/rotation.py) · [검증 코드](tests/test_rotation.py) | 두 경계 상자, 윗면 중심, 긴 변 방향과 각도 오차 비교 |
| [실행 로그](services/execution_log.py) | 단계별 측정 원문과 회차별 필터 |
| [경로 화면](services/path_view.py) · [충돌 검사](automation/path_check.py) · [검증 코드](tests/test_path_check.py) | MoveIt 2에서 파지한 부품의 등록 유무와 이송 높이에 따른 충돌 비교 |
| [펜스 이송](automation/transfer.py) · [MoveIt 2 연동](services/planning_context/context.cpp) · [검증 코드](tests/test_transfer.py) | 실행 후보 선택, 이송 경로 계획, 제어기 명령 차단과 실제 통과 높이 검증 |
| [컨베이어 화면](services/conveyor_view.py) · [벨트 모델](models/conveyor.sdf.xacro) · [파지 제어](automation/conveyor.py) · [검증 코드](tests/test_conveyor.py) | 이동 부품의 속력과 도착 시각 추정, 지연 보상에 따른 파지 중심 오차와 이송 검증 |
| [동작 계획](automation/plan.py) · [실행 순서](automation/cycle.py) | 수직 파지 역기구학 및 관절 궤적 실행 |
| [비전 기반 파지](automation/vision.py) · [검증 코드](tests/test_vision.py) | 윗면 점군에서 파지 목표 계산, 인식·목표 설정·제어 오차 판정 |
| [물리 상태 관측](automation/workcell.py) · [판정](automation/assessment.py) | 부품·손가락 좌표 수집, 실제 상승과 위치 오차 검증 |

[제조사 로봇 모델](https://github.com/UniversalRobots/Universal_Robots_ROS2_Description)과 [Gazebo 연동 플러그인](https://control.ros.org/jazzy/doc/gz_ros2_control/doc/index.html)을 사용한다. 지정한 작업 구역과 방향에서만 시험한다. 그리퍼는 위치 제어 방식이며 파지력을 측정하지 않는다. 실물 로봇 제어용으로 사용할 수 없다.

**향후 계획** · 장시간 안정성 시험.
