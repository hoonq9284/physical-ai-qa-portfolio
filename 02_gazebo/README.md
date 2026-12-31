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
                 cycle.py + plan.py              panel.py + cli.py
                          |                         |
                          |                         +--> execution_log.py
                          v
                    workcell.py  -------> assessment.py
                      |       ^
     joint_trajectory |       | /joint_states
                      v       |
                   ros2_control
                      |       ^
                      v       |
                 Gazebo Harmonic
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
./automation/run.sh --transfer-seconds 1.0 --mass-grams 200 --friction-coefficient 1.0
./automation/run.sh --pick-x 520 --pick-y 220 --place-x 490 --place-y -220
./automation/run.sh --grip-width 40   # 부품 폭과 동일한 목표로 접촉 근거 부족 재현
./automation/run.sh --grip-width 50   # 파지 실패 재현, 종료 코드 1
./tests/run.sh                        # 로봇을 움직이지 않는 단위 테스트
docker compose logs -f simulator     # 단계별 측정값 및 결과 원문
```

이미지를 빌드한 뒤에는 시뮬레이터를 띄우지 않고도 `./tests/run.sh`로 단위 테스트를 실행할 수 있다.

종료 코드 0은 전체 통과, 1은 실패 발생, 2는 판정 미완료 또는 요청 오류다. 터미널을 닫아도 이미 수락한 회차는 서버에서 실행된다. 실습을 종료하려면 `docker compose --profile display down`을 실행한다.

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
| [실행 로그](services/execution_log.py) | 단계별 측정 원문과 회차별 필터 |
| [동작 계획](automation/plan.py) · [실행 순서](automation/cycle.py) | 수직 파지 역기구학 및 관절 궤적 실행 |
| [물리 상태 관측](automation/workcell.py) · [판정](automation/assessment.py) | 부품·손가락 좌표 수집, 실제 상승과 위치 오차 검증 |

[제조사 로봇 모델](https://github.com/UniversalRobots/Universal_Robots_ROS2_Description)과 [Gazebo 연동 플러그인](https://control.ros.org/jazzy/doc/gz_ros2_control/doc/index.html)을 사용한다. 지정한 작업 구역과 방향에서만 시험한다. 그리퍼는 위치 제어 방식이며 파지력을 측정하지 않는다. 실물 로봇 제어용으로 사용할 수 없다.

**향후 계획** · 영상 기반 파지 목표 연동, MoveIt 2 경로 계획과 충돌 회피, 컨베이어 연동 및 장시간 안정성 시험.
