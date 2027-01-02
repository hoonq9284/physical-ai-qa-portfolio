# Physical AI 학습 포트폴리오

로봇이 명령을 받아 움직이고 그 결과를 알려 주는 과정을 시뮬레이터로 실습한다. 각 실습에서 구성 요소가 주고받는 메시지를 추적하며, QA Engineer 관점에서 기대한 동작과 실제 움직임을 비교한다.

## 포트폴리오 구성 현황

| 실습 | 진행 상태 | 주요 학습 내용 | 자료 |
|---|---|---|---|
| [01 · 가상 서빙 로봇 (Turtlesim)](01_turtlesim/) | 완료 | ROS 2 통신, 매장 배치, 테이블 우회, 보행자 정지와 서빙 위치 검증 | [구조도와 실습 안내](01_turtlesim/README.md) · [자동 검증](01_turtlesim/README.md#자동-검증) |
| [02 · 제조 로봇 팔 (Gazebo)](02_gazebo/) | 비전 기반 Pick and Place · MoveIt 2 이송 계획 · 컨베이어 연동 | 점군에서 이동 부품의 도착 시각 추정, 파지 지연에 따른 오차, 펜스 충돌 예상 시 명령 차단 검증 | [구조도](02_gazebo/README.md) · [경로 검증](02_gazebo/README.md#경로-검증) · [컨베이어](02_gazebo/README.md#컨베이어) · [시험 기준](02_gazebo/docs/verification.md) |

각 실습의 `README.md` 상단에서 전체 구조를 보고, 통신 흐름과 실행 방법을 따라갈 수 있다.
