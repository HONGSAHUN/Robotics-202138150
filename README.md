# Robotics-202138150

**로봇 자율주행: 고수준 판단 및 저수준 제어** 실습 및 프로젝트 제출 레포입니다.

- 과정: 가천대학교 AI 부트캠프 (2026.11.14 ~ 2026.12.13)
- 이름: 홍사훈 (GitHub: HONGSAHUN)

## 폴더 규칙

- 실습은 수업 날짜(`YYMMDD`) 폴더에 정리했습니다. 각 폴더의 `README.md`가 그날의 기술문서입니다.
- 프로젝트는 `ProjectNN` 폴더에 정리했습니다.

## 실습 목록

| 폴더 | 날짜 | 주제 | 주요 내용 |
|---|---|---|---|
| [261114](./261114) | 11/14 (토) | Arduino GPIO | Tinkercad에서 LED 점멸 회로와 코드 작성 |
| [261115](./261115) | 11/15 (일) | 입력과 PWM, 서보 | 버튼 토글, 가변저항 밝기 조절, ESP32 서보 각도 제어 |
| [261121](./261121) | 11/21 (토) | 센서 테스트, ROS2 기초 | IMU(I²C), LiDAR(UART), 모터 테스트, `1_pubsub` talker / listener |
| [261122](./261122) | 11/22 (일) | ROS2 토픽과 서비스 | W/A/S/D 좌표 이동 노드 3개와 launch, 커스텀 msg / srv (`2_srvmsg`) |
| [261128](./261128) | 11/28 (토) | LiDAR 장애물 회피 | Gazebo, RViz, `3_lidar` 기본 회피 → yaw 상태머신 → 갇힘 복구 |
| [261129](./261129) | 11/29 (일) | TF와 SLAM | Static / Dynamic TF, LiDAR Mapper, SLAM Toolbox, TF 트리 |

## 프로젝트

| 폴더 | 주제 | 주요 내용 |
|---|---|---|
| [Project01](./Project01) | LiDAR 기반 장애물 회피 주행 | ESP32와 2D LiDAR로 FORWARD / TURN / BACKUP 상태머신 주행 |

## 공통 개발 환경

- 임베디드 실습 (261114 ~ 261121, Project01): Arduino IDE, Tinkercad, ESP32
- ROS2 실습 (261121 ~): Ubuntu 24.04, ROS2 Jazzy, Gazebo (gz sim), RViz2
- 수업 환경 `ROS_DOMAIN_ID=9`

ROS2 패키지는 해당 폴더의 패키지를 `colcon_ws/src/`에 넣고 빌드합니다. 폴더별 의존성과 실행 방법은 각 `README.md`에 있습니다.

```bash
cd ~/robot_navigation/colcon_ws
colcon build
source install/setup.bash
```

