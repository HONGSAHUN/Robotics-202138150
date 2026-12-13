# 최종 프로젝트 - 실제 로봇 하드웨어 자율주행

로봇 자율주행 : 고수준 판단 및 저수준 제어 - 최종 프로젝트

Gazebo 시뮬레이션에서 완성한 자율주행 파이프라인(SLAM, AMCL, Nav2, Behavior Tree)을 직접 조립한 PCB 로봇에 옮깁니다. 시뮬레이션에서는 Gazebo가 대신 만들어 주던 `/scan`, `/odom`, TF를 실제 로봇에서는 ESP32(MCU)와 PC가 나눠서 만듭니다.

> 최종 시연 영상 : [`docs/videos/final_project.mp4`](docs/videos/final_project.mp4) (공용 로봇으로 팀원이 진행한 Goal Pose 주행, 강사님 허락을 받아 사용, 무음)
>
> 발표 자료 : [`docs/final.pdf`](docs/final.pdf)

https://github.com/user-attachments/assets/187070fd-7049-4914-b700-9a6fe7ce5ff7

<br>

---

<br>

## 1. 실행 방법

### 1.1 실행 환경
- Ubuntu 24.04 + ROS 2 Jazzy
- ESP-IDF v5.5.5 + `micro_ros_espidf_component` (^24.0.0)
- 수업 환경 `ROS_DOMAIN_ID=9` (펌웨어 `main.cpp`의 `ROS_DOMAIN_ID`와 같아야 합니다)

### 1.2 파일 배치 (git clone 이후)
`.rviz`, `nav_to.xml`, 지도 파일은 패키지에 설치하지 않고, 코드에서 `~/robot_navigation/colcon_ws/` 아래의 정해진 경로로 읽습니다. 아래 `cp` 명령으로 그 위치에 둡니다.

```bash
git clone https://github.com/HONGSAHUN/Robotics-202138150.git
cd Robotics-202138150/Final_Project/robot_navigation

mkdir -p ~/robot_navigation/colcon_ws/{src,behavior_trees,map,rviz} ~/robot_navigation/scripts
cp -r colcon_ws/src/final_project ~/robot_navigation/colcon_ws/src/
cp colcon_ws/behavior_trees/nav_to.xml ~/robot_navigation/colcon_ws/behavior_trees/
cp colcon_ws/map/* ~/robot_navigation/colcon_ws/map/
cp colcon_ws/rviz/final_config.rviz ~/robot_navigation/colcon_ws/rviz/
cp -r firmware ~/robot_navigation/
cp scripts/* ~/robot_navigation/scripts/
```

| 파일 | 읽는 곳 | 코드 위치 |
|---|---|---|
| `behavior_trees/nav_to.xml` | `bt_navigator` | `nav2_params.yaml`의 `default_nav_to_pose_bt_xml` |
| `map/final_map.yaml` | `map_server` | `full_navigation`, `nav_bringup_final`의 `map` 기본값 |
| `rviz/final_config.rviz` | `rviz2 -d` | `full_navigation`의 `rviz_config` 기본값 |

### 1.3 빌드

```bash
cd ~/robot_navigation/colcon_ws
colcon build --packages-select final_project
source install/setup.bash
```

### 1.4 펌웨어 빌드와 Flash (ESP32)

```bash
idfsh
cd ~/robot_navigation/firmware/esp32
idf.py menuconfig    # WiFi SSID, 비밀번호, Agent IP 입력 (저장소에는 빈 값으로 올림)
idf.py build
idf.py -p /dev/ttyUSB0 flash monitor
```

**통신 방식** : WiFi UDP와 USB 시리얼 중 하나로 빌드합니다. 실제 로봇 시험은 USB 시리얼로 했습니다 (WiFi에서 `/scan`이 끊긴 이유는 8.3.1).

| 방식 | 빌드 방법 | Agent 명령 |
|---|---|---|
| WiFi UDP | `app-colcon.meta` 없이 빌드, menuconfig에서 WiFi와 Agent IP 입력 | `micro_ros_agent udp4 --port 8888` |
| USB 시리얼 | `cp app-colcon.meta.uart app-colcon.meta`, menuconfig에서 UART transport 선택, `idf.py clean-microros` 후 빌드 | `micro_ros_agent serial --dev /dev/ttyUSB0 -b 460800` |

- 시리얼 속도는 `esp32_serial_transport.c`의 `460800`입니다. Agent의 `-b` 값이 다르면 연결되지 않습니다.
- 시리얼 방식에서는 UART0를 micro-ROS가 쓰므로 펌웨어가 로그 출력을 모두 끕니다(`ESP_LOG_NONE`). `idf.py monitor`가 같은 포트를 잡고 있으면 Agent가 열지 못하므로, flash 뒤에는 monitor를 끕니다.

### 1.5 실제 로봇 맵핑

실제 로봇에서 사용한 순서입니다. 2 ~ 4번 터미널은 먼저 `source ~/robot_navigation/colcon_ws/install/setup.bash`를 합니다. `idfsh`를 실행한 터미널에서는 ROS 명령을 쓰지 않습니다.

```bash
# 터미널 1 : micro-ROS Agent (USB 시리얼) 실행 후 ESP32 리셋
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0 -b 460800 -v6

# 터미널 2 : 고정 TF (base_footprint → base_link → base_scan)
ros2 launch final_project pcb_robot_state_publisher.launch.py

# 터미널 3 : /odom → TF (odom → base_footprint)
ros2 run final_project odom_dynamic_tf

# 터미널 4 : SLAM (실제 로봇이므로 use_sim_time:=false)
ros2 launch slam_toolbox online_async_launch.py use_sim_time:=false

# 터미널 5 : RViz
rviz2

# 터미널 6 : 키보드로 천천히 주행 (i 앞, , 뒤, j 왼쪽, l 오른쪽, k 정지, z 속도 낮춤, e 회전 속도 높임)
ros2 run teleop_twist_keyboard teleop_twist_keyboard

# 지도가 다 채워지면 (SLAM을 끄기 전에) 저장
ros2 run nav2_map_server map_saver_cli -f ~/robot_navigation/colcon_ws/map/final_map
```

- **점검 순서** : 맵핑 전에 `ros2 topic hz /scan`, `ros2 topic hz /odom`, `ros2 topic info /cmd_vel -v`, `ros2 run tf2_ros tf2_echo odom base_scan`으로 통신과 TF를 확인했습니다 (결과는 8.3.1).
- **RViz** : SLAM을 켜기 전에는 `map` 프레임이 없으므로(`Frame [map] does not exist`) Fixed Frame을 `odom`으로 두고 점검합니다. SLAM을 켠 뒤 `map`으로 바꾸고, Map 표시의 Color Scheme은 `map`으로 둡니다(`costmap`이면 벽이 보라색으로 보임).
- **teleop** : `teleop_twist_keyboard`는 WASD가 아니라 `i`, `j`, `k`, `l` 주변 키를 씁니다(`w`, `x`는 속도 설정값만 바꿈). 펌웨어는 `/cmd_vel`이 1초 끊기면 멈추므로, 계속 가려면 키를 반복해서 누릅니다.
- **장애물** : teleop의 `/cmd_vel`은 ESP32로 바로 가므로, 장애물 앞에서 멈추지 않습니다. 장애물 회피는 Nav2(costmap, collision_monitor)로 주행할 때만 동작합니다.
- **USB 케이블** : 시리얼 방식은 로봇이 노트북과 케이블로 이어져 있으므로, 케이블이 바퀴에 감기지 않게 주행합니다.

- **저장한 지도** : `colcon_ws/map/final_map.pgm`, `final_map.yaml` (해상도 0.05 m). USB 케이블 길이 때문에 로봇이 움직일 수 있는 범위가 좁아, 지도는 로봇 주변 일부만 그려졌습니다 (8.3.2).

### 1.6 실제 로봇 자율주행

```bash
# 터미널 1 : micro-ROS Agent (USB 시리얼) 실행 후 ESP32 리셋
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0 -b 460800 -v6

# 터미널 2 : PC 쪽 전부 (robot_state_publisher, odom_dynamic_tf, Nav2, RViz)
ros2 launch final_project full_navigation.launch.py
```

1. RViz에서 **2D Pose Estimate**로 초기 위치를 줍니다.
2. `Managed nodes are active`가 뜨면 **2D Goal Pose**로 목표를 줍니다.

WiFi UDP로 빌드한 경우에는 터미널 1을 `ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888 -v6`로 바꿉니다 (1.4).

본인 환경에서는 1.5 맵핑까지 확인했고, 이 자율주행 단계는 확인하지 못했습니다 (8.3.2).

### 1.7 시뮬레이션 (발표 항목 2, 3)

```bash
export TURTLEBOT3_MODEL=burger

# custom_world 맵핑 (3_lidar 탈출 기재 회피 주행)
ros2 launch 6_gazebo my_world.launch.py
ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true
ros2 run 3_lidar simple_yaw_oa_back

# narrow_world 자율주행
ros2 launch final_project narrow_world_sim.launch.py
ros2 launch final_project nav_bringup_final.launch.py \
  map:=$HOME/robot_navigation/colcon_ws/map/narrow_map.yaml \
  params_file:=$HOME/robot_navigation/colcon_ws/src/final_project/config/nav2_params_narrow.yaml \
  use_sim_time:=true
```

<br>

---

<br>

## 2. 필수 의존성

| 구분 | 패키지 |
|---|---|
| ROS 2 | `ros-jazzy-desktop`, `navigation2`, `nav2_bringup`, `slam_toolbox`, `robot_state_publisher`, `teleop_twist_keyboard` |
| micro-ROS | `micro_ros_agent` (수업가이드 59번 Agent 빌드) |
| 시뮬레이션 | `ros_gz_sim`, `turtlebot3_gazebo`, 이전 실습 패키지 `6_gazebo`, `9_navigation`, `3_lidar` |
| 펌웨어 | ESP-IDF v5.5.5, `micro_ros_espidf_component` ^24.0.0 (`main/idf_component.yml`) |
| 도구 | Groot2 (BT 편집), Arduino IDE (프로젝트 #1) |

<br>

---

<br>

## 3. 이론적 배경

- **TF 트리** : 좌표계 사이의 위치 관계입니다. `map → odom`은 AMCL이 LiDAR와 지도를 맞춰 보정하고, `odom → base_footprint`는 바퀴 회전으로 계산한 위치(odometry)이며, `base_footprint → base_link → base_scan`은 로봇에 고정된 부품 위치라 URDF에서 나옵니다. 시뮬레이션에서는 Gazebo의 Diff Drive 플러그인이 `odom → base_footprint`를 냈고, 실제 로봇에서는 MCU가 `/odom`을 보내고 PC의 `odom_dynamic_tf`가 TF로 바꿉니다 (6.2).
- **Odometry** : 엔코더 count 변화로 좌우 바퀴의 이동 거리를 구하고(Δs = 2πR × ΔN / C), 차동 구동 식으로 로봇의 이동 거리와 회전량(Δs = (Δs_R + Δs_L) / 2, Δθ = (Δs_R − Δs_L) / L)을 계산해 x, y, θ에 계속 더합니다. 미끄러짐과 치수 오차가 쌓여 시간이 갈수록 틀어지므로, AMCL이 `map → odom`으로 그 차이를 보정합니다.
- **LaserScan** : 한 바퀴 동안 잰 거리를 각도 순서대로 담은 메시지입니다. 시작 각도, 각도 간격, 거리 배열, 측정 시각, 측정한 센서의 frame(`base_scan`)이 함께 있어야 costmap과 AMCL이 점을 지도 위 올바른 위치에 놓을 수 있습니다.
- **micro-ROS** : MCU에서 ROS 2 노드를 돌리는 방법입니다. MCU는 XRCE-DDS 형식으로 PC의 micro-ROS Agent와만 통신하고, Agent가 이를 일반 ROS 2(DDS) 토픽으로 바꿔 줍니다. 연결은 WiFi UDP 또는 UART를 쓰며, PC와 같은 Domain ID(9)를 써야 서로 보입니다.
- **RTOS** : FreeRTOS에서 일을 Task로 나누고 우선순위를 주면 스케줄러가 번갈아 실행합니다. 엔코더처럼 놓치면 안 되는 신호는 interrupt로 바로 처리하고, 주기적인 계산(odometry 20 Hz)은 타이머로 돌립니다.
- **SLAM, AMCL, Costmap, MPPI, Behavior Tree** : SLAM(slam_toolbox)은 주행하며 지도를 만들고, AMCL은 만든 지도 위에서 파티클로 위치를 추정합니다. Costmap은 장애물과 그 주변 위험도를 칸마다 숫자로 표시한 지도이고, global costmap으로 전체 경로를, local costmap으로 가까운 주변을 봅니다. MPPI는 무작위 궤적을 많이 만들어 critic 점수로 평가해 속도 명령을 고르는 controller이고, Behavior Tree는 경로 계획, 주행, 실패 시 복구의 순서를 정합니다. 자세한 내용은 [Project02 README](../Project02/README.md) 3장에 있습니다.

<br>

---

<br>

## 4. 프로젝트 #1 : 저수준 장애물 회피 주행

ESP32에 연결한 2D LiDAR 거리만으로 FORWARD / TURN / BACKUP 상태 머신이 바퀴 속도를 정합니다. 50 ms마다 정면, 좌우, 후방 거리를 계산하고, 정면이 막히면 더 열린 쪽으로 회전, 회전이 3초를 넘거나 앞과 양옆이 모두 막히면 후진합니다. 정지 거리와 판단 폭은 직접 잰 로봇 치수로 계산했습니다. 자세한 내용은 [Project01 README](../Project01/README.md)에 있습니다.

<p align="center">
  <img src="docs/images/project1.png" width="520">
</p>

**시연 영상** : [`docs/videos/project1.mp4`](docs/videos/project1.mp4)

https://github.com/user-attachments/assets/9c4a5cd1-a8a1-4474-91c9-380d6af1afcc

<br>

---

<br>

## 5. 프로젝트 #2 : Behavior Tree

Nav2 기본 트리의 복구 부분을 네 단계로 바꿔, 초기 위치 오류(RViz에서 Initial Pose를 일부러 잘못 줌)와 경로를 막는 장애물(Gazebo에서 추가)에서 복구 후 주행을 재개하게 했습니다. 원본 트리가 실패한 A1(초기 위치 1 m 오차), A2(방향 180° 오차)를 성공했고, B2(복구 중 장애물 삭제)는 원본과 같은 수준(약 28초)으로 복구했습니다. 자세한 테스트와 근거는 [Project02 README](../Project02/README.md)에 있습니다.

<p align="center">
  <img src="docs/images/project2.png" width="90%">
</p>

```text
RoundRobin (RecoveryActions), 재시도 8회 = ①②③④ 두 바퀴
├── ① WaitForObstacle      : costmap 비우기 → Wait 5.0
├── ② LocalizationFix      : Spin 3.14 (작은 위치 오차)
├── ③ MakeSpace            : BackUp 0.30
└── ④ GlobalRelocalization : ReinitializeGlobalLocalization → Spin 6.28 × 2 (큰 위치 오차)
```

| 시나리오 | 원본 트리 | 수정한 트리 |
|---|---|---|
| A1 초기 위치 1 m 오차 | 실패 | 성공 43.5초 |
| A2 방향 180° 오차 | 실패 | 성공 53.5초 |
| B2 복구 중 장애물 삭제 | 성공 28.1초 | 성공 27.8초 |

**시연 영상** : [`docs/videos/project2.mp4`](docs/videos/project2.mp4) (A1 → A2 → B2 순서, 무음)

https://github.com/user-attachments/assets/78bff944-55d4-4fc8-a41c-a74f1b2c1041

<br>

---

<br>

## 6. 최종 프로젝트 개요

### 6.1 구성

| 발표 항목 | 내용 | 상태 |
|---|---|---|
| 1. 프로젝트 #1 | 저수준 장애물 회피 알고리즘, 시연 영상 | 완료 (4장) |
| 2. 탈출 기재를 포함한 최종 회피 | FSM, 코드 리뷰, `custom_world` 맵핑 영상 | 영상, 지도 완료 (8.1) |
| 3. `narrow_world` 동서남북 자율주행 | costmap, MPPI 튜닝, 시연 영상 | 완료 (8.2, 9장) |
| 4. Behavior Tree | 실패 재현, 복구, 스크린샷, 시연 영상 | 완료 (5장) |
| 5. 로봇 하드웨어 자율주행 | 맵핑, 자율주행, ROS2-MCU 파이프라인, `main.cpp` 리뷰 | 토픽 수신, 맵핑 완료 (로봇 주변 일부). Goal Pose는 팀원 영상 (8.3) |

### 6.2 시뮬레이션과 실제 로봇의 역할 분담

| 데이터 | Gazebo 시뮬레이션 | 실제 로봇 |
|---|---|---|
| `/scan` | LiDAR 센서 플러그인 + gz_bridge | MCU : LiDAR UART → LaserScan |
| `/odom` | Diff Drive 플러그인 | MCU : 엔코더 적분 |
| `odom → base_footprint` | Diff Drive 플러그인 | PC : `odom_dynamic_tf` |
| `base_footprint → base_scan` | robot_state_publisher (TurtleBot3) | robot_state_publisher (`pcb_robot.urdf`) |
| `/cmd_vel` 실행 | Diff Drive 플러그인 | MCU : vL, vR → PWM |
| `map → odom` | AMCL | AMCL (같음) |
| 시계 | `/clock`, `use_sim_time` true | 시스템 시간, `use_sim_time` false |

### 6.3 파일 구조

```text
Final_Project/
├── docs/
│   ├── images/              # project1.png (알고리즘), project2.png (BT), FSM_image.jpg, custom_map.png, narrow_map.png, final_map.png
│   ├── videos/              # project1, obstacle_avoider_mapping, costmap_and_mppi, project2, final_project, hw_serial_teleop_rviz
│   │   └── narrow_tuning/   # narrow_world 튜닝 실험 E0 ~ E5
│   └── final.pdf            # 발표 자료
├── robot_navigation/
│   ├── colcon_ws/
│   │   ├── src/final_project/
│   │   ├── behavior_trees/nav_to.xml
│   │   ├── map/             # custom_map, narrow_map, final_map (실제 공간)
│   │   └── rviz/            # final_config.rviz (full_navigation에서 rviz2 -d 로 사용)
│   ├── firmware/esp32/
│   └── scripts/             # arduino-ide, groot2, idfsh
└── README.md
```

<br>

---

<br>

## 7. 최종 프로젝트 소스 코드 및 기타 파일 세부 설명

### 7.1 ROS2 패키지 `final_project`

```text
colcon_ws/src/final_project/
├── config/
│   ├── nav2_params.yaml              # 실제 로봇용
│   └── nav2_params_narrow.yaml       # narrow_world 튜닝용
├── final_project/odom_dynamic_tf.py
├── launch/
│   ├── full_navigation.launch.py
│   ├── nav_bringup_final.launch.py
│   ├── pcb_robot_state_publisher.launch.py
│   └── narrow_world_sim.launch.py    # 발표 항목 3 시뮬레이션
├── urdf/pcb_robot.urdf
├── worlds/                           # custom_world, narrow_world (보관용, setup.py에 넣지 않음)
└── package.xml, setup.py, setup.cfg, resource/, test/
```

| 파일 | 내용 |
|---|---|
| `pcb_robot_state_publisher.launch.py` | turtlebot3_gazebo의 `robot_state_publisher.launch.py`를 바탕으로 URDF를 `pcb_robot.urdf`로 바꾸고, 실제 로봇에 필요 없는 `use_sim_time`, `TURTLEBOT3_MODEL`, `frame_prefix`를 뺐습니다. URDF의 joint 44개가 모두 `fixed`라 `/joint_states` 없이 모든 링크가 `/tf_static`으로 나옵니다. |
| `odom_dynamic_tf.py` | `/odom`을 구독해 같은 위치와 자세를 `odom → base_footprint` TF로 방송합니다. 261129 `tf_dynamic.py`의 Broadcaster 구조에 타이머 대신 `/odom` 콜백을 넣었습니다. |
| `nav_bringup_final.launch.py` | Project02 `nav_bringup_bt.launch.py`에서 패키지를 `final_project`로, `use_sim_time` 기본값을 `false`로, `map` 기본값을 `final_map.yaml`로 바꿨습니다. |
| `full_navigation.launch.py` | 위 둘과 `odom_dynamic_tf`, `rviz2 -d final_config.rviz`를 한 번에 실행합니다. |
| `nav2_params.yaml` | Project02 파라미터에서 BT 경로만 `colcon_ws/behavior_trees/nav_to.xml`로 바꿨습니다. 값은 TurtleBot3 기준 그대로이고, PCB 로봇 크기와 속도에 맞춘 조정은 다음 과제입니다 (10장). |
| `narrow_world_sim.launch.py` | 9_navigation의 Gazebo 런치에서 월드만 `narrow_world`로 바꾸고 중앙 (0, 0)에 스폰합니다. |

**`odom_dynamic_tf.py`에서 정한 것**
- **프레임 이름** : URDF 루트가 `base_footprint`, LiDAR 프레임이 `base_scan`이라 TurtleBot3와 같습니다. 그래서 Nav2 파라미터의 프레임 설정을 그대로 쓸 수 있습니다.
- **QoS** : `qos_profile_sensor_data`(best effort)로 구독합니다. best effort 구독자는 reliable 발행자와 best effort 발행자 모두에게서 받을 수 있습니다.
- **타임스탬프** : `/odom`의 stamp를 그대로 쓰되, MCU 시간이 동기화되지 않아 0이면 PC 시간으로 대신합니다.

### 7.2 펌웨어 `firmware/esp32/main/main.cpp`

강사님 샘플 세 개(`motor_teleop`, `lidar_check`, `encoder_check`)를 하나로 합쳤습니다.

| 실행 단위 | 종류 | 우선순위 | 하는 일 |
|---|---|---|---|
| `encoder_isr` | GPIO interrupt | - | 바퀴 4개의 A/B 신호가 바뀔 때마다 count 증감 (quadrature) |
| `lidar_task` | FreeRTOS Task | 4 | UART로 LiDAR packet을 읽어 한 바퀴(360개)를 모으고, ROS 각도 순서로 바꿔 넘김 |
| `micro_ros_task` | FreeRTOS Task | 5 | `/cmd_vel` 수신과 모터 PWM, 20 Hz odom 계산과 `/odom` 발행, `/scan` 발행, 명령 1초 끊기면 정지 |

| 토픽 | 방향 | 타입 | 주기 | 내용 |
|---|---|---|---|---|
| `/scan` | MCU → PC | `sensor_msgs/LaserScan` | LiDAR 1회전마다, 측정 약 6.0 Hz (USB 시리얼) | 360개, 1° 간격, `frame_id = base_scan` |
| `/odom` | MCU → PC | `nav_msgs/Odometry` | 20 Hz, 측정 약 20.0 Hz (USB 시리얼) | `frame_id = odom`, `child_frame_id = base_footprint` |
| `/cmd_vel` | PC → MCU | `geometry_msgs/Twist` | Nav2, teleop | v, ω → 좌우 PWM |

**설계에서 정한 것**
- **rcl 호출은 한 Task에서만** : micro-ROS의 발행과 구독 함수는 여러 Task에서 동시에 부르면 안전하지 않아, `lidar_task`는 데이터만 넘기고 발행은 `micro_ros_task`가 합니다. 넘기는 데이터는 critical section으로 보호합니다.
- **우선순위** : LiDAR 처리가 길어져도 통신과 모터 명령 처리가 밀리지 않게 `lidar_task`를 한 단계 낮게 두었습니다.
- **LiDAR 각도 변환** : 샘플 기준 원시 각도는 정면이 180°이고 시계 방향으로 커집니다. ROS의 `LaserScan`은 정면이 0°이고 반시계 방향이라 `ROS 각도 = 180 − 원시 각도`로 바꿔 넣습니다.
- **Odometry** : 좌우 각각 앞뒤 두 바퀴 count의 평균을 씁니다.
  - Δs = 2πR × ΔN / C
  - Δs_robot = (Δs_R + Δs_L) / 2
  - Δθ = (Δs_R − Δs_L) / L
  - R = 0.0325 m, L = 0.145 m (수업가이드 H), C = 2083 × 4
- **모터** : 수업의 차동 구동 식 vL = v − ωL/2, vR = v + ωL/2로 좌우 바퀴 선속도를 구하고, 한쪽이 최대 속도(`MAX_WHEEL_SPEED`)를 넘으면 회전 반경이 유지되게 좌우를 같은 비율로 줄입니다. 바퀴 속도는 PWM과 같은 값이 아니므로 최대 속도 대비 비율로 PWM(최대 180)을 정합니다. 명령이 1초 끊기면 정지합니다.
- **시간 동기화** : Agent와 시간을 맞춰(`rmw_uros_sync_session`) `/scan`, `/odom`의 stamp를 PC 시간과 같게 합니다.

**실제 로봇에서 확인한 값**
- 확인함 : 엔코더 부호(앞으로 밀면 `/odom`의 x 증가, `ENC_SIGN_*` 모두 1 그대로), LiDAR 정면 방향(360° 물체 위치가 RViz와 일치, `LIDAR_FRONT_RAW_DEG` 180 그대로), `/cmd_vel` 타입(teleop과 MCU 모두 `geometry_msgs/Twist`, 둘 다 RELIABLE)

- 확인하지 못함 (다음 과제) : 엔코더 1회전 count(약 8332인지), 바퀴 간격 L 보정(제자리 회전 시 지도에서 벽이 겹치는지), `MAX_WHEEL_SPEED`(최대 PWM일 때 실제 속도), `MOTOR_MIN_PWM`(바퀴가 돌기 시작하는 PWM, 8.3.1의 제자리 회전 문제)

- 측정한 주기 (USB 시리얼) : `/scan` 약 6.0 Hz, `/odom` 약 20.0 Hz (8.3.1의 ③). Task별 실행 시간과 지연은 재지 않았습니다.

### 7.3 기타 파일
- `behavior_trees/nav_to.xml` : Project02에서 수정한 BT (5장)
- `map/custom_map` : 3_lidar 탈출 기재 회피 주행으로 `custom_world`를 직접 맵핑한 결과 (8.1)
- `map/narrow_map` : 강사님 제공 지도
- `scripts/idfsh` : 수업가이드 44의 스크립트에서, 직접 적던 `activate_idf_v5.5.5.sh` 경로를 실행할 때 `find`로 찾도록 바꿨습니다.

<br>

---

<br>

## 8. 최종 프로젝트 결과 설명

### 8.1 탈출 기재를 포함한 최종 장애물 회피 주행 (`3_lidar`)

`simple_yaw_oa_back.py`는 MOVE / TURN 상태 머신(30° 회전)에 갇힘 판단과 BACK 상태를 더했습니다.

- **MOVE** : 정면 ±30° 최솟값이 0.25 m보다 크면 0.2 m/s로 직진, 가까우면 더 넓은 쪽으로 30° TURN
- **TURN** : 목표 yaw에 도달하면(오차 0.05 rad 이하) MOVE
- **갇힘 판단** : MOVE → TURN으로 바뀔 때마다 직전 회전 위치에서 움직인 거리를 `/odom`으로 계산하고, 0.1 m도 못 가고 다시 회전하는 일이 3번 연속이면 BACK
- **BACK** : 뒤쪽 ±30°가 0.2 m보다 가까워지거나 0.15 m를 후진하면 멈추고, 더 넓은 쪽으로 90° 회전한 뒤 MOVE로 복귀

<p align="center">
  <img src="docs/images/FSM_image.jpg" width="70%">
</p>

**맵핑 결과** : 이 코드로 `custom_world.world`를 주행하며 만든 지도가 `colcon_ws/map/custom_map`입니다.

<p align="center">
  <img src="docs/images/custom_map.png" width="45%">
</p>

**시연 영상** : [`docs/videos/obstacle_avoider_mapping.mp4`](docs/videos/obstacle_avoider_mapping.mp4)

https://github.com/user-attachments/assets/ed51ba7a-be23-46f0-81d4-94e610c2b18a

### 8.2 `narrow_world` 동서남북 자율주행

과제에는 어느 축이 북인지 정해져 있지 않아, 이 프로젝트에서는 **로봇이 처음 바라보는 정면(+x)을 북**으로 정하고 반시계로 서(+y), 남(−x), 동(−y)으로 이름 붙였습니다. 지리적 방향이 아니라 편의상 붙인 이름입니다. (ROS REP 103의 지도 좌표 관례는 +x 동, +y 북이라 그와는 90° 다릅니다.)

| 통로 | 특징 |
|---|---|
| 북 (+x) | 통로 폭 0.75 m, 상자 두 개 사이 0.31 m 틈만 남음 |
| 동 (−y) | 원기둥(반지름 0.28 m) 4개가 좌우로 번갈아 있는 지그재그, 틈 약 0.9 m |
| 서 (+y) | 통로 폭 1.5 m, 원기둥 하나 |
| 남 (−x) | 통로 폭 1.0 m, 장애물 없음 |

<p align="center">
  <img src="docs/images/narrow_map.png" width="45%"><br>
  <sub>narrow_map: map_saver 이미지라 오른쪽이 +x(이 프로젝트에서 북으로 정함), 위쪽이 +y(서)</sub>
</p>

정적 지도(`narrow_map.pgm`)에는 벽만 있어, 장애물은 LiDAR로 본 뒤에야 costmap에 올라갑니다.

튜닝은 `config/nav2_params_narrow.yaml` 하나만 고치며 실험마다 값 하나씩 바꿨습니다. 시간은 Nav2 로그의 `Begin navigating`부터 `Goal succeeded`까지(실제 시각 기준, 한 번씩 측정)입니다. 실험별 영상은 `docs/videos/narrow_tuning/`에 5초로 빨리감기해 두었습니다.

| 실험 | 바꾼 값 | 관찰 | 결과 |
|---|---|---|---|
| E0 | Project02 값 그대로: `robot_radius` 0.22, inflation 0.70 / 3.0 (local, global 같음), `PathAlignCritic` 14.0 | 북쪽 상자 앞에서 멈추고 복구 동작 반복, 마지막에 전역 재위치 추정(④)까지 실행 (영상) | 북 실패 |
| E1 | `robot_radius` 0.22 → 0.11 (local, global) | 서쪽 21.9초. 북쪽은 상자 앞(x 약 2.1 ~ 2.6 m)에서 경로 계획 실패와 `Failed to make progress` 반복, 약 132초 뒤 `Goal failed` | 북 실패 |
| E2 | local inflation만 0.70 → 0.30, `cost_scaling_factor` 3.0 → 8.0 (global은 그대로) | 서쪽 19.9초. 북쪽은 E1과 같은 위치에서 147초 넘게 복구 반복 | 북 실패 |
| E3 | `PathAlignCritic` 14.0 → 8.0 | 중앙 → 동쪽 20.4초 | 동 성공, 북 실패 (영상) |
| E4 | `robot_radius` 0.11 → 0.09 (local, global) | 서쪽 20.5초, 북쪽 34.8초, 북 → 동 34.3초. 북쪽 틈 앞에서 경로 계획 실패가 1번 있었지만 복구 동작 없이 다시 경로를 찾음 | **북 첫 성공** |
| E5 | E4에서 `PathAlignCritic`만 8.0 → 14.0 | 중앙 → 동쪽 (0.20, −6.02) 23.2초, 직선거리 약 6.1 m | 동 성공 |
| E4 재측정 | E4 값 그대로 (`PathAlignCritic` 8.0) | 중앙 → 동쪽 (−0.04, −5.03) 17.1초, 직선거리 약 5.0 m | 동 성공 |
| 최종 | E4 값 | 남 19.3초, 남 → 동 32.5초, 동 → 서 36.3초, 서 → 북 33.1초. 경로 계획 실패와 복구 동작 0회 | **네 방 모두 성공** |

**Costmap 튜닝**
- **`robot_radius` (local, global 둘 다)** : 상자 사이 틈은 0.31 m라 가운데에서 상자까지 0.155 m입니다 (월드 파일에서 계산). 0.11이면 계산상 0.045 m 여유가 있지만, costmap 칸이 0.05 m라 상자가 칸에 걸치는 위치나 LiDAR 점의 번짐으로 장애물이 한 칸만 넓게 잡혀도 틈 가운데가 "들어갈 수 없는 칸"이 되는 것으로 보입니다. 실제로 E1, E2는 상자 바로 앞에서 경로 계획이 계속 실패했습니다. burger 좌우 폭의 절반(약 0.089 m, TurtleBot3 사양)에 맞춘 0.09로 여유를 0.065 m(한 칸 이상)로 늘리자 E4부터 통과했습니다.
- **global은 넓고 완만하게** (`inflation_radius` 0.70, `cost_scaling_factor` 3.0) : global costmap은 경로를 "고르는" 용도라, 벽에서 멀수록 비용이 천천히 줄어들게 두어 경로가 넓은 통로의 가운데로 지나가게 했습니다.
- **local은 좁고 가파르게** (`inflation_radius` 0.30, `cost_scaling_factor` 8.0) : local costmap은 MPPI가 실제로 지나갈 궤적을 평가하는 용도라, 장애물 바로 옆만 비싸고 조금만 떨어지면 싸지도록 해서 좁은 틈에서도 통과 가능한 궤적이 남게 했습니다.
- E2(local만 변경)만으로는 북쪽이 뚫리지 않았습니다. 막힌 곳이 global 경로 계획 단계였기 때문으로 보입니다. 그래서 두 costmap 모두의 `robot_radius`를 줄인 E4가 결정적이었습니다.

**MPPI 튜닝**
- 정적 지도에는 원기둥과 상자가 없어서, global 경로가 처음에는 장애물을 관통하게 그려집니다. 이때 경로를 따라가려는 힘(`PathAlignCritic`)과 장애물을 피하려는 힘(`CostCritic` 3.81)의 비율이 회피 동작을 좌우합니다.
- `PathAlignCritic` 14.0일 때 PathAlign 대비 Cost 비율은 약 3.7배, 8.0일 때 약 2.1배입니다. 낮추면 경로에 덜 묶이고 장애물 회피와 목표 방향(`GoalCritic`, `PreferForwardCritic`)의 비중이 상대적으로 커집니다.
- 같은 costmap(E4 값)에서 동쪽 지그재그를 비교하면 `PathAlignCritic` 8.0은 17.1초, 14.0(E5)은 23.2초였습니다. 둘 다 경로 계획 실패와 복구 동작은 0회였습니다.
- 다만 목표점을 손으로 찍어 거리가 달랐습니다(약 5.0 m, 6.1 m). 직선거리로 나눈 평균 속도는 8.0이 약 0.30 m/s, 14.0이 약 0.26 m/s로, 8.0 쪽이 약 15% 빨랐습니다. 한 번씩 잰 값이라 경향으로만 봅니다.
- 14.0에서는 장애물을 모르는 global 경로에 강하게 묶여, 원기둥이 보일 때마다 경로를 따라가려는 힘과 피하려는 힘이 맞서 감속이 잦아지는 것으로 보입니다. 8.0으로 낮추면 회피와 목표 방향 critic의 비중이 커져 지그재그를 더 매끄럽게 지났습니다. 최종값은 8.0으로 정했습니다.

**시연 영상** : [`docs/videos/costmap_and_mppi.mp4`](docs/videos/costmap_and_mppi.mp4) (최종 값, 동서남북 순회, 5초로 빨리감기, 무음)

https://github.com/user-attachments/assets/1902cfd5-9737-489f-8670-3ceea0e552a7

### 8.3 로봇 하드웨어 자율주행

#### 8.3.1 실제 로봇 연결과 점검 과정

맵핑 전에 통신, 센서 방향, TF를 순서대로 확인했습니다. 시간 순서대로 겪은 문제와 확인한 내용입니다.

| 단계 | 현상 | 확인한 것 | 조치 |
|---|---|---|---|
| ① publisher 생성 | `/scan` publisher 생성이 재시도 끝에 실패하고 멈춤 | 노드 생성은 성공, `ros2 topic info /scan -v`에 같은 ESP32의 `/scan` 발행자가 2개 보임 | LiDAR 전원을 켜지 않은 상태였고, 켠 뒤에는 데이터가 들어옴. 정확한 원인은 확인하지 못함 |
| ② WiFi 주기 | `/scan` 평균 0.2 ~ 0.7 Hz, 간격 최대 57초. `/odom`도 평균 0.14 Hz, 간격 최대 58초 | `ping` 손실은 없지만 지연이 평균 91 ms, 최대 284 ms (핫스팟). 시리얼 로그에 `/scan` 발행 중 task watchdog 경고 | USB 시리얼(460800)로 바꿈 (1.4) |
| ③ 시리얼 주기 | 정상 | `/scan` 약 6.0 Hz(간격 0.15 ~ 0.20초), `/odom` 약 20.0 Hz(최대 간격 0.091초) | - |
| ④ `/cmd_vel` | teleop 키로 움직이지 않음 | WASD를 눌렀음. `teleop_twist_keyboard`는 `i`, `j`, `k`, `l` 키를 씀. 타입은 양쪽 `geometry_msgs/Twist` | 키를 바꾸자 `i`(앞), `,`(뒤)는 동작 |
| ⑤ 제자리 회전 | `j`, `l`(제자리 회전)에서 바퀴가 돌지 않음 | 계산 : teleop 기본 회전 1.0 rad/s면 바퀴 속도 1.0 × 0.145 / 2 ≈ 0.073 m/s, PWM ≈ 0.073 / 0.30 × 180 ≈ 43. 직진 `i`(0.5 m/s)는 최대 속도로 잘려 PWM 180 | `MOTOR_MIN_PWM`이 0이라 데드존 보정이 없음. 낮은 PWM에서 모터가 못 도는 것으로 추정(미확인). 바퀴가 돌기 시작하는 PWM을 재서 `MOTOR_MIN_PWM`에 반영하는 것은 다음 과제 |
| ⑥ 방향 | 정상 | 앞으로 밀면 `/odom` x 증가, LiDAR 360° 물체 위치가 RViz와 일치 | - |
| ⑦ TF | `tf2_echo odom base_footprint`에 값이 안 나옴, RViz에 `Frame [map] does not exist` | `odom → base_footprint`는 MCU가 아니라 PC의 `odom_dynamic_tf`가 만듦. `map`은 SLAM이나 AMCL이 켜져야 생김 | `pcb_robot_state_publisher.launch.py`, `odom_dynamic_tf`를 켜고 Fixed Frame을 `odom`으로 확인 |
| ⑧ SLAM 시작 | 지도가 로봇 주변만 조금 그려짐 | slam_toolbox가 스캔은 받고 있었음 (시작할 때 `Message Filter dropping message` 1회) | 로봇이 움직여야 새 스캔이 지도에 들어가므로 천천히 주행하며 맵핑 |

- **②의 원인** : `LaserScan`(약 1.5 KB)은 여러 조각으로 나뉘어 RELIABLE로 가므로, 발행할 때 모든 조각의 수신 확인을 기다립니다. 핫스팟 지연이 크면 이 대기가 길어지고, 같은 `micro_ros_task`에서 보내는 `/odom`까지 함께 멈춘 것으로 보입니다. `/scan`과 `/odom`이 같은 시간대에 함께 끊긴 것도 이와 맞습니다.
- **시리얼 방식의 한계** : 로봇이 USB 케이블로 노트북에 묶여 이동 범위가 케이블 길이로 제한됩니다.

#### 8.3.2 맵핑과 자율주행 결과

<p align="center">
  <img src="docs/images/final_map.png" width="60%">
  <br>
  <sub>final_map (실제 공간, 해상도 0.05 m, 4배 확대). 흰색은 빈 공간, 검은색은 벽, 회색은 미확인</sub>
</p>

| 단계 | 결과 |
|---|---|
| Agent 연결 | 완료 (USB 시리얼) |
| `/scan`, `/odom` 수신 | 완료 (약 6.0 Hz, 약 20.0 Hz) |
| TF 트리, teleop 모터 | 완료 (제자리 회전은 8.3.1의 ⑤) |
| 맵핑, 지도 저장 | 완료, 로봇 주변 일부 (`final_map`) |
| Goal Pose 자율주행 | 본인 환경에서는 확인하지 못함 (팀원 영상으로 대신) |

- **맵핑** : 본인 코드(펌웨어, `odom_dynamic_tf`, launch)로 `/scan`, `/odom`을 받아 slam_toolbox로 지도를 만들고 `final_map`으로 저장했습니다.
- **Goal Pose 주행** : 본인 환경에서는 확인하지 못했습니다. 최종 시연 영상은 같은 공용 로봇으로 팀원이 진행한 Goal Pose 주행이며, 강사님께 함께 써도 된다는 허락을 받고 사용했습니다.

#### 8.3.3 한계와 시뮬레이션과 다르게 나온 점

1. **ESP32 무선 연결 불가** : WiFi(UDP)로는 `/scan`, `/odom`이 수십 초씩 끊겨(8.3.1의 ②) micro-ROS로 쓸 수 없었습니다. 그래서 USB 시리얼(유선)로만 연결했습니다.
2. **유선으로는 맵 작성이 힘듦** : 유선으로 바꾼 뒤 통신 주기는 정상(8.3.1의 ③)이었지만, 로봇이 USB 케이블로 노트북에 묶여 움직일 수 있는 범위가 케이블 길이로 제한됐습니다. 그래서 지도가 로봇 주변 일부만 그려졌습니다.
3. **자율주행은 본인 환경에서 확인하지 못함** : 맵핑까지는 본인 코드로 했지만, Goal Pose 주행은 확인하지 못했습니다. 최종 시연 영상은 팀원 영상을 사용했습니다 (8.3.2).
4. **시뮬레이션과 다른 점** : 시뮬레이션은 센서와 통신이 항상 일정했지만, 실제 로봇은 통신 방식(WiFi, 시리얼)에 따라 토픽 주기가 크게 달랐고, 낮은 PWM에서 바퀴가 돌지 않아 제자리 회전이 안 됐습니다(8.3.1의 ⑤). 엔코더 count와 바퀴 간격 보정도 하지 못해 odom 정확도는 확인하지 못했습니다 (7.2).
5. **다음 과제** : 본인 환경에서 Goal Pose 주행 확인하기, WiFi 연결을 안정시켜(예: `/scan`을 best effort로 보내기) 선 없이 넓게 맵핑하기, `MOTOR_MIN_PWM`과 엔코더 값 보정, `nav2_params.yaml`을 PCB 로봇 크기와 속도에 맞추기

<br>

---

<br>

## 9. 최종 프로젝트 시연 영상

| 발표 항목 | 영상 | 상태 |
|---|---|---|
| 1. 프로젝트 #1 | [`project1.mp4`](docs/videos/project1.mp4) | 완료 |
| 2. custom_world 맵핑 | [`obstacle_avoider_mapping.mp4`](docs/videos/obstacle_avoider_mapping.mp4) | 완료 (7초로 빨리감기, 무음) |
| 3. narrow_world 동서남북 주행 | [`costmap_and_mppi.mp4`](docs/videos/costmap_and_mppi.mp4) | 완료 (최종 값, 5초로 빨리감기, 무음) |
| 3. 튜닝 과정 (E0 ~ E5) | [`narrow_tuning/`](docs/videos/narrow_tuning) | 완료 (실험별 5초, 무음, E4 동쪽 재측정 포함) |
| 4. Behavior Tree | [`project2.mp4`](docs/videos/project2.mp4) | 완료 (A1, A2, B2, 무음) |
| 5. 로봇 하드웨어 점검 | [`hw_serial_teleop_rviz.mp4`](docs/videos/hw_serial_teleop_rviz.mp4) | 완료 (USB 시리얼, teleop, RViz, 무음) |
| 5. 로봇 하드웨어 자율주행 | [`final_project.mp4`](docs/videos/final_project.mp4) | 팀원 영상 (공용 로봇 Goal Pose 주행, 강사님 허락을 받아 사용, 무음) |

<br>

---

<br>

## 10. 기타 참고 사항

- `sdkconfig`의 WiFi SSID, 비밀번호, Agent IP는 `YOUR_WIFI_SSID` 같은 값으로 바꿔 올렸습니다. 빌드 전에 `idf.py menuconfig`에서 본인 값으로 넣습니다.
- `nav2_params.yaml`의 costmap(`robot_radius` 0.22, `inflation_radius` 0.70)과 MPPI(`vx_max` 0.5, `wz_max` 1.9) 값은 시뮬레이션 TurtleBot3 기준입니다. PCB 로봇 크기와 펌웨어의 최대 속도(0.30 m/s, 1.0 rad/s)에 맞춘 조정은 다음 과제입니다.
- `/cmd_vel`은 `geometry_msgs/Twist`로 받습니다. `ros2 topic info /cmd_vel -v`로 발행 쪽과 MCU 구독 쪽 모두 `Twist`인 것을 확인했습니다 (8.3.1의 ④).
- `3_lidar`는 `/cmd_vel`을 `TwistStamped`로 보내므로, custom_world 맵핑은 Twist bridge로 바꾼 `9_navigation` 런치가 아니라 `6_gazebo` 런치로 실행합니다.
