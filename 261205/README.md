# 261205 실습 정리

## 실습 과정 및 결과

터미널 여러 개로 따로 띄우던 Gazebo, SLAM Toolbox, RViz, 주행 노드를 launch 하나로 묶고(`5_slam`), 만든 지도를 `map_saver_cli`로 저장해 `nav2_bringup`에서 AMCL 위치 추정을 확인했습니다. 이어서 커스텀 월드 launch(`6_gazebo`)와 `/odom`, `/imu`를 EKF로 합치는 센서 퓨전 launch(`7_sensor_fusion`)를 만들었고, 마지막으로 시스템 파일을 직접 고치는 대신 launch, config, 모델 파일을 내 패키지로 복사해 연결하면서 SLAM Toolbox의 스캔 매칭 주기를 바꿨습니다(`8_custom_config`).

이론으로는 Occupancy Grid Map, 지도 파일 형식, SLAM Cycle과 실패 원인, Frontend와 Backend(Factor Graph, Loop Closure), 센서 퓨전과 EKF, EKF와 AMCL의 관계를 배웠습니다.

## 파일 구조

```text
261205/
├── README.md
├── pictures/
│   ├── 02.rviz.png                           # 저장한 지도 위 AMCL 위치 추정
│   ├── PC_PWC_topic.png                      # RViz에 ParticleCloud, PoseWithCovariance 추가
│   ├── map_topic.png                         # RViz Map 디스플레이의 /map QoS 설정
│   ├── lidar_0.01.png                        # LiDAR 노이즈 설정 단계의 SLAM 화면
│   ├── custom_world.png                      # custom_world.world를 띄운 Gazebo
│   ├── ekf.yaml.png                          # ekf.yaml을 패키지로 복사
│   └── model.sdf.png                         # 시스템 model.sdf 편집
├── 5_slam/                                   # ament_python 패키지
│   ├── 5_slam/random_motion.py               # 직진 0.3 m/s + 무작위 회전 명령
│   └── launch/my_slam.launch.py              # Gazebo + SLAM Toolbox + RViz + 주행 노드
├── 6_gazebo/
│   ├── launch/my_world.launch.py             # custom_world.world로 TurtleBot3 실행
│   └── worlds/custom_world.world             # 커스텀 월드 (벽 4개, 박스 1개, 원기둥 3개)
├── 7_sensor_fusion/
│   ├── config/ekf.yaml                       # EKF 파라미터 (/odom + /imu)
│   └── launch/sensor_fusion_slam.launch.py   # 5_slam 구성 + ekf_node
└── 8_custom_config/
    ├── config/
    │   ├── mapper_params_online_async.yaml   # SLAM Toolbox 파라미터 (스캔 매칭 주기 수정)
    │   ├── ekf.yaml                          # 7번과 같은 파일 (8번 launch에서는 사용 안 함)
    │   └── turtlebot3_burger_bridge.yaml     # 시스템 bridge 복사본 (8번 launch에서는 사용 안 함)
    ├── launch/
    │   ├── custom_slam.launch.py             # 전체 실행 (월드 + SLAM + RViz + 주행)
    │   ├── my_world_edit.launch.py           # 커스텀 월드 + 내 spawn launch
    │   ├── spawn_my_bugger.launch.py         # 내 패키지의 model.sdf로 로봇 생성
    │   └── online_async_custom.launch.py     # 내 mapper 파라미터로 SLAM Toolbox 실행
    └── models/turtlebot3_burger/             # model.sdf(시스템 원본과 동일), model-1_4.sdf, model.config
```

## 실습 환경 및 의존성

- Ubuntu 24.04 (Noble), ROS2 Jazzy, Gazebo (gz sim), RViz2
- `turtlebot3_gazebo`, `ros_gz_sim`, `ros_gz_bridge`, `slam_toolbox`, `robot_localization`, `nav2_bringup`, `nav2_map_server`
- `gnome-terminal` (launch 안에서 주행 노드를 새 터미널로 띄움)
- 같은 워크스페이스에 함께 빌드할 패키지: `3_lidar`(261128, 5, 7, 8번이 실행), `6_gazebo`(8번이 월드 사용)
- RViz 설정 파일 `~/.rviz2/02.rviz` (5, 7, 8번 launch가 고정 경로로 읽음)
- 수업 환경 `ROS_DOMAIN_ID=9`

## 구현 결과

### 1. 5_slam

```python
set_model = SetEnvironmentVariable(name='TURTLEBOT3_MODEL', value='burger')

gazebo = IncludeLaunchDescription(... FindPackageShare('turtlebot3_gazebo'), 'launch', 'turtlebot3_world.launch.py')
slam_toolbox = IncludeLaunchDescription(... FindPackageShare('slam_toolbox'), 'launch', 'online_async_launch.py')

rviz = ExecuteProcess(cmd=['rviz2', '-d', os.path.expanduser('~/.rviz2/02.rviz')])

navigate = ExecuteProcess(cmd=[
    'gnome-terminal', '--', 'bash', '-c',
    'source ~/robot_navigation/colcon_ws/install/setup.bash; '
    'ros2 run 3_lidar simple_yaw_oa_back; '
    'exec bash'])
```

`random_motion.py`는 0.2초(5 Hz)마다 직진 0.3 m/s와 −2.5 ~ 1.8 rad/s 사이의 무작위 회전을 `TwistStamped`로 보냅니다. 회전 범위가 비대칭이라 평균 −0.35 rad/s로 오른쪽으로 더 자주 돕니다. 장애물을 보지 않아 launch에는 넣지 않고, 따로 실행할 수 있게 entry point만 등록했습니다.

### 2. 6_gazebo

`turtlebot3_world.launch.py`를 복사해 월드 경로만 바꿨습니다. `setup.py`의 `data_files`에 월드 파일을 등록해야 `install/6_gazebo/share/6_gazebo/worlds/`에 설치되어 launch가 찾을 수 있습니다.

```python
world = os.path.join(
    get_package_share_directory('6_gazebo'),   # turtlebot3_gazebo → 6_gazebo
    'worlds',
    'custom_world.world'                       # turtlebot3_world.world → custom_world.world
)
```

로봇 시작 위치는 원본과 같은 (−2.0, −0.5)이고, 모든 장애물은 `<static>`이라 부딪혀도 움직이지 않습니다.

### 3. 7_sensor_fusion

5번 launch에 `robot_localization`의 `ekf_node`를 추가했습니다. `name`이 yaml 맨 위의 `ekf_filter_node:`와 같아야 파라미터가 적용됩니다.

```python
robot_localization_node = Node(
    package='robot_localization',
    executable='ekf_node',
    name='ekf_filter_node',
    parameters=[PathJoinSubstitution([FindPackageShare('7_sensor_fusion'), 'config', 'ekf.yaml'])],
)
```

<p>
  <img src="./pictures/ekf.yaml.png" alt="ekf.yaml 복사" width="80%">
</p>

`robot_localization` 설치 폴더에 있는 기본 `ekf.yaml`을 `7_sensor_fusion/config/`로 복사하는 명령입니다.

| 항목 | 값 | 의미 |
|---|---|---|
| `frequency` | 30.0 | 30 Hz로 추정, 발행 |
| `two_d_mode` | true | z, roll, pitch를 무시하고 평면(x, y, yaw)만 추정 |
| `world_frame` | odom | 결과를 `odom → base_footprint`로 발행 (지도 보정은 SLAM의 `map → odom`) |
| `publish_tf` | true | 추정 자세를 TF로도 발행 |
| `use_control` | false | `/cmd_vel`을 예측에 쓰지 않음 |

| 센서 | 사용하는 값 | 이유 |
|---|---|---|
| `/odom` | X, Y 위치, X, Y 선속도 | Yaw는 바퀴 미끄러짐으로 오차가 쌓이기 쉬워 IMU에 맡김 |
| `/imu` | Yaw 각속도, X 선가속도 | IMU는 위치, 속도를 직접 측정할 수 없음 |

- yaw는 IMU의 yaw 각속도를 EKF가 적분해서 추정합니다.
- 차동 구동 로봇은 옆으로 움직이지 않아 Y 선속도가 거의 0이므로, 이 값을 쓰면 "옆으로는 안 움직인다"는 제약이 들어갑니다.

7번은 EKF 노드가 설정을 읽고 실행되는 단계까지 확인했습니다. 코드상 EKF 노드에 `use_sim_time`이 없고, Gazebo DiffDrive와 EKF가 같은 `odom → base_footprint` TF를 함께 발행하는 상태라, 융합 결과로 SLAM을 했다고 보기는 어렵습니다(실습 제출물이라 수정하지 않음).

### 4. 8_custom_config

파일을 패키지로 복사하고 launch가 복사본을 읽게 연결했습니다.

<p>
  <img src="./pictures/model.sdf.png" alt="시스템 model.sdf 편집" width="80%">
</p>

시스템 경로에 있는 로봇 모델 파일 `model.sdf`를 관리자 권한(`sudo`)으로 열어 직접 고치는 명령으로, 8번에서는 이 방식 대신 패키지 안의 복사본을 읽게 바꿨습니다.

#### SLAM Toolbox 스캔 매칭 주기 조정

| 파라미터 | 원본 | 수정 | 의미 |
|---|---|---|---|
| `minimum_time_interval` | 0.5 | 0.1 | 스캔을 처리하는 최소 시간 간격 (s) |
| `minimum_travel_distance` | 0.5 | 0.05 | 이만큼 이동해야 새 스캔 반영 (m) |
| `minimum_travel_heading` | 0.5 | 0.05 | 이만큼 회전해야 새 스캔 반영 (rad) |

원본은 0.5 m 또는 약 28.6°를 움직여야 새 스캔을 반영하고, 그 사이는 오도메트리만으로 위치를 추정합니다. 5 cm, 약 2.9°마다 반영하게 줄여 보정을 더 자주 하는 대신 계산량이 늘어납니다.

### 5. 지도 저장과 AMCL 위치 추정

1. SLAM 실행 중에 `map_saver_cli`로 지도 저장 (`.pgm` 지도 이미지 + `.yaml` 설명서)
2. SLAM을 끄고 `nav2_bringup`에 저장한 지도를 넘겨 실행 (`map_server`가 지도 발행, AMCL이 위치 추정)
3. RViz `2D Pose Estimate`로 초기 위치를 준 뒤 ParticleCloud(`/particle_cloud`), PoseWithCovariance(`/amcl_pose`) 확인

## 결과 분석

### 실행 환경

- 수업 PC, `ROS_DOMAIN_ID=9`
- SLAM, AMCL: `turtlebot3_world` (육각형 외벽 + 원기둥 9개), 커스텀 월드: `custom_world.world`

### SLAM 지도 위 AMCL 위치 추정

<p>
  <img src="./pictures/02.rviz.png" alt="AMCL 위치 추정" width="90%">
</p>

- Gazebo의 `turtlebot3_world`와 RViz 지도가 같은 육각형 외벽과 원기둥 9개로 나타납니다. 검은색은 점유, 밝은 회색은 빈 공간, 바깥의 어두운 회색은 관측하지 않은 영역입니다.
- 분홍색 타원은 `/amcl_pose`의 위치 공분산, 노란 부채꼴은 방향(yaw)의 불확실성입니다. 타원이 한쪽으로 길게 늘어져 있어 그 방향의 위치가 덜 확실합니다.
- 로봇 주변에 빨간 점이 모여 있고 지도 곳곳에도 흩어져 있는데, ParticleCloud와 LaserScan이 비슷한 색이라 흩어진 점이 파티클인지 스캔 점인지는 이 화면만으로 구분하기 어렵습니다.

### RViz에서 지도와 파티클이 보이게 한 설정

<p>
  <img src="./pictures/map_topic.png" alt="Map 디스플레이 QoS" width="49%">
  <img src="./pictures/PC_PWC_topic.png" alt="ParticleCloud와 PoseWithCovariance" width="49%">
</p>

- `/map`은 Durability `Transient Local`로 구독해야 보였습니다. `map_server`는 지도를 한 번만 발행하고 보관하므로, Volatile로 구독하면 RViz를 나중에 켰을 때 지도를 받지 못합니다.
- 지도는 112 × 103칸, 0.05 m라 약 5.60 m × 5.15 m이고, Position (−0.946, −2.074)은 왼쪽 아래 칸의 좌표(yaml의 `origin`)입니다.
- ParticleCloud는 Reliability를 Best Effort로 맞춰야 나왔습니다. 구독 쪽이 발행 쪽보다 엄격한 QoS를 요구하면 연결되지 않기 때문입니다.

### LiDAR 노이즈 설정 단계의 SLAM 화면

<p>
  <img src="./pictures/lidar_0.01.png" alt="LiDAR 노이즈 설정 단계 SLAM" width="90%">
</p>

- 가이드의 "LiDAR 노이즈 수정" 단계(LiDAR `<noise>` 표준편차 `0.01`)에서 SLAM을 실행한 화면입니다. 02.rviz.png와 같은 월드인데 외벽과 원기둥 윤곽이 뭉개지고 점이 넓게 흩어져, 스캔 매칭이 위치를 제대로 맞추지 못한 상태입니다.
- 이 화면만으로 원인을 하나로 정할 수는 없습니다. SLAM 실패 원인(센서 오차, 고속 회전, 오도메트리 노이즈)이 모두 후보이고, 노이즈와 주행 속도를 하나씩 바꿔 비교해야 가릴 수 있습니다(추론).

### 커스텀 월드

<p>
  <img src="./pictures/custom_world.png" alt="custom_world.world" width="90%">
</p>

Entity Tree에 월드 파일의 모델이 모두 보이고, Source File Path가 `.../custom_world.world`라 내 패키지의 월드를 읽은 것을 확인했습니다. 각도가 다른 벽과 크기가 다른 원기둥이 있어 `turtlebot3_world`보다 대칭이 적고, 그만큼 스캔 매칭이 위치를 헷갈릴 가능성이 줄어듭니다.

## 실행 방법

### 빌드

`5_slam`, `6_gazebo`, `7_sensor_fusion`, `8_custom_config`와 261128의 `3_lidar`를 `colcon_ws/src/`에 넣습니다. RViz에 RobotModel, LaserScan, TF, Map을 추가한 설정을 `~/.rviz2/02.rviz`로 저장해 둡니다.

```bash
cd ~/robot_navigation/colcon_ws
colcon build
source install/setup.bash
export ROS_DOMAIN_ID=9
```

### 패키지별 실행

```bash
ros2 launch 5_slam my_slam.launch.py                     # SLAM (주행: simple_yaw_oa_back)
ros2 run 5_slam random_motion                            # 무작위 주행 (simple_yaw_oa_back을 끄고)

export TURTLEBOT3_MODEL=burger                           # 6번 launch는 모델 변수를 설정하지 않음
ros2 launch 6_gazebo my_world.launch.py                  # 커스텀 월드

ros2 launch 7_sensor_fusion sensor_fusion_slam.launch.py # SLAM + EKF
ros2 topic echo /odometry/filtered --once                # EKF 출력 확인

ros2 launch 8_custom_config custom_slam.launch.py        # 내 패키지 설정으로 SLAM
ros2 param get /slam_toolbox minimum_travel_distance     # 0.05가 나오면 내 yaml 적용
```

### 지도 저장과 AMCL 위치 추정

```bash
# SLAM 실행 중에 지도 저장
mkdir -p ~/robot_navigation/colcon_ws/map
ros2 run nav2_map_server map_saver_cli -f ~/robot_navigation/colcon_ws/map/world_map

# SLAM을 끄고 월드만 다시 띄운 뒤 Nav2 실행
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
ros2 launch nav2_bringup bringup_launch.py \
  map:=$HOME/robot_navigation/colcon_ws/map/world_map.yaml use_sim_time:=true
rviz2
```

RViz 설정
1. Fixed Frame `map`, Map(`/map`)의 Durability `Transient Local`
2. `2D Pose Estimate`로 Gazebo 속 로봇 위치와 방향에 맞게 초기 위치 지정
3. Add → By topic → `/particle_cloud`(ParticleCloud, Reliability `Best Effort`), `/amcl_pose`(PoseWithCovariance)

## 배운 이론 정리

> 수업 필기 원본(Notion): [4주차 토요일 정리](https://app.notion.com/p/4-42db0f384e6d808ebf21f47ac1dca788)

### 이번 실습에 사용한 이론

- Occupancy Grid Map, 지도 파일 형식: SLAM Toolbox 지도, `map_saver_cli`, `nav2_bringup map:=`
- SLAM Cycle, SLAM 실패 원인: `minimum_travel_*` 수정, lidar_0.01.png 분석
- 센서 퓨전, EKF와 AMCL의 관계: `ekf.yaml`의 센서 선택과 `world_frame: odom`
- Config 파일 관리: 8번 패키지의 경로 연결

### SLAM

**위치를 알려면 지도가 필요하고, 지도를 작성하려면 위치가 필요하다.**

### SLAM : Mapping

- Occupancy Grid Map : 지도를 Grid로 나눠 각 칸(cell) 정의
  - Free (빈공간)
  - Occupied (장애물)
  - Unknown (미관측 / 데이터 부족)
- Occupancy Grid의 Cell
  - 현실 : 거리 (m)
  - 지도 : 픽셀
- **배열은 곧 이미지이다** → 칸마다 값이 들어간 2차원 배열을 그대로 흑백 이미지(`.pgm`)로 저장

#### 각 칸은 어떻게 계산하는가?

- **베이즈 정리**로 구한다 → 베이즈 정리를 사용한 모든 모델은 베이지안 모델
- MECE (Mutually Exclusive & Collectively Exhaustive): occ와 free는 서로 겹치지 않고, 합치면 전부 → P(occ | hit) + P(free | hit) = 1
- 처음에는 모르므로 P(occ) = 0.5에서 시작

```text
P(occ | hit) = P(hit | occ) × P(occ | prev_z) / P(hit | prev_z)
P(hit)       = P(hit | occ) P(occ) + P(hit | free) P(free)
```

- e.g. P(hit | occ) = 0.8, P(hit | free) = 0.02
  - 1번째 hit: 0.8 × 0.5 / (0.8 × 0.5 + 0.02 × 0.5) = 0.9756
  - 2번째 hit: 0.8 × 0.9756 / (0.8 × 0.9756 + 0.02 × 0.0244) = 0.9994
  - hit가 반복될수록 1에 가까워짐 → 노이즈 한 번으로 바로 장애물이 되지 않음

#### Occupancy 데이터 관리

| 방식 | 장점 | 단점 |
|---|---|---|
| 확률값 보존 (0 ~ 1) | 원본 정보 직관적인 보존 | 고정밀도 실수의 데이터 부담, Underflow 위험 |
| Log Space 변환 (−∞ ~ 0) | Underflow 방지, 작은 확률 안정적 표현, Throughput 향상 | |
| 정수형 Scaling (0 ~ 100) | 8비트라 매우 가벼움, 효율적 관리, 연산 단순화 | 정밀도 손실 |
| **Trinary (0 / 100 / −1)** | 센서 노이즈 제거 (강제 영역 분리), 고속 판별 | 정보 유실 (분석, 디버깅 불가능) |

- 0 / 100 / −1을 쓰는 이유 → 8비트 안에 들어오게 하기 위해서
- **우리가 하는 것은 분류 문제** → 칸마다 확률을 남기는 게 아니라 Free / Occupied / Unknown 중 하나로 나눔

#### Map 파일 데이터 형식

- `map.pgm` : grayscale 지도 이미지
- `map.yaml` : 맵 설명서

| 항목 | 의미 |
|---|---|
| `image` | 연결된 pgm 파일 |
| `mode` | Trinary |
| `resolution` | 픽셀 한 개의 실제 크기 (m/pixel) |
| `origin` | 지도 왼쪽 아래 픽셀을 `map` 프레임의 어디에 둘지 (x, y, yaw) → 약간 TF 느낌 |
| `negate` | 색 반전 |
| **`occupied_thresh`**, **`free_thresh`** | 점유 확률이 앞 값보다 크면 Occupied, 뒤 값보다 작으면 Free, 사이는 Unknown |

### SLAM : Cycle

- 시뮬레이션 주요 전제
  - Kidnapped Robot Problem은 다루지 않음
  - 이동의 연속성 (순간이동 없음)
  - 초기 위치와 방향을 아는 상태로 시작
  - Odometry만으로도 위치 추정 가능
- **Prediction & Update Cycle**: Odometry로 자세를 빠르게 예측(약 30 Hz)하고, LiDAR 스캔을 지도에 맞춰(Scan-to-Map) 느리게 보정(1 ~ 10 Hz)하는 과정을 반복
- **Simultaneous** Localization And Mapping
  - 현재 틱에서 Mapping과 Localization이 **동시에** 돌아가야 함
  - 진짜로 동시에 일어나는 건 아니고, **한 사이클 안에서 완료**된다는 뜻
- 예측은 빠르게, 보정은 느리게 → 261129 TF 트리에서도 `odom → base_footprint` 50.2 Hz, `map → odom` 5.2 Hz

### SLAM : Failure

| 실패 원인 | 이유 |
|---|---|
| **대칭 구조** | 다른 위치에서 같은 스캔 모양이 나와 위치를 헷갈림 |
| 고속 주행, 고속 회전 | 스캔 사이 이동이 커서 겹치는 부분이 줄고, 방향 오차가 위치 오차로 커짐 |
| 센서 (LiDAR, IMU 등) 오차 | 같은 벽이 다른 거리로 찍힘 |
| Odometry (encoder) 노이즈 | 스캔 매칭의 초기값이 나빠짐 |

- 해결법: 랜드마크 배치, 초기 위치 설정

### Frontend / Backend

- **Frontend**
  - 그래프 구축, 센서 처리
  - 로봇 위치 추정 (LiDAR / GNSS) + Pose 추정 (IMU) + 랜드마크 추정 + odometry (encoder)
  - Scan Matching, ICP, NDT (Normal Distribution Transform)
- **Backend**
  - 그래프 최적화
  - Loop Closure (왜곡된 지도 → 정상 지도)
- **Robot Factor Graph** → SLAM의 Localization & Optimization 문제를 그래프 형태로 표현 / 해결하는 수학 모델
  - State (Node) : Robot Pose, Landmark
  - Factor (Edge) : Motion (연속한 두 자세 사이 이동), Observation (자세에서 랜드마크를 본 관측)
  - 모든 Factor의 오차 합이 가장 작아지도록 Node 값을 조정
- **Loop Closure** : 이미 지나간 곳을 다시 알아보면 "지금 자세와 예전 자세가 가깝다"는 Factor가 생기고, 그래프 전체를 다시 최적화 → 쌓인 drift가 경로 전체에 나눠져 보정

### Sensor Fusion

- 센서는 정확하지 않다 → 센서 데이터 = 관측값 ≠ 진실 (ground truth)

| 센서 | 역할 | 특징 |
|---|---|---|
| LiDAR | 주변 구조 파악 | 정확한 거리 / 누적 위치 없음 |
| Odom | 이동 추적 | 부드러운 Tracking / drift 발생 |
| IMU | 순간 변화 | 빠른 반응 / bias 존재 |

- 센서 융합의 목적
  - 각 센서의 약점을 서로 보완
  - 믿을 수 있는 정보만 가중 평균
- **IMU + Odometry + LiDAR (+ GNSS) → Best Estimate Pose**

### EKF / AMCL

#### KF vs EKF

- KF : 선형 & 가우시안 추정 (e.g. x = v t)
- EKF : 비선형 모델을 현재 추정값 근처에서 **미분해 선형화(Jacobian)** 한 뒤 칼만 필터 공식 적용
  - e.g. xₜ = xₜ₋₁ + vₜ cos θ, yₜ = yₜ₋₁ + vₜ sin θ → 차동 구동 로봇은 방향에 따라 cos, sin이 들어가 비선형
- Prediction (운동 모델로 예측, 불확실성 커짐) → Update (측정과 예측의 차이로 보정, 불확실성 줄어듦)

#### EKF와 AMCL의 관계

| | EKF | AMCL |
|---|---|---|
| 주기 | 30 Hz ~ 100 Hz | 1 Hz ~ 5 Hz |
| 하는 일 | 실시간으로 미세한 변화 반영 | LiDAR 데이터를 맵과 대조 |
| 부담 | 가벼움 | 대규모 연산 = CPU 부담 |
| 발행 TF | `odom → base_footprint` | `map → odom` |

- 경쟁이 아니라 역할 분담: EKF가 빠르고 부드러운 `odom`을, AMCL(또는 SLAM)이 느리게 drift를 보정
- 같은 TF를 둘 이상의 노드가 발행하면 안 됨 → EKF를 쓰려면 Gazebo의 Odom TF 발행을 꺼야 함

### 실습에서 정리한 것: Config 파일 관리

- apt로 설치한 파일은 `/opt/ros/jazzy/share/<패키지>/`에 있음 → 직접 고치면 모든 실습에 영향, 레포에 안 남음 (고칠 때는 `.backup`으로 백업 후 복구)
- 내 패키지로 가져오기: 복사 → launch의 `get_package_share_directory`를 내 패키지로 → `setup.py` `data_files` 등록 → `colcon build`
- **복사만 하고 경로를 안 바꾸면 여전히 시스템 파일을 읽음** (8번 bridge yaml이 그 예)
