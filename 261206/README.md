# 261206 실습 정리

## 실습 과정 및 결과

전날 만든 지도로 Nav2를 실행하니 경로(`/plan`)는 생기는데 로봇이 움직이지 않았고, Nav2의 `Twist`와 bridge의 `TwistStamped`가 다른 것을 확인했습니다. 이를 고치려고 `9_navigation`을 만들어 8번의 월드 launch, spawn launch, bridge yaml, 로봇 모델을 가져와 참조 경로를 9번으로 바꾸고, bridge의 `/cmd_vel` 타입을 `Twist`로 수정했습니다. 커스텀 월드에서 목표 주행을 확인했고, 초기 위치를 일부러 틀리게 줘서 회전, 후진 같은 복구 동작도 봤습니다.

다음으로 Costmap을 배우고 `10_costmap`을 만들었습니다. `nav2_bringup`의 launch와 파라미터를 복사해 내 yaml을 읽게 연결하고, 9번 월드 위에서 실행해 Global, Local Costmap을 RViz에 겹쳐 띄웠습니다. `robot_radius`, `inflation_radius`, `resolution`을 바꿔 보고, Gazebo에 물체를 놓아 Obstacle Layer에만 반영되는 것도 확인했습니다. 이론으로는 Nav2 구조와 Lifecycle, Costmap, Global Planner(Dijkstra, A*), Frontier Exploration, Local Planner와 Look-ahead, DWA, TEB, MPPI와 MPPI Critic, FSM과 Behavior Tree를 배웠습니다.

## 파일 구조

```text
261206/
├── README.md
├── pictures/
│   ├── nav2_bringup.png                      # 저장한 지도로 nav2_bringup 실행 명령
│   ├── nav2_bringup_02.png                   # nav2_bringup의 launch, params를 10_costmap으로 복사
│   ├── lifecycle_active.png                  # Nav2 서버 4개 lifecycle 상태
│   └── costmap_mac.png                       # 맥북 UTM 재실행: Global, Local Costmap
├── videos/
│   └── nav2_costmap_mac.mp4                  # 맥북 UTM 재실행: Goal까지 주행
├── 9_navigation/                             # ament_python 패키지
│   ├── config/turtlebot3_burger_bridge.yaml  # /cmd_vel 타입 TwistStamped → Twist
│   ├── launch/
│   │   ├── my_nav_world.launch.py            # 커스텀 월드 + 내 spawn launch
│   │   └── spawn_my_burger_edit.launch.py    # 내 패키지의 model.sdf와 bridge yaml 사용
│   └── models/turtlebot3_burger/             # model.sdf(시스템 원본과 동일), model-1_4.sdf, model.config
└── 10_costmap/
    ├── config/nav2_params.yaml               # Nav2 전체 파라미터 (global robot_radius 수정)
    └── launch/nav_bringup_costmap.launch.py  # bringup_launch.py 복사본, 내 yaml을 기본값으로
```

## 실습 환경 및 의존성

- Ubuntu 24.04 (Noble), ROS2 Jazzy, Gazebo, RViz2
- `turtlebot3_gazebo`, `ros_gz_sim`, `ros_gz_bridge`, `nav2_bringup`, `nav2_rviz_plugins`
- `TURTLEBOT3_MODEL=burger`
- 지도는 `world_map.yaml`과 `custom_world.yaml` 사용
- 수업 환경 `ROS_DOMAIN_ID=9`

## 구현 결과

### 1. 9_navigation: Nav2 속도 명령으로 로봇 움직이기

| 파일 | 원본 | 바꾼 내용 |
|---|---|---|
| `my_nav_world.launch.py` (원본 `turtlebot3_world.launch.py`) | 월드, spawn launch를 `turtlebot3_gazebo`에서 읽음 | 월드 `6_gazebo/worlds/custom_world.world`, spawn `9_navigation/launch/spawn_my_burger_edit.launch.py` |
| `spawn_my_burger_edit.launch.py` (원본 `spawn_turtlebot3.launch.py`) | 모델, bridge를 `turtlebot3_gazebo`에서 읽음 | `9_navigation/models/...`, `9_navigation/config/...` |
| `turtlebot3_burger_bridge.yaml` | `/cmd_vel` 타입 `TwistStamped` | `Twist` |

```yaml
- ros_topic_name: "cmd_vel"
  gz_topic_name: "cmd_vel"
  ros_type_name: "geometry_msgs/msg/Twist"   # TwistStamped → Twist
  gz_type_name: "gz.msgs.Twist"
  direction: ROS_TO_GZ
```

- ROS2 토픽은 이름과 타입이 모두 같아야 연결됩니다. Jazzy의 Nav2는 `enable_stamped_cmd_vel` 기본값이 `false`라 `Twist`를 발행하는데, TurtleBot3 Jazzy bridge는 `TwistStamped`를 기다려서 메시지가 전달되지 않았습니다.
- 8번은 bridge yaml을 복사만 하고 spawn launch가 시스템 경로를 읽었습니다. 9번에서 bridge 경로까지 바꿔야 타입 수정이 실제로 적용됩니다.
- bridge는 `/clock`, `/odom`, `/tf`, `/scan`, `/imu`, `/joint_states`를 Gazebo → ROS로, `/cmd_vel`을 ROS → Gazebo로 연결합니다.

### 2. 10_costmap: 내 파라미터로 Nav2 실행

<p>
  <img src="./pictures/nav2_bringup_02.png" alt="nav2_bringup 파일 복사" width="80%">
</p>

- `nav2_bringup`의 원본 launch 파일과 파라미터 파일을 `10_costmap`의 `launch/`, `config/`로 복사하는 명령으로, 이 launch 파일을 바탕으로 `nav_bringup_costmap.launch.py`를 만들었습니다.

- `nav_bringup_costmap.launch.py`는 원본 `bringup_launch.py`에서 3곳을 바꿨습니다.

```python
bringup_dir2 = get_package_share_directory('10_costmap')     # 추가

declare_use_sim_time_cmd = DeclareLaunchArgument(
    'use_sim_time', default_value='true', ...)               # 원본 'false'

declare_params_file_cmd = DeclareLaunchArgument(
    'params_file',
    default_value=os.path.join(bringup_dir2, 'config', 'nav2_params.yaml'), ...)  # 원본 bringup_dir/params
```

- 하위 launch(`localization_launch.py`, `navigation_launch.py`)는 원본을 그대로 쓰고 `params_file`만 내 yaml로 넘기므로, 노드 구성은 같고 파라미터만 바뀝니다.
- `slam` 인자가 False(기본)이면 map_server + AMCL, True면 SLAM Toolbox를 실행합니다. `map` 기본값은 비어 있어 실행할 때 넘겨야 합니다.
- `use_sim_time`은 첫 제출(12/6 18:26) 뒤 별도 커밋(18:37)으로 고쳤습니다(결과 분석 참고).

`nav2_params.yaml`은 Nav2 Jazzy 원본과 비교해 global costmap의 `robot_radius`(0.22 → 0.5)와 주석만 다릅니다. 수업 중 바꿔 본 `inflation_radius`, `use_astar` 등은 실행 중 `ros2 param set`으로만 바꿔서 yaml에 남아 있지 않습니다.

| 서버 | 주요 설정 | 의미 |
|---|---|---|
| global_costmap | static, obstacle, inflation / `robot_radius` 0.5, `inflation_radius` 0.7 / 1 Hz | `map` 기준, 지도 전체 |
| local_costmap | voxel, inflation / `robot_radius` 0.22, `inflation_radius` 0.70 / 5 Hz | `odom` 기준 3 m × 3 m rolling window (static_layer는 정의만 있고 plugins에 없음) |
| planner_server | NavfnPlanner, `use_astar: false`, `tolerance` 0.5, `allow_unknown` true | Dijkstra로 전역 경로 |
| controller_server | 20 Hz, MPPIController (`batch_size` 2000, `time_steps` 56, `model_dt` 0.05) | 2.8초 앞까지 예측, 10초에 0.5 m 못 가면 진행 실패 |
| amcl | 파티클 500 ~ 2000, `update_min_d` 0.25 m, `update_min_a` 0.2 rad | 이만큼 움직여야 필터 갱신 |

속도 명령은 아래 순서로 로봇까지 갑니다. 

```text
controller_server (MPPI) → /cmd_vel_nav → velocity_smoother → /cmd_vel_smoothed → collision_monitor → /cmd_vel → ros_gz_bridge → DiffDrive
```

### 3. Lifecycle 확인

<p>
  <img src="./pictures/lifecycle_active.png" alt="lifecycle active" width="60%">
</p>

`bt_navigator`, `planner_server`, `controller_server`, `behavior_server`가 모두 `active [3]`입니다. 프로세스가 떠 있어도 Active가 아니면 목표를 받지 않으며, `autostart:=true`(기본값)이면 lifecycle manager가 configure와 activate를 자동으로 실행합니다.

## 결과 분석

### 실행 환경

- 수업 PC (x86 노트북), 맥북 UTM 가상머신 (QEMU, ARM64, Ubuntu 24.04)
- 지도: `world_map.yaml`(기본 월드), 강사님 제공 `custom_world.yaml`

<p>
  <img src="./pictures/nav2_bringup.png" alt="nav2_bringup 실행 명령" width="90%">
</p>

- SLAM으로 저장한 `world_map.yaml`을 지도로 넘겨 Nav2 전체(map_server, AMCL, planner, controller 등)를 실행하는 명령입니다.

### /cmd_vel 타입 불일치

- `/plan`이 생긴다는 것은 지도, AMCL, planner까지 정상이라는 뜻이라, 문제를 controller 뒤쪽으로 좁힐 수 있었습니다. 발행자와 구독자는 둘 다 있었지만 타입이 달랐습니다.
- bridge를 `Twist`로 바꾼 뒤 로봇이 경로를 따라 움직였습니다.

### use_sim_time 기본값 수정

- 10번을 처음 제출한 뒤 Goal을 줘도 로봇이 움직이지 않았고, Nav2 로그에 `TF_OLD_DATA`가 두 시각으로 번갈아 찍혔으며 Gazebo 로그에 `Found additional publishers on /clock`이 있었습니다.
- 원인 후보는 이전 실습의 Gazebo가 남아 시뮬레이션이 두 개인 것과, launch의 `use_sim_time` 기본값이 `false`인 것이었습니다(추론). 뒤의 것은 코드로 확인되어 `true`로 고쳤습니다(9번은 명령에 `use_sim_time:=true`를 붙였지만 10번은 인자 없이 실행하면 기본값을 따름).

### 코스트맵 수치 해석

Inflation Layer 비용은 장애물과의 거리 d에 따라 정해집니다(Nav2 `inflation_layer`).

```text
d = 0                 → 254 (LETHAL)
d ≤ robot_radius      → 253 (INSCRIBED)
d ≤ inflation_radius  → 252 × exp(−cost_scaling_factor × (d − robot_radius))
그 밖                  → 0
```

| 거리 d (m) | 0.22 | 0.30 | 0.40 | 0.50 | 0.60 | 0.70 | 0.70 초과 |
|---|---|---|---|---|---|---|---|
| Local (0.22 / 0.70) | 253 | 198 | 147 | 109 | 81 | 60 | 0 |
| Global (0.5 / 0.7) | 253 | 253 | 253 | 253 | 187 | 138 | 0 |

- **Global 팽창 구간이 0.2 m뿐**: 253에서 138까지 내려가다 0.7 m를 넘으면 0으로 떨어져, 통로 한가운데를 고르게 하는 완만한 경사가 거의 없습니다.
- **좁은 통로가 막힘**: 장애물에서 0.5 m 안쪽이 모두 253이라, 폭 약 1.0 m보다 좁은 통로는 전역 경로에서 지나갈 수 없습니다.
- **Gazebo에 물체를 놓았을 때**: 저장한 지도에 없으므로 static layer에는 없고 obstacle/voxel layer에만 나타나며, 치우면 clearing으로 지워집니다.
- **global resolution**: 바꿔도 RViz에서 차이가 보이지 않았고, 원인은 확인하지 못했습니다.

### 맥북 UTM 재실행 화면 (12/7)

<p>
  <img src="./pictures/costmap_mac.png" alt="맥북 UTM Global, Local Costmap" width="90%">
</p>

**Goal까지 주행** (`videos/nav2_costmap_mac.mp4`, 24초)

https://github.com/user-attachments/assets/86d3be26-8262-4393-8740-50070befffd1

- **색 읽는 법** (Color Scheme `costmap`): 하늘색은 253(INSCRIBED), 진한 보라색은 254(LETHAL), 분홍에서 옅어지는 부분은 팽창 구역, 아래 지도가 보이는 회색 칸은 비용 0입니다.
- **하늘색 띠가 두꺼움**: 벽과 원기둥마다 하늘색 띠가 넓고 회색 영역은 방 가운데에만 남아, global `robot_radius: 0.5`의 결과로 보입니다. 분홍색 팽창 구역이 얇은 것도 팽창 구간이 0.2 m뿐이기 때문입니다.
- **초록 원**: Polygon으로 띄운 footprint로, 지도와 비교하면 지름이 약 1 m라 global footprint(반지름 0.5)로 보입니다(화면 비율로 본 추정).
- **Local Costmap**: 영상의 `/local_costmap/...` Map은 60 × 60칸, 0.05 m = 3 m × 3 m로 yaml의 `width: 3`, `height: 3`과 일치하고, 로봇을 따라 이동합니다(rolling window).
- **파티클**: 로봇 주변 파티클이 넓게 퍼져 있어 AMCL의 위치 후보가 아직 좁게 모이지 않은 상태입니다.

## 실행 방법

### 빌드

`9_navigation`, `10_costmap`, 261205의 `6_gazebo`를 `colcon_ws/src/`에 넣고, 지도 파일(강사님 레포 `GachonUniv-Robotics`의 `sample_code/ROS/map/custom_world.yaml`, `.pgm`)을 `~/robot_navigation/colcon_ws/map/`에 둡니다.

```bash
cd ~/robot_navigation/colcon_ws
colcon build
source install/setup.bash
export ROS_DOMAIN_ID=9
export TURTLEBOT3_MODEL=burger
```

### 실행

```bash
# 터미널 1: Gazebo (커스텀 월드, Twist bridge)
ros2 launch 9_navigation my_nav_world.launch.py

# 터미널 2-a: 9번 실습 (nav2_bringup 원본 파라미터)
ros2 launch nav2_bringup bringup_launch.py \
  map:=$HOME/robot_navigation/colcon_ws/map/custom_world.yaml use_sim_time:=true

# 터미널 2-b: 10번 실습 (내 파라미터, use_sim_time 기본 true)
ros2 launch 10_costmap nav_bringup_costmap.launch.py \
  map:=$HOME/robot_navigation/colcon_ws/map/custom_world.yaml

# 터미널 3: RViz
rviz2
```

9번 launch는 "월드, 로봇, bridge 준비", 10번은 "수정한 파라미터로 Nav2 실행"을 맡습니다.

### RViz 설정

1. Fixed Frame `map`, Map(`/map`, Durability `Transient Local`), RobotModel, LaserScan, TF 추가
2. `2D Pose Estimate`로 Gazebo 속 로봇 위치에 맞게 초기 위치 지정 (커스텀 월드 시작 위치 (−2.0, −0.5))
3. Add → By topic → `/global_costmap/costmap`, `/local_costmap/costmap` (Color Scheme `costmap`, Alpha를 다르게)
4. `/plan`(전역 경로), MPPI 궤적을 Path로 추가해 색을 다르게
5. `2D Goal Pose`로 목표 지정

### 확인 명령

```bash
ros2 lifecycle get /controller_server            # active [3] (bt_navigator, planner_server, behavior_server도)
ros2 topic info /cmd_vel -v                      # 발행, 구독 모두 geometry_msgs/msg/Twist
ros2 topic hz /cmd_vel                           # 주행 중 controller 주기
ros2 param get /controller_server use_sim_time   # True
ros2 param set /global_costmap/global_costmap inflation_layer.inflation_radius 0.4   # 실행 중 변경 (yaml에는 저장 안 됨)
```

## 배운 이론 정리

> 수업 필기 원본(Notion): [4주차 일요일 정리](https://app.notion.com/p/4-42eb0f384e6d80aeb6a9c0dc1c2865af)

### 이번 실습에 사용한 이론

- 토픽 타입 일치: 9번 bridge의 `/cmd_vel`을 `Twist`로 수정
- Nav2 구조, Lifecycle: `nav2_bringup` 실행, `ros2 lifecycle get`
- Costmap, Global Planner, MPPI: 10번 `nav2_params.yaml`의 costmap, planner, controller 설정과 수치 해석
- use_sim_time: 10번 launch 기본값 수정

### Navigation2 (Nav2)

- 지도 위에서 장애물을 피해 목적지까지 이동하는 **자율주행 소프트웨어 패키지**
- Localization과 마찬가지로 지도를 요구
- 실시간 Localization 필요
- 정적/동적 장애물 인식/회피
- 서버들 간의 **Action 통신** & **Behavior Tree**로 작동

#### Nav2의 Action Server

| 서버 | 역할 | 하는 일 |
|---|---|---|
| Planner Server | 전체 경로 계획 | 목적지까지의 최적 경로(Global Path) 계획 |
| Controller Server | 속도 명령 계산 | Global Path를 보며 장애물을 피하는 Local Path와 속도 명령 계산 |
| Behavior Server | 위기 탈출 | Localization 실패, 고립, 경로 탐색 실패 시 회복 행동 (회전, 후진, 대기) |
| BT Navigation Server | 전체 총괄 | Behavior Tree를 읽어 Planner 호출, Controller 관리, 실패하면 Recovery |

- Action을 쓰는 이유: 주행은 오래 걸리고, 중간에 진행 상황을 받거나 취소할 수 있어야 함

### Lifecycle Nodes

- Nav2의 모든 서버들을 움직이도록 통제하는 **상태 관리 시스템**
- 안전을 위하여 순서와 전제 조건을 부여 → 프로세스가 떠 있는 것 ≠ 일할 준비가 된 것

| 상태 | 의미 |
|---|---|
| **Unconfigured** | 노드가 막 켜진 상태, 메모리에는 올라갔지만 대기 |
| **Inactive** | 설정 파일을 읽어 메모리를 할당받음, 아직 데이터를 주고받지 않음 |
| **Active** | 네비게이션 작동, 토픽을 Publish/Subscribe 하며 경로 계산과 로봇 제어 |
| **Finalized** | 안전하게 종료되기 직전, 사용하던 자원 반납 |

- 상태를 바꾸는 명령어 (Transition)
  - Configure (설정) : Unconfigured → Inactive
  - Activate (활성화) : Inactive → Active
  - Deactivate (비활성화) : Active → Inactive
  - Cleanup (정리) : Inactive → Unconfigured
  - Shutdown (종료) : → Finalized
  - Destroy (소멸) : 노드 소멸
- 로봇이 안 움직일 때 확인한 명령

```bash
ros2 topic list
ros2 topic info /cmd_vel
ros2 topic info /cmd_vel -v    # 발행, 구독 노드와 메시지 타입까지 확인
```

### 계획 Planning

- 인지 정보를 기반으로 환경 상황 분석
- 주어진 목표에 따른 행동 계획 수립
- 목적지까지의 최적 경로 생성
- 환경 변화에 따른 계획의 실시간 갱신

#### 용어 정리

| 용어 | 의미 |
|---|---|
| Global Planner | 시작점에서 목표점까지 가기 위해 경로를 계산하는 시스템/모듈 |
| Global Path | Global Planner가 계산한 시작점에서 목표점까지의 전체 이동 경로 |
| Local Planner / Controller | 현재 위치와 주변 환경을 고려하여 가까운 구간에서 움직임을 계산, 제어하는 시스템 |
| Local Path | Local Planner/Controller가 현재 움직임을 제어하기 위해 사용하는 가까운 구간의 경로 |

#### Costmap (비용 지도)

- 안전하게 경로를 계획할 수 있도록 주변 환경 정보를 2차원 격자(grid) 형태로 **수치화**한 지도
- Occupancy Grid Map은 장애물 여부만 표시(trinary) → 충돌 여부는 **로봇 크기 필수**
- 각 칸 1 byte (0 ~ 255)

| 값 | 이름 | 의미 |
|---|---|---|
| 255 | NO_INFORMATION | 알 수 없는 영역 (미관측 / 데이터 부족) |
| 254 | LETHAL_OBSTACLE | 실제 장애물, 닿으면 충돌 |
| 253 | INSCRIBED_INFLATED_OBSTACLE | 장애물은 아니지만 로봇 중심이 들어오면 충돌하는 칸 (장애물에서 로봇 반지름 이내) |
| 1 ~ 252 | Traversable / Inflation Area | 장애물 주변으로 갈수록 점수가 높아지는 팽창 구역 |
| 0 | FREE_SPACE | 장애물이 전혀 없고 안전하게 최고 속도로 달릴 수 있는 공간 |

| 레이어 | 역할 |
|---|---|
| Static Layer | 주행 중에 변하지 않는 부동의 구조물 표현 (SLAM으로 만든 지도) |
| Obstacle Layer | 센서 측정값 실시간 반영 (Marking, Clearing), Voxel Layer는 3D 확장 |
| Inflation Layer | 앞선 레이어들이 결합된 지도 위에 로봇의 크기를 반영 |

- Inflation 비용: `252 × exp(−cost_scaling_factor × (d − robot_radius))` (`robot_radius` < d ≤ `inflation_radius`)

| | Global Costmap | Local Costmap |
|---|---|---|
| 범위 | 지도 전체 | 로봇 중심 작은 사각형 (rolling window) |
| 기준 프레임 | map | odom (로봇을 따라 이동) |
| 용도 | Global Path | 장애물 회피 경로와 속도 명령 |

#### Global Planner

- Global Costmap 기반으로 전체 경로 계획
- 연산량이 많기 때문에 최초 한 번, 이벤트 기반, 또는 느린 주기로 계산 (~1 Hz)

| | Dijkstra | A* |
|---|---|---|
| 방식 | 출발지부터 모든 격자를 탐색 (BFS), 해당 노드까지 모든 Grid에 비용 점수 부여 | Dijkstra + Heuristic, 목적지 방향 위주로 우선 탐색 |
| 평가 | f(n) = g(n) | f(n) = g(n) + h(n) (해당 노드까지 비용 + 목적지까지 남은 거리) |
| 장점 | 무조건 최적화된 해답 | 빠른 속도, 적은 연산량, 메모리 |
| 단점 | 연산량, 메모리 | 비교적 덜 최적화된 경로 |

- h(n)은 주로 맨해튼 거리 `|Δx| + |Δy|` / 유클리드 거리 `√(Δx² + Δy²)`
- 보충: h(n)이 실제 남은 비용을 넘지 않으면 A*도 최적 경로를 보장함
- Nav2 NavFn: `use_astar: false`면 Dijkstra (이번 설정), `true`면 A*

### 행동 Action

- 계획된 경로에 따른 이동 명령 생성
- 로봇의 속도 및 방향 제어
- 주행 중 위치 및 자세 실시간 보정
- 상황 변화에 따른 로봇 동작 제어

#### Frontier Exploration 과정

1. Frontier 후보 생성 : Free Cell 주변의 Unknown Cell
2. Frontier 후보 중 목표점 선택 : 거리, 예상 cost, 새롭게 탐색할 수 있는 영역의 크기 등 기준 설립
3. 해당 목표로 Global Path 생성
4. Local Planner로 모터 제어하여 이동

#### Local Planner (Controller)

- Local Costmap 기반으로 실시간 장애물 회피 경로 계획, 빠른 주기 (20 Hz)

| 알고리즘 | 방식 | 특징 |
|---|---|---|
| DWA / DWB | 일정 시간 동안 갈 수 있는 (v, ω) 조합 샘플링 | ROS에서는 DWB를 씀. 계산이 쉽지만 greedy라 쉽게 갇힘 |
| TEB | 로봇과 waypoint를 고무줄처럼 연결 | 매끄러운 궤적, 비선형 최적화라 계산량 큼 |
| MPPI | 예측 제어 + 확률적 시뮬레이션 | **이번 Jazzy부터는 MPPI를 씀**. 먼 미래까지 보고 가중 평균으로 부드러운 주행 |

#### Look-ahead 과정

- Path는 연속 곡선이 아니라 점(waypoint) 목록 → 앞쪽 한 점을 바라보며 따라감
1. 로봇 위치 파악 : 가장 가까운 waypoint 계산 (Euclidean Distance)
2. Look-ahead Point 설정 : 직선 거리가 아닌 **경로 거리** 기준
3. Look-ahead Point를 로봇 Frame으로 변환 : x는 앞뒤 거리, y는 좌우 거리
4. 곡률 계산 : κ = 2 y_LA / (x_LA² + y_LA²) (κ > 0 좌측, κ < 0 우측, κ = 0 직선)
5. 바퀴 속도 계산 : ω = v × κ, v_r = v + ωL / 2, v_l = v − ωL / 2

#### Look-ahead Distance 조정

- 너무 긴 Look-ahead Distance
  - 경로에서 크게 벗어날 가능성
  - 급커브 구간에서 경로 안쪽을 가로지르는 현상
- 너무 짧은 Look-ahead Distance
  - 커브에서 불안정한 주행
  - 지그재그 움직임 발생
- Single Look-ahead 문제점 해결 : Look-ahead Distance 단축, Look-ahead Point 방향 검사, Adaptive Look-ahead

#### MPPI

1. 이전 최적 제어열 주변에 노이즈를 더해 `batch_size`개 후보 생성
2. 각 후보를 `time_steps` × `model_dt` 앞까지 시뮬레이션 (56 × 0.05 = 2.8초)
3. Critic으로 각 궤적의 비용 계산
4. 비용이 낮을수록 큰 가중치로 가중 평균 → 첫 명령만 실행하고 다음 주기에 반복

| 역할 | Critic (감시하는 것) |
|---|---|
| 안전, 제약 | ConstraintCritic (물리적 한계), CostCritic (Costmap 기준 안전도) |
| 목표 도달 | GoalCritic (목적지까지 거리), GoalAngleCritic (도착 시 yaw) |
| 경로 추종 | PathAlignCritic (Global Path와 일치), PathFollowCritic (Global Path와 거리), PathAngleCritic (waypoint 방향) |
| 주행 방식 | PreferForwardCritic (전진 선호) |

- 제출한 `nav2_params.yaml`에서는 PathAlignCritic의 `cost_weight`가 14.0으로 가장 크고, CostCritic은 3.81입니다.

- critic 비용 ≈ `cost_weight` × (오차)^`cost_power`, critic끼리 줄다리기 (CostCritic을 키우면 벽에서 멀어지고, PathAlignCritic을 키우면 경로에 붙음)

### Decision Making

#### Finite State Machine (FSM)

- 그래프 구조, State(상태) & Transition(전이)
- 동작 프로세스가 단순하고 순차적인 경우, 상태의 개수가 적고 서로 복잡하게 얽힐 일이 없는 경우
- 상태와 조건/전이가 늘어날수록 복잡도가 기하급수적으로 증가
- e.g. 261128 `simple_yaw_oa_back`의 MOVE / TURN / BACK

#### Behavior Tree

- 트리 구조, Node로 구성
- 다양한 조건과 예외 처리가 복잡하게 얽힌 경우 → 조건에 따라 동작을 유연하게 선택하고 실행
- 노드의 추가, 변경이 기존 로직에 미치는 영향이 적음 → 복잡한 행동과 예외 상황을 구조적으로 관리 가능
- 노드 종류
  - 실행 노드 (Leaf) : Task/Action, Condition
  - 제어 노드 : Composite (Selector, Sequence, Parallel), Decorator (Inverter, Repeater 등)
- 각 노드는 Success / Failure / Running을 반환하고, 결과는 parent로 올라감 (Tick 단위로 실행)

| 제어 노드 | [S] | [F] | 다음 Tick |
|---|---|---|---|
| Selector / Fallback | 하나라도 성공 | 전부 실패 | Running Child부터 (메모리 기반) |
| Sequence | 전부 성공 | 하나라도 실패 | Running Child부터 (메모리 기반) |
| Parallel | 성공 수 ≥ Success Count | 실패 수 ≥ Failure Count | 모든 Child 다시 실행 |
| Reactive Fallback | 하나라도 성공 | 전부 실패 | 모든 Child 다시 실행/평가 (메모리 기반 X) |
| Reactive Sequence | 전부 성공 | 하나라도 실패 | 모든 Child 다시 실행/평가 (메모리 기반 X) |
| Pipeline Sequence | Reactive Sequence와 같음 | | Running Child를 만나도 앞의 작업을 멈추지 않고 진행 |
| Recovery Node | Child #1(주 행동) 성공 | Child #2(회복) 실패, 재시도 횟수 초과 | e.g. 주행 실패 → 제자리 회전 |
| Round Robin | | | Child가 S/F를 반환하면 다음 Tick에서 다음 Child 실행 |

- Selector, Sequence 계열은 왼쪽 → 오른쪽 순서로 Child 실행, 하나라도 Running이면 [R]
- Nav2의 BT Navigator가 이 트리를 읽어 Planner, Controller, Behavior Server를 호출함
