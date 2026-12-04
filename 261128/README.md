# 261128 실습 정리

## 실습 과정 및 결과

Gazebo에서 TurtleBot3(burger) 시뮬레이션을 띄우고, RViz에 RobotModel과 LaserScan을 추가해서 로봇이 보는 LiDAR 데이터를 먼저 확인했습니다. 이후 `/scan`을 구독하고 `/cmd_vel`로 속도 명령을 발행하는 장애물 회피 노드를 세 단계로 만들었습니다.

1. `simple_oa`: 전방이 막히면 더 넓은 쪽으로 회전하는 기본 회피
2. `simple_yaw_oa`: `/odom`의 yaw를 읽어서 정해진 각도(30°)만큼 회전을 끝까지 수행하는 상태머신(MOVE / TURN)
3. `simple_yaw_oa_back`: 코너에서 회전만 반복하는 상황을 갇힘으로 판단하고, 후진 후 90° 회전하는 복구 상태(BACK)를 추가

마지막으로 센서 좌표와 로봇 좌표를 연결하는 TF의 개념(프레임 관계, Static / Dynamic, Broadcaster / Listener)을 배웠습니다.

## 파일 구조

```text
261128/
├── README.md
├── notes/                            # 손필기 노트
│   ├── 26-3-1-1.JPG
│   ├── 26-3-1-2.JPG
│   └── 26-3-1-3.JPG
├── pictures/
│   ├── blocked.png                   # 코너에 막힌 상황 (Gazebo + RViz)
│   ├── simple_yaw_oa_01.png          # simple_yaw_oa 주행 화면
│   ├── simple_yaw_oa_02.png
│   ├── simple_yaw_oa_back.png        # simple_yaw_oa_back 실행 화면
│   ├── simple_oa_mac.png             # UTM 재실행 화면 (12/3)
│   ├── simple_yaw_oa_mac.png
│   └── simple_yaw_oa_back_mac.png
└── 3_lidar/                          # ament_python 패키지
    ├── 3_lidar/
    │   ├── simple_oa.py              # 기본 장애물 회피
    │   ├── simple_yaw_oa.py          # MOVE / TURN 상태머신 (30° 회전)
    │   └── simple_yaw_oa_back.py     # MOVE / TURN / BACK (갇힘 탈출)
    ├── package.xml
    └── setup.py 외 기본 파일            # setup.cfg, resource/, test/
```

## 실습 환경 및 의존성

- Ubuntu 24.04 (Noble)
- ROS2 Jazzy
- Gazebo (gz sim), RViz2
- TurtleBot3 시뮬레이션 패키지: `turtlebot3_gazebo`, `turtlebot3_teleop`
- 로봇 모델 환경 변수: `TURTLEBOT3_MODEL=burger` (실습 PC는 `~/.bashrc`에 미리 설정되어 있음)
- rclpy, sensor_msgs, geometry_msgs, nav_msgs
- tf_transformations (`ros-jazzy-tf-transformations`, 내부적으로 transforms3d 사용)

## 구현 결과

### 데이터 흐름

```text
/scan (sensor_msgs/LaserScan) ──▶ scan_callback ──▶ /cmd_vel (geometry_msgs/TwistStamped)
/odom (nav_msgs/Odometry)     ──▶ odom_callback (현재 yaw, 위치 갱신)
```

- 타이머로 주기적으로 명령을 만드는 게 아니라, **스캔이 들어올 때마다** `scan_callback`에서 판단하고 발행합니다.
- 수업 환경의 `/cmd_vel`은 `Twist`가 아니라 `TwistStamped`라서 `ts.twist.linear.x`, `ts.twist.angular.z`처럼 한 단계 더 들어가서 값을 넣습니다.

### 공통 파라미터

| 파라미터 | 값 | 의미 |
|---|---|---|
| `front_threshold` | 0.25 m | 전방 최소거리가 이보다 작으면 막힌 것으로 판단 |
| `linear_speed` | 0.2 m/s | 전진 속도 |
| `angular_speed` | 0.5 rad/s | 회전 속도 |

### 1. simple_oa: 기본 회피

```python
left_vals = [distance for distance in scan.ranges[:31] if math.isfinite(distance)]
left_avg = sum(left_vals) / len(left_vals) if left_vals else 0.0

right_vals = [distance for distance in scan.ranges[-30:] if math.isfinite(distance)]
right_avg = sum(right_vals) / len(right_vals) if right_vals else 0.0

front_vals = left_vals + right_vals
front_min = min(front_vals) if front_vals else float('inf')

if front_min > self.front_threshold:
    ts.twist.linear.x = self.linear_speed
    ts.twist.angular.z = 0.0
else:
    ts.twist.linear.x = 0.0
    ts.twist.angular.z = self.angular_speed if left_avg > right_avg else -self.angular_speed
```

- TurtleBot3 시뮬레이션의 LaserScan은 360개 점이고, 0번이 정면이며 각도는 반시계 방향(왼쪽)으로 증가합니다.
  - `ranges[:31]` → 0°~30°, 전방 **왼쪽**
  - `ranges[-30:]` → 330°~359°, 전방 **오른쪽**
- `math.isfinite()`로 `inf`, `NaN`을 걸러낸 뒤 계산합니다.
- 값마다 용도가 다릅니다.
  - **전방 최소값** `front_min`: 한 점이라도 가까우면 위험 → 전진할지 말지 결정
  - **좌우 평균값** `left_avg`, `right_avg`: 어느 쪽이 전반적으로 더 열려 있는지 → 회전 방향 결정
- 전진할 때는 회전값을 0으로, 회전할 때는 전진값을 0으로 둬서 제자리 회전합니다.

### 2. simple_yaw_oa: MOVE / TURN 상태머신

```python
def odom_callback(self, msg: Odometry):
    q = msg.pose.pose.orientation
    quat = [q.x, q.y, q.z, q.w]
    self.current_roll, self.current_pitch, self.current_yaw = euler_from_quaternion(quat)
```

```python
if self.state == "TURN":
    angle_diff = self.normalize_angle(self.target_yaw - self.current_yaw)

    if abs(angle_diff) > self.yaw_tolerance:
        ts.twist.linear.x = 0.0
        ts.twist.angular.z = self.angular_speed * (1 if angle_diff > 0 else -1)
    else:
        self.state = "MOVE"
else:
    if front_min > self.front_threshold:
        ts.twist.linear.x = self.linear_speed
    else:
        self.state = "TURN"
        turn_dir = 1 if left_avg > right_avg else -1
        self.target_yaw = self.normalize_angle(self.current_yaw + turn_dir * self.rotation_angle)
        ts.twist.angular.z = self.angular_speed * turn_dir
```

- `/odom`의 쿼터니언을 `euler_from_quaternion()`으로 바꿔서 yaw만 사용합니다.
- 막히면 그 순간의 yaw에 ±30°(`π/6`)를 더해 `target_yaw`를 정하고, 도착할 때까지 TURN 상태를 유지합니다. 이 동안에는 좌우 비교를 다시 하지 않습니다.
- `current_yaw == target_yaw`를 기다리지 않고, 오차가 `yaw_tolerance = 0.05 rad`(약 2.9°) 안으로 들어오면 회전을 끝냅니다.
- `normalize_angle()`은 `atan2(sin, cos)`로 각도를 [−π, π] 범위로 맞춥니다. 179°에서 −179°로 가는 차이를 그냥 빼면 −358°지만, 정규화하면 +2°가 됩니다.
- 회전 방향은 `angle_diff`의 부호를 따라가서, 목표를 지나쳐도 반대로 돌아서 맞춥니다.

### 3. simple_yaw_oa_back: 갇힘 판단과 후진 복구

| 파라미터 | 값 | 의미 |
|---|---|---|
| `stuck_distance` | 0.1 m | 회전과 회전 사이에 이보다 적게 움직였으면 진전 없음 |
| `stuck_turns` | 3 | 진전 없는 회전이 이 횟수 이상이면 갇힘 |
| `back_speed` | 0.1 m/s | 후진 속도 |
| `back_distance` | 0.15 m | 후진 거리 상한 |
| `rear_threshold` | 0.2 m | 뒤쪽이 이보다 가까우면 후진 중단 |
| `escape_angle` | π/2 (90°) | 후진 후 회전 각도 |

#### 갇힘 판단

```python
if prev_state == "MOVE" and self.state == "TURN":
    moved = math.sqrt((self.current_x - self.last_turn_x) ** 2 + (self.current_y - self.last_turn_y) ** 2)

    if moved < self.stuck_distance:
        self.turn_count += 1
    else:
        self.turn_count = 0

    self.last_turn_x = self.current_x
    self.last_turn_y = self.current_y

    if self.turn_count >= self.stuck_turns:
        self.state = "BACK"
```

- MOVE → TURN으로 바뀔 때마다, 직전 회전을 시작한 위치에서 얼마나 움직였는지 `/odom`의 위치로 계산합니다.
- 10 cm도 못 가고 또 회전하는 일이 3번 연속 생기면, 코너에서 회전만 반복하는 상황으로 보고 BACK으로 넘어갑니다.
- 충분히 움직였으면 카운트를 0으로 초기화해서, 정상 주행 중의 회전은 갇힘으로 세지 않습니다.

#### 후진과 종료 조건

```python
if self.state == "BACK":
    rear_vals = [distance for distance in scan.ranges[150:211] if math.isfinite(distance)]
    rear_min = min(rear_vals) if rear_vals else float('inf')

    back_dist = math.sqrt((self.current_x - self.last_turn_x) ** 2 + (self.current_y - self.last_turn_y) ** 2)

    if back_dist < self.back_distance and rear_min > self.rear_threshold:
        ts.twist.linear.x = -self.back_speed
    else:
        self.state = "TURN"
        self.turn_count = 0
        turn_dir = 1 if left_avg > right_avg else -1
        self.target_yaw = self.normalize_angle(self.current_yaw + turn_dir * self.escape_angle)
```

- 후진 중에는 `ranges[150:211]`(150°~210°, 로봇 뒤쪽 ±30°)를 확인해서, 뒤에 장애물이 0.2 m 안에 있으면 바로 멈춥니다.
- 후진 거리는 0.15 m로 상한을 둬서 계속 뒤로 가지 않게 했습니다.
- 후진이 끝나면 기존 30°보다 큰 90°를 넓은 쪽으로 돌고, 카운트를 초기화한 뒤 다시 TURN → MOVE 흐름으로 돌아갑니다.

## 결과 분석

### 실행 환경

- 월드: `turtlebot3_dqn_stage4` (`simple_yaw_oa_back` 사진만 11/29에 `turtlebot3_dqn_stage2`에서 촬영)
- 관찰 방법: Gazebo 화면 육안 관찰
- 재실행 환경: 맥북 UTM (Ubuntu 24.04 ARM64), 같은 코드와 월드 사용
- 관찰 시간: 노드별 약 2분

### 코너에 막힌 상황

<p>
  <img src="./pictures/blocked.png" alt="코너에 막힌 상황" width="80%">
</p>

RViz의 Fixed Frame은 아직 `map` 프레임이 없어서 `base_footprint`로 두었고, LaserScan(`/scan`)이 로봇 주변 벽 모양으로 표시됩니다. 위 화면은 로봇이 코너에 들어간 상황으로, 스캔이 로봇 앞에서 V자로 꺾여 있어 왼쪽과 오른쪽이 모두 막혀 있습니다.

### 노드별 실행 결과

#### simple_oa

<p>
  <img src="./pictures/simple_oa_mac.png" alt="simple_oa UTM 재실행" width="80%">
</p>

> 맥북 UTM 재실행(12/3) 화면입니다. 로봇이 L자로 꺾인 벽 앞에 멈춰 있어, 코너에서 빠져나오지 못하는 상황을 보여줍니다.

- 관찰한 동작: 넓은 곳에서는 잘 달리고, 장애물에 접근했을 때 정지 후 방향 전환도 잘 하는 모습을 보여줍니다.
- 문제 장면: 코너에 다다르면 좌우로 아주 조금씩만 움직이며, 코너를 벗어나지 못하고 계속 갇혀 있는 모습을 보입니다.
- 원인: 상태 없이 매 스캔마다 새로 판단해서, 코너에서는 조금 돌 때마다 넓은 쪽이 바뀌어 좌우로 번갈아 돌게 되기 때문으로 생각됩니다.

#### simple_yaw_oa

<p>
  <img src="./pictures/simple_yaw_oa_01.png" alt="simple_yaw_oa 1" width="80%">
</p>

> `turtlebot3_dqn_stage4` 월드에서 `simple_yaw_oa`를 실행 중인 화면입니다. RViz(Fixed Frame `base_footprint`)에 로봇 주변 벽이 스캔 점으로 표시됩니다. 전방 0.25 m 안에 장애물이 감지되면 더 넓은 쪽으로 30°씩 회전하고, 앞이 열리면 다시 직진해서 빠져나갑니다.

<p>
  <img src="./pictures/simple_yaw_oa_02.png" alt="simple_yaw_oa 2" width="80%">
</p>

> 약 7초 뒤(ROS Time 4561.76 → 4568.55) 로봇이 다른 위치로 이동한 화면입니다. 장애물이 없는 개활지를 전진하고 있는 모습을 보여줍니다.

<p>
  <img src="./pictures/simple_yaw_oa_mac.png" alt="simple_yaw_oa UTM 재실행" width="80%">
</p>

> 맥북 UTM 재실행(12/3) 화면입니다. 스캔이 로봇 앞에서 V자로 꺾여 있어, 코너에서 30° 회전을 반복하는 상황입니다.

- 관찰한 동작: simple_oa와 비슷하게 넓은 곳에서는 잘 달리고, 장애물에 접근했을 때 정지 후 방향 전환도 잘 합니다.
- 문제 장면: 코너에서 30° 회전이 계속 반복되는 모습을 보여줍니다.
- 원인: 30°만으로는 코너 벽이 전방 ±30° 구간에서 벗어나지 않고, 회전할 때마다 좌우를 새로 비교해 넓은 쪽이 바뀌면 왼쪽과 오른쪽을 번갈아 돌게 되기 때문입니다.

#### simple_yaw_oa_back

<p>
  <img src="./pictures/simple_yaw_oa_back.png" alt="simple_yaw_oa_back" width="80%">
</p>

> 11/29 `turtlebot3_dqn_stage2` 월드(사각형 벽, 원기둥 4개)에서 `simple_yaw_oa_back`을 실행한 직후 화면입니다.

<p>
  <img src="./pictures/simple_yaw_oa_back_mac.png" alt="simple_yaw_oa_back UTM 재실행" width="80%">
</p>

> 맥북 UTM 재실행(12/3) 화면입니다.

- 관찰한 동작: 코너에서 30° 회전을 몇 번 반복한 뒤 갇힘으로 판단해 BACK으로 넘어갔고, 조금 후진한 다음 넓은 쪽으로 90° 회전해서 코너를 빠져나왔습니다.
- 탈출 결과: 2분 동안 코너에 5번 들어가서 5번 모두 탈출 성공했습니다.
- 원인: 회전 사이 이동 거리가 0.1 m 미만인 회전이 3번 쌓이면 갇힘으로 판단하고, 후진으로 벽과 거리를 벌린 뒤 30°보다 큰 90°를 돌아서 전방 구간에서 코너 벽이 벗어나기 때문입니다.

### 단계별로 해결한 문제와 남은 문제

| 코드 | 해결한 문제 | 남은 문제 |
|---|---|---|
| `simple_oa` | 정면 한 점이 아니라 전방 ±30° 구간을 봐서 몸체 모서리가 걸리는 경우를 줄임 | 매 스캔마다 전진/회전을 새로 정해서 임계값 근처에서 동작이 잘게 바뀜. 코너에서는 좌우 중 넓은 쪽이 번갈아 바뀌면서 회전만 반복 |
| `simple_yaw_oa` | 한 번 정한 30° 회전을 끝까지 수행해서 잘게 흔들리는 반응이 줄어듦 | 코너의 양쪽 벽을 번갈아 보며 30° 회전을 되풀이할 수 있음. 회전각만 키워서는 모든 모양에서 탈출이 보장되지 않음 |
| `simple_yaw_oa_back` | 회전이 반복되는데 위치가 변하지 않는 상황을 갇힘으로 판단하고 후진 + 90° 회전으로 탈출 시도 | 아래 한계 참고 |

### 코드의 한계와 개선 방향

- **인덱스를 각도로 고정해서 사용**: `ranges[:31]`, `ranges[-30:]`, `ranges[150:211]`은 360개 점, 1° 간격, 0번이 정면이라는 TurtleBot3 시뮬레이션 기준입니다. 센서가 바뀌면 방향이 틀어지므로 `angle_min + i * angle_increment`로 각도를 계산해서 구간을 고르는 방식이 더 안전합니다. 또 왼쪽은 31개, 오른쪽은 30개라서 좌우 점 개수가 1개 다릅니다.
- **유효값이 하나도 없을 때**: 한쪽 구간이 전부 `inf`면 평균을 0.0으로 두기 때문에 그쪽이 막힌 것처럼 계산됩니다. 실제로는 너무 멀어서 반사가 안 된 것일 수도 있으므로, 유효값이 없을 때의 규칙을 따로 정할 필요가 있습니다.
- **odom이 들어오기 전**: `current_yaw`의 초기값이 0.0이라, 첫 `/odom`을 받기 전에 TURN에 들어가면 잘못된 목표각이 잡힐 수 있습니다. odom 수신 여부를 확인하는 플래그를 두면 해결됩니다.
- **회전 중 충돌 확인 없음**: TURN, BACK에서는 전방을 다시 보지 않습니다. 제자리 회전이라 대부분 괜찮지만, 몸체가 원형이 아니면 회전 중에도 부딪힐 수 있습니다.
- **갇힘 판단이 놓치는 경우**: 회전 사이에 매번 0.1 m 이상 움직이면 카운트가 초기화되기 때문에, 기둥 주변을 크게 도는 것처럼 계속 움직이면서 진전이 없는 경우는 잡지 못합니다. 최근 일정 시간 동안의 이동 범위나 좌우 방향이 뒤집힌 횟수를 같이 보면 더 넓게 잡을 수 있습니다.
- **복구가 반복될 때**: BACK → TURN 후에도 계속 갇히면 같은 복구를 무한히 반복합니다. 복구 횟수에 상한을 두고, 넘으면 정지하거나 다른 전략(벽 따라가기 등)으로 바꾸는 조건이 있으면 좋습니다.

## 실행 방법

### 빌드

1. `3_lidar` 폴더를 `colcon_ws/src/` 안에 넣습니다.
2. tf_transformations가 없으면 먼저 설치합니다.

```bash
sudo apt install ros-jazzy-tf-transformations
```

3. 빌드합니다.

```bash
cd ~/robot_navigation/colcon_ws
colcon build --packages-select 3_lidar
source install/setup.bash
```

### 시뮬레이션 실행

```bash
# 터미널 1: Gazebo
export TURTLEBOT3_MODEL=burger
ros2 launch turtlebot3_gazebo turtlebot3_dqn_stage4.launch.py   # 내부 벽 + 장애물 월드
# ros2 launch turtlebot3_gazebo turtlebot3_dqn_stage2.launch.py # 사각형 + 원기둥 4개 월드

# 터미널 2: RViz
rviz2
```

RViz 설정
1. Global Options → Fixed Frame을 `base_footprint`로 변경 (`map`은 아직 없음)
2. Add → RobotModel → Description Topic을 `/robot_description`으로 선택
3. Add → LaserScan → Topic을 `/scan`으로 선택, 점이 작으면 Size 조절

### 노드 실행

```bash
# 터미널 3: 셋 중 하나만 실행
ros2 run 3_lidar simple_oa
ros2 run 3_lidar simple_yaw_oa
ros2 run 3_lidar simple_yaw_oa_back
```

- 세 노드 모두 `/cmd_vel`에 발행하므로 **동시에 두 개 이상 켜지 않습니다.** 명령이 서로 충돌합니다.
- 노드를 Ctrl+C로 꺼도 마지막 속도 명령으로 로봇이 계속 움직일 수 있습니다. 그럴 땐 정지 명령을 한 번 보냅니다.

```bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/TwistStamped "{}"
```

### 동작 확인

```bash
ros2 topic echo /cmd_vel   # 선속도, 각속도가 의도대로 바뀌는지
ros2 topic echo /odom      # 위치와 자세가 들어오는지
ros2 topic info /cmd_vel -v
```

## 필기 정리 노트

<p>
  <img src="./notes/26-3-1-1.JPG" alt="필기 1" width="32%">
  <img src="./notes/26-3-1-2.JPG" alt="필기 2" width="32%">
  <img src="./notes/26-3-1-3.JPG" alt="필기 3" width="32%">
</p>

## 배운 이론 정리

> 수업 필기 원본(Notion): [3주차 토요일 정리](https://app.notion.com/p/3-426b0f384e6d80bb9a10f0c0e8e068e2)

### 이번 실습에 사용한 이론

| 이론 | 코드에서 쓰인 곳 | 쓴 이유 |
|---|---|---|
| 인지 → 계획 → 행동 | `/scan`, `/odom` 구독 → 상태 결정 → `/cmd_vel` 발행 | 노드 전체 구조를 세 단계로 나눔 |
| ROS2 Pub/Sub, 메시지 타입 | `/scan`(LaserScan), `/odom`(Odometry) 구독, `/cmd_vel`(TwistStamped) 발행 | 수업 환경의 `/cmd_vel`이 TwistStamped라서 `ts.twist.linear.x`로 접근 |
| 콜백 기반 처리 | `scan_callback`에서 판단과 발행 | 스캔이 들어올 때마다 최신 거리로 판단 |
| LaserScan 인덱스 → 각도 | `ranges[:31]`, `ranges[-30:]`, `ranges[150:211]` | 0번이 정면, 반시계로 증가, 1° 간격이라 인덱스를 곧 각도로 사용 |
| 측정값 전처리 | `math.isfinite()` | `inf`, `NaN`이 최소값과 평균을 망치지 않게 |
| 최소값 vs 평균 | `front_min` / `left_avg`, `right_avg` | 충돌 위험은 가장 가까운 한 점, 회전 방향은 전체적으로 비어 있는 정도로 판단 |
| 차동 구동 속도 명령 (REP 103) | `linear.x`, `angular.z`만 사용 | `angular.z`가 양수면 반시계(왼쪽) 회전 → 왼쪽이 넓으면 + |
| Odometry | `msg.pose.pose.position`, `msg.pose.pose.orientation` | 현재 yaw, 회전과 회전 사이 이동 거리 계산 |
| Quaternion → Euler | `euler_from_quaternion()` | 평면 주행이라 yaw만 필요 |
| 각도 정규화 | `normalize_angle()` = `atan2(sin, cos)` | ±π 경계에서 오차가 358°처럼 커지는 문제 방지 |
| 상태머신, 허용 오차 | MOVE / TURN, `yaw_tolerance` | 한 번 정한 회전은 끝까지 수행, 목표각과 정확히 같아질 때까지 기다리지 않음 |
| Recovery 설계 | BACK 상태, `stuck_distance`, `stuck_turns`, `rear_threshold`, `back_distance` | 갇힘 판단 근거, 전환 조건, 후진 범위, 종료 조건을 각각 정함 |
| 변위 vs 주행거리 | 갇힘 판단의 `moved` (두 위치의 직선 거리) | 진전이 있었는지는 변위로 봄. 그래서 크게 돌기만 하는 경우는 못 잡음 (한계 참고) |
| TF, 프레임 | odom 기준 위치, RViz Fixed Frame `base_footprint` | 위치는 odom 프레임 좌표. 회전 사이처럼 짧은 구간이라 drift 영향이 작다고 봄. 스캔은 센서 프레임 기준이라, LiDAR 정면이 로봇 정면과 같은 방향이라는 전제에서 인덱스를 씀 |
| Gazebo / RViz | 시뮬레이션 실행, 스캔 시각화 | 코드가 판단 근거로 쓰는 스캔 모양을 눈으로 확인 |

### 고수준 로봇 제어

- 고수준 : **인지 → 계획 → 행동**을 반복
  - 카메라 영상 처리, 위치 추정, 경로 계획처럼 계산량이 큰 일은 PC, 온보드 컴퓨터
  - 마이크로컨트롤러는 전달받은 명령으로 모터 등 하드웨어 제어 (저수준)
- **인지** (Perception) : 데이터 수집, 분석
  - 다양한 센서로 환경 데이터 수집 → 전처리, 특징 추출
  - 주변 환경, 객체 정보 인식
  - **로봇의 위치 및 주변 상태 추정** - 내가 어디에 있는지 파악하는 것도 인지
- **계획** (Planning) : 목표, 경로 계획
  - 인지 정보로 상황 분석 → 목표에 따른 행동 계획 → 최적 경로 생성
  - 환경이 바뀌면 계획도 실시간 갱신 (한 번 세우고 끝이 아님)
- **행동** (Action) : 동작 제어
  - 이동 명령 생성, 속도와 방향 제어, 주행 중 위치/자세 보정
  - → 최종적으로는 여기서 명령을 내림 (이번 실습에서는 `/cmd_vel`)
- 장애물 앞에서 도는 것(회피)과 목적지까지 경로를 다시 짜는 것(내비게이션)은 다름

| 단계 | 판단할 내용 | 이번 실습 |
|---|---|---|
| 인지 | 주변에 뭐가 있나, 나는 어디 있나 | `/scan` 거리, `/odom` 자세 |
| 계획 | 어떤 행동을 할까 | 전진 / 회전 / 후진 결정 |
| 행동 | 어떤 입력으로 실행할까 | 선속도, 각속도를 `/cmd_vel`로 |

### Physical AI

- 휴머노이드형, 자율주행차형, 드론형, 자율주행 로봇형(AGV, AMR)
- AGV (Automated Guided Vehicle) : 자기 테이프, QR 같은 **정해진 경로**를 따라감
- AMR (Autonomous Mobile Robot) : **스스로 경로를 계획**
  - 실시간 환경 인식, 장애물 회피, 최적 경로 생성
  - AI, 컴퓨터 비전, LiDAR 등과 결합해 인식, 판단, 제어 고도화
  - 공장, 물류센터, 건설현장, 병원, 공항, 캠퍼스 등에서 활용
  - 사람과 같은 공간에서 안전하게 협업

### Sensor Inputs

| 센서 | 주로 얻는 정보 | 고려할 점 |
|---|---|---|
| Camera | 색, 물체, 장면 등 풍부한 시각 정보 | 영상 처리 계산량, 조명 등 환경 조건 |
| IMU | 각속도, 가속도 | 바이어스, 적분하면 오차 누적 (drift) |
| 자력계 | 자기장 → 방위 추정 | 모터, 전자기기 주변 자기장 간섭 |
| GNSS | 위성 신호로 절대 위치, 시간 | 실내, 터널, 지하에서 수신 어려움 |
| Encoder | 바퀴 회전량 | 슬립이 생기면 누적 오차 |
| LiDAR | 방향별 거리, 주변 형상 | 거리 범위, 시야각, 반사 특성, 데이터량 |

#### GNSS (Global Navigation Satellite System)

- 위성 신호로 절대 위치, 속도 제공
- 오래 써도 drift가 적어서 전역 좌표 기준 위치 보정에 유리
- 건물, 터널, 지하에서는 신호 차단, 정확도 저하 → **실내 먹통**
- 3차원 위치 + 수신기 시계 오차까지 풀려면 보통 **위성 4개** 이상 필요

#### Wheel Encoder

- 바퀴 회전량을 측정해서 주행 거리, 속도 추정
- 저속에서도 비교적 안정적인 이동 정보
- 타이어 슬립, 미끄러짐이 생기면 누적 오차 증가

### LiDAR (Light Detection and Ranging)

- 레이저 기반 거리 측정, 회전형은 360도 스캔
- 레이저가 반사되어 돌아오는 시간(ToF)으로 거리 계산
  - **d = c × Δt / 2** (왕복이라 2로 나눔)
- 자율주행, 로봇/드론, 측량, 안전 관리 등
- **라이다는 매핑이 아니다! 가공을 해야지 지도가 된다.**
  - RViz에 벽처럼 보여도 지금 위치에서 잰 거리를 시각화한 것일 뿐
  - 여러 시점의 관측을 로봇 움직임, 좌표에 맞춰 합쳐야 지도
- 물체 뒤가 비어 보여도 실제로 빈 게 아니라 앞 물체에 **가려서** 못 본 것일 수 있음
- 유리는 통과한다 → 유리, 거울, 빗방울, 먼지는 측정 실패나 이상값의 원인
- 로봇과 장애물이 멈춰 있어도 점이 흔들림 → 센서 노이즈 (시뮬레이터도 노이즈 모델링)

#### 2D LiDAR vs 3D LiDAR

- **2D LiDAR**
  - 한 수평면을 스캔 → 방향별 거리 (극좌표)
  - 각도와 함께 변환하면 평면 위 (x, y) 좌표
  - 2D 지도 작성, 장애물 회피, 위치 추정
- **3D LiDAR**
  - 높이가 다른 레이저 여러 채널 (16, 32, 128 채널)
  - Point Cloud : 공간에 측정된 점들의 집합
  - Voxel : 공간을 작은 정육면체로 나눈 단위 (픽셀의 3차원 버전), Point Cloud를 가공한 표현
  - 야외 자율주행, 객체 인식, 정밀 측량, 3D 모델링
  - 연산량이 어마무시하게 많다 ㅠ

### LaserScan 메시지 (`sensor_msgs/msg/LaserScan`)

| 필드 | 의미 | 단위 |
|---|---|---|
| `header` | 측정 시각, 센서 프레임 | |
| `angle_min` / `angle_max` | **최소 각도, 최대 각도** | rad |
| `angle_increment` | 점 사이 각도 간격 (해상도) | rad |
| `time_increment` | 점 사이 시간 간격 (샘플링 주기) | s |
| `scan_time` | 스캔 사이 시간 (회전 주기) | s |
| `range_min` / `range_max` | **최소 거리, 최대 거리** | m |
| `ranges` | 측정 값(거리) 배열 | m |
| `intensities` | 측정 값(강도) 배열 | 장치마다 다름 |

- **측정 개수**는 필드가 없고 `len(ranges)`로 확인
- 인덱스 → 각도 → 좌표

```text
theta_i = angle_min + i * angle_increment
x_i = ranges[i] * cos(theta_i)
y_i = ranges[i] * sin(theta_i)
```

- 0 rad가 센서 정면(+x), 반시계 방향(+z 기준)으로 각도 증가
- 6.28 rad ≈ 360°, 0.017 rad ≈ 1°, 30° = π/6
- 모든 라이다가 1° 간격, 360개는 아님 → `len(ranges)`로 확인
- 가공 전에 확인할 것
  - `NaN`, `inf`, 범위 밖 값 → 처리 규칙 먼저 정하기
  - 유효값이 하나도 없을 때 어떻게 할지
  - 정면이 배열 처음과 끝에 나뉘어 있을 수 있음 (이번 실습이 그런 경우)
- 강도만으로 투명도를 %로 계산할 수는 없음 (거리, 표면, 입사각 등이 같이 영향)

### Gazebo와 RViz

| 도구 | 역할 |
|---|---|
| Gazebo | 환경, 로봇의 물리와 센서를 **시뮬레이션** |
| RViz2 | ROS에서 쓰는 데이터를 **시각화** (로봇 모델, 스캔, 프레임, 지도) |

- 월드 띄우는 것과 RViz에 센서 표시하는 것은 각각 설정해야 함
- `ros2 launch` : launch 파일의 실행 구성 시작 / `ros2 run` : 등록된 실행 파일 하나 실행
- RViz 설정 순서
  - RobotModel 추가 → `/robot_description`
  - Fixed Frame을 TF 트리에 실제로 있는 프레임으로 (`map`이 없으면 `base_footprint`)
  - LaserScan 추가 → `/scan`
  - 문제 있으면 Status 펼쳐서 토픽 누락, 프레임 오류, QoS 오류 확인

### 차동 구동 로봇의 속도 명령

- 평면에서 전후 이동 + 제자리 회전
- `linear.x` (전진), `angular.z` (회전)만 사용, `linear.y`를 줘도 옆으로 안 감
- ROS 몸체 좌표 (REP 103) : **x 전방, y 왼쪽, z 위쪽**, 단위는 m, rad
- teleop : W/X 선속도, A/D 각속도, S 정지 (누를 때마다 누적)

### 토픽 디버깅과 QoS

- 로봇이 안 움직이면 코드 다시 쓰기 전에 **토픽부터 확인**

| 명령 | 확인할 내용 |
|---|---|
| `ros2 topic list -t` | 토픽 이름, 메시지 타입 |
| `ros2 topic info /cmd_vel -v` | 타입, 발행자/구독자, QoS |
| `ros2 topic echo /scan` | 실제 데이터가 들어오는지 |
| `ros2 interface show sensor_msgs/msg/LaserScan` | 메시지 필드, 자료형 |

- 토픽 이름이 보여도 구독자가 없거나 타입이 다르면 동작 안 함
- `/cmd_vel`이 `Twist`인지 `TwistStamped`인지 이름만 보고 판단하지 말고 `topic info`로 확인
- 여러 노드가 동시에 `/cmd_vel` 발행 → 명령 충돌

#### QoS Reliability

- Reliable : 전달 보장, 재전송 가능
- Best Effort : 손실 허용
- 센서값은 옛날 값 다 받는 것보다 최신 값을 제때 받는 게 중요 → 센서 데이터 프로파일은 Best Effort

| 발행자 | 구독자 | 호환 |
|---|---|---|
| Best Effort | Best Effort | O |
| Best Effort | Reliable | **X** |
| Reliable | Best Effort | O |
| Reliable | Reliable | O |

- 구독자가 요구하는 조건을 발행자가 만족해야 연결됨 (Durability 등 다른 정책도 맞아야 함)

### Python 패키지와 콜백

- 패키지는 `src/` 아래에 만들고, `colcon build`는 워크스페이스 루트에서
- `setup.py`의 `console_scripts`에 `실행이름 = 패키지.모듈:main` 등록
- 메시지 객체 전체를 채워서 발행 (숫자만 따로 발행 X)
  - `Twist` : `linear`, `angular` 각각 x, y, z
  - `TwistStamped` : `header` + `twist` → `ts.twist.linear.x`

### Odometry (`nav_msgs/msg/Odometry`)

| 항목 | 내용 | 접근 경로 |
|---|---|---|
| Pose | 위치 + 방향 | `msg.pose.pose` |
| Position | x, y, z | `msg.pose.pose.position` |
| Orientation | 쿼터니언 x, y, z, w | `msg.pose.pose.orientation` |
| Twist | 선속도, 각속도 | `msg.twist.twist` |
| Covariance | 추정 불확실성 | pose, twist에 같이 들어 있음 |

- `pose.pose`처럼 두 번 들어가는 이유 : `PoseWithCovariance` 안에 `Pose`가 있어서
- pose는 `header.frame_id`(odom) 기준, twist는 `child_frame_id`(base_footprint) 기준
- 출발점과 현재 위치의 차이 ≠ 총 주행거리 (왕복하면 변위는 작아도 주행거리는 큼)

### Euler vs Quaternion

**Euler : (roll, pitch, yaw)**

- roll : x축, pitch : y축, yaw : z축 회전
- 3차원 회전은 **순서를 바꾸면 결과가 달라짐** (교환법칙 X)
  - 그래서 회전 순서, 고정축/움직이는 축 규약을 정해야 같은 세 값이 같은 자세를 뜻함 (부모-자식 관계)
- **짐벌락 문제**
  - 특정 자세(pitch ±90°)에서 회전축 두 개가 겹쳐서 표현상 자유도 하나가 사라짐
  - 로봇의 실제 회전 자유도가 사라지는 게 아니라 Euler **표현**의 특이점

**Quaternion : (x, y, z, w)**

- 짐벌락 없이 회전을 다룰 수 있음
- 회전에는 **단위** 쿼터니언 사용 : x² + y² + z² + w² = 1
- (0, 0, 0, 1) = 회전 없음
- 숫자는 4개지만 회전 자유도는 3개
- 회전축 u, 회전각 θ로 보면
  - (x, y, z) = u sin(θ/2), w = cos(θ/2)
  - x, y, z가 회전축 자체, w가 각도 자체인 건 아님
- yaw만 꺼내는 식

```text
yaw = atan2(2(wz + xy), 1 − 2(y² + z²))
```

- Quaternion → Euler 변환 코드

```python
from tf_transformations import euler_from_quaternion

q = msg.pose.pose.orientation  # 메세지는 Odometry()
quat = [q.x, q.y, q.z, q.w]
roll, pitch, yaw = euler_from_quaternion(quat)
```

- 반대(Euler → Quaternion)는 `quaternion_from_euler(roll, pitch, yaw)`

### 상태머신과 복구 동작

- 기본 회피는 매 순간 결정을 바꿈 → 경계에서 흔들리고, 코너에서 회전만 반복
- **상태머신** : 지금 하고 있는 행동을 상태로 저장
  - MOVE : 전방 보고 진행 여부 결정
  - TURN : 정해둔 회전을 끝내는 데만 집중
  - 상태는 콜백 사이에도 유지되어야 함 (멤버 변수)
- 목표각과 오차

```text
target_yaw = normalize(current_yaw + direction * π/6)
error      = normalize(target_yaw − current_yaw)
normalize(a) = atan2(sin(a), cos(a))   # [−π, π]
```

- 정확히 같아질 때까지 기다리지 말고 **허용 오차** (`|error| ≤ tolerance`)
- 상태머신을 넣어도 코너에서 같은 회전을 되풀이할 수 있음 → **Recovery 상태** 필요
  - 무조건 후진이 아니라, 정상 진행이 어려운 상황을 **판단**하고 넘어가는 게 핵심
  - 설계할 것 : 갇힘 판단 근거 / 언제 RECOVERY로 넘어가나 / 얼마나 후진, 회전하나 / 언제 끝나고 정상 주행으로 돌아오나
  - 후진할 땐 뒤쪽 거리 확인, 후진 거리/시간 상한
- 벽 따라가기 : 일부 코너는 통과하지만 기둥 주변을 계속 돌 수 있음 → 여러 전략을 상황에 맞게 결합
- 핵심은 코드 줄 수가 아니라 **실패 원인, 상태, 전환 조건, 복구 종료 조건**을 설명할 수 있는 것

### TF - Transform

**좌표계 변환 관리 시스템**

**언제 쓰는가? → 항상 쓴다**

- 센서가 본 장애물은 센서 기준 좌표 → 센서가 로봇 어디에 있는지, 로봇이 지도 어디에 있는지 연결해야 지도 기준으로 다룰 수 있음
- Parent Frame : 기준 좌표계 (`frame_id`)
- Child Frame : 부모 기준 위치/회전 (`child_frame_id`)
- 활용 : LiDAR → base_link 변환 등

#### 프레임 구조

```text
map → odom → base_footprint → base_link → base_scan, imu_link, wheel ...
```

| 프레임 | 역할 | 주의 |
|---|---|---|
| map | 지도, 전역 위치 기준 | 오차가 전혀 없는 좌표라는 뜻은 아님 |
| odom | 연속적인 단기 이동 기준, **(0, 0)은 출발 지점** | 시간이 지나면 drift 누적 |
| base_footprint | 몸체 기준을 바닥에 투영 | 평면 주행 설명에 편리 |
| base_link | 로봇 몸체에 고정 | 무게중심일 필요는 없음 |
| 센서 프레임 | LiDAR, IMU 장착 위치/방향 | 몸체에 가지처럼 연결 |

- map과 odom을 따로 두는 이유
  - odom : 부드럽고 연속적이지만 drift 누적
  - map : 전역 보정, 대신 보정 순간 값이 튈 수 있음
- 하나의 프레임은 부모를 하나만 가짐 (트리 구조)
- 2D LiDAR 점이 공중에 보이는 이유 : 센서가 바닥보다 높게 달려 있어서, TF를 적용하면 그 높이에 표시됨

#### Static TF vs Dynamic TF

- **Static TF**
  - **고정된 관계** : 로봇이 움직여도 서로 간의 위치가 변하지 않는 부품 사이 (몸체 - 고정 IMU)
  - **낮은 네트워크 부하** : 처음에 한 번 broadcast (`/tf_static`, 늦게 켠 노드도 받을 수 있게 보관)
- **Dynamic TF**
  - **실시간 위치 추적** : 시간에 따라 변하는 관계 (odom - 주행 중인 몸체)
  - **지속적인 스트리밍** : 계속 발행 (`/tf`)
- 판단 기준은 로봇이 움직이냐가 아니라 **두 프레임 사이 상대 변환이 바뀌냐**

#### Broadcaster vs Listener

- **Broadcaster**
  - 각 링크 간의 상대 위치/회전을 발행
  - 정적/동적 변환을 나누어 전송
- **Listener**
  - 발행된 TF를 받아 Buffer(메모리)에 저장
  - 특정 시점의 두 좌표계 관계를 계산해서 기준 좌표계로 변환

#### `geometry_msgs/msg/TransformStamped`

```text
header
  frame_id : 부모 프레임
  stamp    : 시간
child_frame_id : 자식 프레임
transform
  translation : x, y, z
  rotation    : quaternion (x, y, z, w)
```

- 숫자 세 개만이 아니라 **어느 기준의 어떤 대상인지, 언제 값인지**까지 맞아야 함
- `robot_description`(로봇 모델 구조)과 TF(시간에 따른 프레임 변환)는 다른 데이터
- RViz Fixed Frame을 바꾸면 어느 기준에서 보여줄지만 바뀜

### Engineer

- **Engineer** : 문제를 가장 효율적으로 해결하는 사람
- → 최고를 찾는 것이 아니라, **최선을 선택하는 것**
- 센서도 최고 사양이 아니라 필요한 거리, 시야각, 정확도, 지연, 계산 자원, 가격을 같이 보고 문제에 맞게 고르기
