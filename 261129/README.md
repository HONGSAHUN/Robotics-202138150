# 261129 실습 정리

## 실습 과정 및 결과

어제 배운 TF를 직접 발행하고 받아보는 실습부터 했습니다. 가상 프레임(`hello_odom`, `hello_base_link`, `hello_laser`, `hello_imu`)을 만들어 Static TF와 Dynamic TF를 발행하고, Listener로 한 프레임의 점을 다른 프레임 기준으로 바꿔서 출력했습니다.

다음으로 LaserScan의 거리와 각도를 점 좌표로 바꾼 뒤 TF로 다른 프레임에 옮기는 실습을 했습니다. 강사님이 제공한 가상 `/scan`을 받아서 RViz 없이 좌표 로그만으로 주변 형태를 추론하는 과제를 진행했고, 이를 확장해서 LiDAR 점들을 `odom` 프레임에 누적해 표시하는 `lidar_mapper`를 만들었습니다. 이때 어제 만든 `simple_yaw_oa_back`으로 로봇을 움직이면서 점이 쌓이는 것을 확인했습니다.

마지막으로 SLAM Toolbox로 TurtleBot3 월드의 지도를 만들고, `view_frames`로 TF 트리를 PDF로 뽑아 `map → odom → base_footprint → base_link → 센서` 관계를 확인했습니다. 이론으로는 SLAM, 차동구동 오도메트리, ICP와 SVD, 칼만 필터, 파티클 필터와 AMCL을 배웠습니다.

## 파일 구조

```text
261129/
├── README.md
├── SLAM.png                    # SLAM Toolbox로 만든 지도
├── lidar_mapping.png           # lidar_mapper 누적 결과
├── view_frames Result.pdf      # TF 트리 (SLAM 실행 중)
└── 4_transform/                # ament_python 패키지
    ├── 4_transform/
    │   ├── tf_static.py        # Static TF 발행 (hello_base_link → hello_laser, hello_imu)
    │   ├── tf_dynamic.py       # Dynamic TF 발행 (hello_odom → hello_base_link, 원 운동)
    │   ├── tf_listener.py      # hello_base_link 원점을 hello_laser 기준으로 변환
    │   ├── tf_listener_copy.py # /scan의 점 하나를 hello_laser → hello_base_link로 변환
    │   └── lidar_mapper.py     # /scan 점들을 odom 프레임에 누적, MarkerArray로 표시
    ├── package.xml
    └── setup.py 외 기본 파일      # setup.cfg, resource/, test/
```

## 실습 환경 및 의존성

- Ubuntu 24.04 (Noble)
- ROS2 Jazzy
- Gazebo (gz sim), RViz2
- TurtleBot3 시뮬레이션 패키지: `turtlebot3_gazebo`, `turtlebot3_teleop`
- 로봇 모델 환경 변수: `TURTLEBOT3_MODEL=burger` (실습 PC는 `~/.bashrc`에 미리 설정되어 있음)
- rclpy, geometry_msgs, sensor_msgs, visualization_msgs
- tf2_ros, tf2_geometry_msgs, tf2_tools
- slam_toolbox
- `simple_yaw_oa_back` (261128 `3_lidar` 패키지, `lidar_mapper` 실행 시 로봇 주행용)

## 구현 결과

### 1. Static TF: tf_static.py

```python
tf1 = TransformStamped()
tf1.header.frame_id = 'hello_base_link'
tf1.child_frame_id = 'hello_laser'
tf1.transform.translation.x = 0.2
tf1.transform.translation.y = 0.3
tf1.transform.translation.z = 1.0
tf1.transform.rotation.w = 1.0
self.broadcaster.sendTransform(tf1)
```

| 부모 | 자식 | translation (x, y, z) | rotation |
|---|---|---|---|
| `hello_base_link` | `hello_laser` | (0.2, 0.3, 1.0) | 회전 없음 (0, 0, 0, 1) |
| `hello_base_link` | `hello_imu` | (0.0, 0.0, −1.0) | 회전 없음 (0, 0, 0, 1) |

- 몸체에 고정된 센서라서 `StaticTransformBroadcaster`로 노드 시작 시 한 번만 발행합니다.
- 프레임의 의미는 이름이 아니라 코드에 넣은 변환 값으로 정해집니다. 여기서는 라이다가 몸체 기준 앞 0.2 m, 왼쪽 0.3 m, 위 1.0 m에 달려 있다는 뜻입니다.

### 2. Dynamic TF: tf_dynamic.py

```python
self.timer = self.create_timer(0.1, self.publish_tf)

def publish_tf(self):
    tf.header.frame_id = 'hello_odom'
    tf.child_frame_id = 'hello_base_link'
    tf.transform.translation.x = math.cos(self.angle)
    tf.transform.translation.y = math.sin(self.angle)
    self.broadcaster.sendTransform(tf)
    self.angle += 0.05
```

- 0.1초마다(10 Hz) `TransformBroadcaster`로 발행합니다.
- x = cos, y = sin이라 x² + y² = 1, 반지름 1 m 원을 따라 움직입니다. 0.1초마다 0.05 rad씩 늘어서 0.5 rad/s, 한 바퀴에 약 12.6초입니다.
- rotation은 항상 (0, 0, 0, 1)이라 위치만 원을 따라 돌고, 몸체 방향은 계속 같은 쪽을 봅니다.

### 3. Listener: tf_listener.py

```python
self.tf_buffer = tf2_ros.Buffer()
self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
self.timer = self.create_timer(0.5, self.lookup_tf)

def lookup_tf(self):
    point = PointStamped()
    point.header.frame_id = 'hello_base_link'
    point.point.x = 0.0
    point.point.y = 0.0
    point.point.z = 0.0

    transformed = self.tf_buffer.transform(point, 'hello_laser')
```

- `hello_base_link` 기준 원점 (0, 0, 0)을 `hello_laser` 기준으로 바꾸면 로그에 `x=-0.20, y=-0.30, z=-1.00`이 출력됩니다.
- 라이다가 몸체에서 t = (0.2, 0.3, 1.0)에 있고 회전이 없으니, 라이다에서 본 몸체 원점은 −t입니다. 점을 움직인 게 아니라 같은 점을 표현하는 기준을 바꾼 것입니다.
- `PointStamped`는 `header.frame_id`에 "이 숫자가 어느 프레임 기준인지"를 같이 담아서, 같은 (0, 0, 0)이라도 기준에 따라 다른 위치가 됩니다.
- `PointStamped`를 `tf2_geometry_msgs`에서 가져와야 `tf_buffer.transform()`에 바로 넣을 수 있습니다.

### 4. 가상 LaserScan 좌표 변환: tf_listener_copy.py

```python
def scan_callback(self, msg: LaserScan):
    i = len(msg.ranges) // 2
    distance = msg.ranges[i]
    angle = msg.angle_min + i * msg.angle_increment

    point = PointStamped()
    point.header = msg.header
    point.header.frame_id = 'hello_laser'
    point.point.x = distance * math.cos(angle)
    point.point.y = distance * math.sin(angle)

    transformed = self.tf_buffer.transform(point, 'hello_base_link')
```

- 강사님이 같은 `ROS_DOMAIN_ID`로 발행하는 가상 `/scan`을 받아서, 360개 / 1° 간격을 가정하지 않고 메시지의 `len(ranges)`, `angle_min`, `angle_increment`로 각도를 계산했습니다.
- 지금 코드는 배열 가운데 인덱스의 점 하나를 골라 `hello_laser` → `hello_base_link`로 변환해서 출력합니다.
- 타이머가 아니라 스캔이 들어올 때마다 콜백에서 변환합니다. 센서 관측을 처리할 때는 그 관측이 들어온 시점에 계산하는 게 맞기 때문입니다.

### 5. LiDAR Mapper: lidar_mapper.py

```python
def scan_callback(self, msg: LaserScan):
    for i, distance in enumerate(msg.ranges):
        if not (msg.range_min < distance < msg.range_max):
            continue
        angle = msg.angle_min + i * msg.angle_increment

        point = PointStamped()
        point.header = msg.header
        point.header.stamp = rclpy.time.Time().to_msg()
        point.point.x = distance * math.cos(angle)
        point.point.y = distance * math.sin(angle)

        transformed = self.tf_buffer.transform(point, 'odom')
        self.points.append(transformed.point)

    self.publish_markers()
```

- 로봇이 움직이면 센서 원점도 같이 움직이기 때문에, 센서 좌표를 그대로 쌓으면 시점마다 기준이 달라서 지도가 되지 않습니다. 그래서 고정된 `odom` 프레임으로 변환한 다음 저장합니다.
- `range_min`, `range_max` 밖의 값(`inf` 포함)은 건너뜁니다. 건너뛰어도 각도는 원래 인덱스 `i`로 계산하기 때문에 뒤쪽 점의 방향이 밀리지 않습니다.
- `point.header = msg.header`로 스캔의 `frame_id`(`base_scan`)를 그대로 가져와서, 프레임 이름을 하드코딩하지 않았습니다.
- `publish_markers()`에서 최근 2,000개 점을 지름 0.05 m 빨간 구(`Marker.SPHERE`)로 만들어 `odom` 프레임에 발행합니다.
- 주행은 `simple_yaw_oa_back`을 같이 실행해서 로봇이 장애물을 피하며 돌아다니게 했습니다. 주행 노드는 `/cmd_vel`만, 매퍼는 `/scan`과 TF만 쓰기 때문에 서로 코드를 몰라도 토픽과 프레임으로 연결됩니다.

### 6. SLAM Toolbox와 TF 트리

- TurtleBot3 월드를 띄우고 `slam_toolbox`의 `online_async_launch.py`를 실행한 뒤, 로봇을 움직이면서 RViz의 Map에 지도가 그려지는 것을 확인했습니다.
- SLAM이 돌고 있는 상태에서 `ros2 run tf2_tools view_frames`로 TF 트리를 PDF로 저장했습니다 ([view_frames Result.pdf](./view_frames%20Result.pdf)).

## 결과 분석

### 실행 환경

- 가상 LaserScan: 강사님이 발행한 `/scan` 사용, `ROS_DOMAIN_ID=9`
- LiDAR Mapper 월드: `turtlebot3_dqn_stage2`
- SLAM 월드: `turtlebot3_world`

### LiDAR Mapper 결과

<p>
  <img src="./lidar_mapping.png" alt="lidar_mapper 누적 결과" width="80%">
</p>

- Fixed Frame을 `odom`으로 두고, 흰 점은 현재 LaserScan(`/scan`), 빨간 구는 `/lidar_points`의 누적 점입니다.
- 사각형 벽과 원기둥 모양이 누적 점으로 나타나서, 센서 좌표를 `odom`으로 옮겨 모으는 과정이 의도대로 동작했습니다.
- 강의에서 Fixed Frame을 몸체(`base_footprint`)로 바꿔 보면, 저장된 점들이 로봇을 기준으로 움직여 보입니다.

#### 한계

- **표시되는 점이 최근 몇 스캔뿐**: 한 스캔에 유효한 점이 최대 360개라서, 최근 2,000개는 대략 마지막 5~6개 스캔 분량입니다. 오래 주행해도 화면에는 최근 주변만 남습니다.
- **위치 오차는 보정하지 않음**: `odom` 자체에 drift가 쌓이면 같은 벽이 여러 겹으로 찍힙니다. 이 매퍼는 주어진 TF를 믿고 점을 쌓을 뿐이고, 자세 오차를 추정해서 고치는 건 SLAM이 하는 일입니다.

### SLAM 결과

<p>
  <img src="./SLAM.png" alt="SLAM Toolbox 지도" width="80%">
</p>

- TurtleBot3 월드의 육각형 외벽과 원기둥 9개가 Occupancy Grid 지도로 만들어졌습니다. 검은색은 장애물(점유), 흰색은 빈 공간, 회색은 아직 관측하지 않은 곳입니다.
- 화면의 두 좌표축 사이 점선은 TF 관계를 나타내며, `map`과 `odom`이 서로 다른 프레임이라는 것을 보여줍니다.

### TF 트리 (view_frames)

```text
map  
 └─ odom                           5.2 Hz   (slam_toolbox)
     └─ base_footprint             50.2 Hz  (오도메트리)
         └─ base_link              static
             ├─ base_scan          static
             ├─ imu_link           static
             ├─ caster_back_link   static
             ├─ wheel_left_link    20.2 Hz
             └─ wheel_right_link   20.2 Hz
```

- `map → odom`은 SLAM이 발행합니다. 오도메트리가 쌓은 drift를 지도와 스캔을 맞춰서 보정한 결과가 이 변환에 들어갑니다. 계산량이 많아서 5.2 Hz로 느립니다.
- `odom → base_footprint`는 바퀴 오도메트리가 50.2 Hz로 발행합니다. 부드럽고 연속적이지만 오차가 누적됩니다.
- 몸체에 고정된 `base_scan`, `imu_link` 등은 Average rate 10000, Buffer length 0으로 표시되는데, 한 번 발행하고 끝나는 Static TF라서 그렇습니다.
- 바퀴는 회전하므로 몸체와의 관계가 계속 바뀌어서 Dynamic TF(20.2 Hz)로 발행됩니다. 같은 로봇 부품이라도 상대 변환이 바뀌는지에 따라 Static과 Dynamic이 나뉩니다.

### LiDAR Mapper vs SLAM

| | lidar_mapper | SLAM Toolbox |
|---|---|---|
| 하는 일 | 주어진 TF로 점을 `odom`에 옮겨 쌓기 | 스캔 매칭으로 자세를 추정하면서 지도 작성 |
| 기준 프레임 | `odom` | `map` |
| 위치 오차 | 보정 안 함 (drift가 지도에 그대로) | `map → odom`으로 보정 |
| 결과 | 점 목록 (MarkerArray) | Occupancy Grid 지도 |

## 실행 방법

### 빌드

1. `4_transform` 폴더를 `colcon_ws/src/` 안에 넣습니다. `lidar_mapper` 실행 시 로봇 주행용으로 261128의 `3_lidar`도 같이 빌드합니다.

```bash
cd ~/robot_navigation/colcon_ws
colcon build
source install/setup.bash
```

### Static / Dynamic TF와 Listener

Gazebo 없이 실행합니다.

```bash
ros2 run 4_transform tf_static    # 터미널 1
ros2 run 4_transform tf_dynamic   # 터미널 2
ros2 run 4_transform tf_listener  # 터미널 3
```

- `tf_listener` 터미널에 `TF point: x=-0.20, y=-0.30, z=-1.00`이 0.5초마다 출력됩니다.
- RViz에서 Add → TF를 추가하고, Fixed Frame을 `hello_odom`으로 두면 `hello_base_link`가 원을 그리며 돌고, `hello_base_link`로 바꾸면 몸체는 고정되고 `hello_odom`이 도는 것처럼 보입니다.
- 이전 설정의 `base_footprint`가 Fixed Frame으로 남아 있으면 그 프레임이 없어서 Global Status 오류가 나므로 꼭 바꿉니다.

### 가상 LaserScan 좌표 변환

```bash
export ROS_DOMAIN_ID=9
ros2 run 4_transform tf_static
ros2 run 4_transform tf_listener_copy
```

- 강사님 노드가 발행하는 가상 `/scan`이 필요합니다.
- `export`는 그 터미널에서만 적용되므로 새 터미널마다 다시 설정합니다.

### LiDAR Mapper

```bash
# 터미널 1: Gazebo
ros2 launch turtlebot3_gazebo turtlebot3_dqn_stage2.launch.py

# 터미널 2: 주행
ros2 run 3_lidar simple_yaw_oa_back

# 터미널 3: 매퍼
ros2 run 4_transform lidar_mapper

# 터미널 4: RViz
rviz2
```

RViz 설정
1. Global Options → Fixed Frame을 `odom`으로 변경
2. Add → By topic 탭 → `/scan` 아래의 LaserScan 선택 → OK
   - 누적 점과 구분되게 Color Transformer를 FlatColor, Color를 흰색(255; 255; 255)으로 변경
3. Add → By topic 탭 → `/lidar_points` 아래의 MarkerArray 선택 → OK

### SLAM

```bash
# 터미널 1: Gazebo
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py

# 터미널 2: SLAM Toolbox
ros2 launch slam_toolbox online_async_launch.py

# 터미널 3: 키보드로 로봇 이동
ros2 run turtlebot3_teleop teleop_keyboard

# 터미널 4: RViz
rviz2
```

RViz 설정
1. Add → RobotModel(`/robot_description`), LaserScan(`/scan`), TF, Map(`/map`)
2. SLAM을 실행한 뒤 Fixed Frame을 `map`으로 변경 (SLAM 전에는 `map` 프레임이 없음)

TF 트리 PDF 저장 (SLAM 실행 중에)

```bash
ros2 run tf2_tools view_frames   # 실행한 폴더에 PDF 생성
ros2 run tf2_ros tf2_echo map base_link
```

### 점이나 마커가 안 보일 때

```bash
ros2 topic list -t
ros2 topic info /lidar_points -v
ros2 topic echo /lidar_points
ros2 run tf2_ros tf2_echo odom base_scan
```

터미널에서 발행과 실제 데이터를 먼저 확인하고, 그다음 RViz의 토픽 선택, Fixed Frame, TF 연결을 확인합니다.

## 배운 이론 정리

> 수업 필기 원본(Notion): [3주차 일요일 정리](https://app.notion.com/p/3-427b0f384e6d80e2b0fec93af6f9a5d8)

### 이번 실습에 사용한 이론

| 이론 | 코드에서 쓰인 곳 | 쓴 이유 |
|---|---|---|
| TF 프레임 관계 (부모, 자식, translation, rotation) | `tf_static.py`, `tf_dynamic.py`의 `TransformStamped` | 가상 로봇의 센서 장착 위치와 몸체 이동을 프레임 관계로 표현 |
| Static TF | `tf_static.py` (`StaticTransformBroadcaster`) | 몸체에 고정된 라이다, IMU는 상대 변환이 안 바뀌어서 한 번만 발행 |
| Dynamic TF | `tf_dynamic.py` (`TransformBroadcaster`, 0.1 s 타이머) | 움직이는 몸체는 상대 변환이 계속 바뀌어서 주기적으로 발행 |
| Buffer / Listener | 세 Listener 계열 노드의 `tf2_ros.Buffer`, `TransformListener` | 받은 TF를 보관해 두었다가 필요할 때 `transform()`으로 변환 요청 |
| 좌표 변환의 방향 (−t, Rᵀ) | `tf_listener.py` 결과 해석 | 몸체 원점이 라이다 기준 (−0.2, −0.3, −1.0)으로 나오는 이유 |
| PointStamped | `tf_listener.py`, `tf_listener_copy.py`, `lidar_mapper.py` | 좌표와 기준 프레임을 같이 담아야 변환할 수 있음 |
| LaserScan → 점 좌표 | `tf_listener_copy.py`, `lidar_mapper.py`의 `angle_min + i * angle_increment` | 거리 배열을 센서 프레임 (x, y)로 바꾼 뒤 TF 적용 |
| 유효 범위 처리 | `lidar_mapper.py`의 `range_min < distance < range_max` | `inf`, 범위 밖 값은 빼고, 각도는 원래 인덱스로 계산 |
| 콜백 vs 타이머 | 타이머: `tf_dynamic.py`, `tf_listener.py` / 스캔 콜백: `tf_listener_copy.py`, `lidar_mapper.py` | 주기 작업과 관측 처리를 실행 계기에 맞게 나눔 |
| 고정 프레임에 관측 누적 | `lidar_mapper.py`에서 `odom`으로 변환한 뒤 `self.points`에 저장 | 로봇이 움직여도 같은 기준에 점을 모음 |
| RViz Fixed Frame | TF 표시, 매퍼 결과 확인 | 보는 기준만 바뀌고 저장된 좌표는 그대로임을 확인 |
| SLAM, map / odom 프레임 | SLAM Toolbox 실행, `view_frames` 결과 | `map → odom`이 drift 보정을 맡는 구조 확인 |
| Online / Async SLAM | `online_async_launch.py` | 주행하면서 최신 scan 위주로 실시간 지도 작성 |
| 차동구동 오도메트리, Scan Matching, ICP, SVD, 베이지안 추정, 칼만 필터, 파티클 필터, AMCL | 코드로 구현하지 않음 | `odom → base_footprint`(오도메트리)와 `map → odom`(스캔 매칭 보정)을 해석하는 데 사용 |

### TF 실습에서 정리한 것

#### Buffer와 Listener

- Buffer : 받은 변환 정보를 보관하는 **수첩**
- Listener : 발행되는 TF를 받아서 Buffer에 적어둠
- 받는 것과 실제로 변환을 요청하는 것은 별개
  - `tf_buffer.transform(point, 목표프레임)` : 점을 목표 프레임 기준으로
  - `lookup_transform(목표, 출발, 시각)` : 두 프레임 사이 변환 자체를 조회
- 처음엔 TF가 아직 안 왔거나 트리가 안 이어져서 실패할 수 있음 → 예외 처리

#### 좌표 변환의 방향

- 몸체 기준 센서가 t = (0.2, 0.3, 1.0), 회전 없음 → 센서 기준 몸체 원점은 **−t = (−0.2, −0.3, −1.0)**
- 점을 옮긴 게 아니라 같은 점을 보는 **기준**을 바꾼 것
- 회전이 있으면 부호만 바꾸면 안 됨

```text
p_child = Rᵀ (p_parent − t)
```

#### PointStamped

- `point` (x, y, z) + `header` (frame_id, stamp)
- 같은 (0, 0, 0)도 frame_id에 따라 실제 위치가 다름
- **좌표는 숫자 세 개만으로 완성되지 않는다. 어느 프레임에서 표현한 값인지 같이 알아야 한다.**

#### Dynamic TF와 Fixed Frame

- 같은 각도를 cos, sin에 넣어 x, y로 쓰면 원 운동 (x² + y² = 1)
- 위치가 원을 따라 돈다고 방향까지 자동으로 돌지 않음 → rotation은 따로 정의

| Fixed Frame | 화면 | 해석 |
|---|---|---|
| `hello_base_link` | 몸체 고정, 주변이 움직임 | 움직이는 몸체 시점 |
| `hello_odom` | odom 고정, 몸체가 원 운동 | 환경 기준에서 본 로봇 이동 |
| 센서, 바퀴 프레임 | 주변이 복잡하게 움직임 | 표시 기준이 부품을 따라감 |

- Fixed Frame을 바꿔도 실제 운동은 안 바뀜, **화면의 기준**만 바뀜

### LaserScan → 점 좌표

- `ranges[i]`는 x좌표가 아니라 **센서에서 반사점까지 거리**
- **거리 → 좌표 변환 → TF 적용** 순서

```text
theta_i = angle_min + i * angle_increment
x = ranges[i] * cos(theta_i)
y = ranges[i] * sin(theta_i)
z = 0   # 센서 스캔 평면 기준, TF 적용 후 환경 기준 z는 0이 아닐 수 있음
```

- 확인할 항목 : `len(ranges)` (점 개수), `angle_min` (시작각), `angle_increment` (간격), `header.frame_id` (기준), `range_min`/`range_max` (유효 범위)
- 360개, 1° 간격을 가정하지 말고 메시지에서 확인
- 유효하지 않은 값에서 `continue`해도 **원래 인덱스 i**로 각도 계산 → 뒤쪽 점 방향이 안 밀림
- `scan.header`를 그대로 쓰면 출발 프레임과 관측 시각이 같이 따라감

#### 콜백 vs 타이머

| 구조 | 실행 계기 | 역할 |
|---|---|---|
| 타이머 콜백 | 정해진 시간 경과 | 동적 TF 발행, 주기적 조회 |
| `scan_callback` | 새 LaserScan 수신 | 거리 가공, 점 좌표 생성 |
| TF Listener | 변환 메시지 수신 | Buffer에 프레임 관계 보관 |
| 변환 요청 | 코드에서 `transform` 호출 | 센서 점을 목표 프레임으로 |

- 함수가 두 개 있다는 것보다 **어떤 계산이 어떤 입력, 어떤 시점에 실행돼야 하는지**가 중요

#### LiDAR Mapper와 SLAM의 차이

- 센서 프레임 점을 고정 프레임(`odom`)으로 바꿔서 저장하면 로봇이 움직여도 같은 기준에 모을 수 있음
- 하지만 점을 쌓는 것만으로는 **위치 추정 오차가 보정되지 않음** → 자세나 시각이 틀리면 지도가 번지고 어긋남
- 좌표 변환과 관측 누적을 이해하는 단계

### SLAM

**Simultaneous Localization And Mapping**

- 위치 추정과 지도 작성을 **동시에**
- 지도 상에서 내 위치를 정확하게 알아야 지도를 정확하게 그릴 수 있다
  - 지도에 관측을 놓으려면 그때 로봇 자세가 필요
  - 로봇 자세를 보정하려면 비교할 지도가 필요
  - → 닭과 달걀 문제
- odom만 사용하면 지도 왜곡이 심하다
  - 바퀴가 굴렀다고 몸체가 그만큼 간 건 아님 (미끄러짐, 걸림)
  - 바퀴 반지름, 윤거 오차도 누적
  - 방향이 조금만 틀어져도 이후 위치 오차가 계속 커짐

| 개념 | 구하는 것 |
|---|---|
| Odometry | 운동 정보로 구한 상대 이동, 자세 변화 |
| Localization | 기준 지도 안에서 위치와 방향 |
| Mapping | 관측을 합친 공간 표현 |
| SLAM | 로봇 자세 + 지도 |

#### SLAM Input / Output

- Input
  - 카메라 이미지
  - LiDAR Laser scan
  - IMU orientation
  - **바퀴 encoder**
  - GNSS
  - 이번 수업은 LiDAR + 바퀴 encoder 중심의 2D SLAM
- Output
  - Map (2D map, Point Cloud, Mesh, Topology)
  - Robot pose : 위치 + 방향
    - 2D : (x, y, θ)
    - 3D : 위치 (x, y, z) + 쿼터니언 (x, y, z, w)

#### TF 트리와 map / odom

| 부모 | 자식 | 의미 |
|---|---|---|
| map | odom | 지도 기준 위치 보정 (SLAM, AMCL이 발행) |
| odom | base_footprint | 오도메트리로 추정한 연속적인 몸체 운동 |
| base_footprint | base_link | 바닥 투영 기준과 몸체 |
| base_link | 센서, 바퀴 | 장착 관계 |

- odom : 연속적, drift 누적
- map : 장기 기준, 보정할 때 값이 튈 수 있음
- map은 GPS 절대 좌표와 반드시 같은 건 아님

```bash
ros2 run tf2_tools view_frames   # TF 트리 PDF
ros2 run 4_transform tf_dynamic
```

#### Online SLAM vs Offline SLAM

- **Online SLAM**
  - 실시간 센서 처리, 현실 시간에 맞춰 실행
  - 직접 주행하며 SLAM
  - 지도 품질은 좀 낮지만 실시간으로 생성 가능
- **Offline SLAM**
  - 저장된 로그 파일 read
  - CPU 성능에 맞춰 실행
  - 데이터 수집 후 고품질 지도 생성 (재처리, 많은 연산 적용 가능)

#### Async SLAM vs Sync SLAM (SLAM Toolbox)

- **Async SLAM**
  - 처리가 끝날 때마다 **가장 최근 scan**을 가져가서 처리 → 중간 scan은 건너뛸 수 있음
  - 이동 중 mapping이 자연스러움, 실시간 SLAM에 적합
  - Noisy 환경에서 지도 안정성이 떨어질 수 있음
  - 이번 실습에서 사용 (`online_async_launch.py`)
- **Sync SLAM**
  - scan을 buffer(큐)에 쌓아두고 **전부** 순서대로 처리
  - 더 정리된 SLAM
  - 처리가 밀리면 지연이 쌓여서 실시간 반응성 떨어짐

### Localization

- 로봇이 지도 위에서 자신의 위치 (x, y, θ)를 추정하는 문제
- 작성한 지도 → 위치 추정
  - 지도 : 위치 정보가 필요
  - 위치 : 지도가 필요
- **Kidnapped Robot Problem** : 아무 정보 없이 누가 로봇을 들어서 다른 곳에 놓은 상황
  - 이번 수업은 초기 자세를 알고 시작하는 경우만 다룸
  - AMCL은 지도 전체에 임의 파티클을 추가해서 대응 (아래 AMCL 참고)

#### Measurement-only Estimation

- **IMU (Inertial Measurement Unit)**
  - Accelerometer : 선형 가속도
  - **Gyroscope : 각속도**
  - Magnetometer : 절대방향 자기장
- **Wheel Encoder** : Encoder Pulse Count → 바퀴 이동 거리 → 로봇 이동 거리, 회전 각도
- **LiDAR** : Ranges
  - Relative Pose (Odometry)
  - Absolute Pose (Localization)

### 차동 구동 로봇 (Differential Drive) 오도메트리

- 좌우 바퀴 속도 차이로 방향 전환
  - 같은 속도 → 직진, 반대 방향 같은 크기 → 제자리 회전
- C : 펄스 카운트, PPR : 한 바퀴당 펄스 수, R : 바퀴 반지름, L : 좌우 바퀴 사이 거리(윤거)

```text
d_l = C_l / PPR × 2πR
d_r = C_r / PPR × 2πR

Δs = (d_r + d_l) / 2      # 로봇 이동 거리 (몸체 중심이 그린 호의 길이)
Δθ = (d_r − d_l) / L      # 로봇 회전 각도
```

- Δθ를 2로 나누지 않고 L로 나눔 → 분자가 거리(m)라서 거리로 나눠야 각도(rad)
- 오른쪽 바퀴가 더 많이 가면 반시계 방향 (+yaw)

#### 로봇 최종 위치

- 직전 자세 기준(로컬 좌표)으로 원호를 따라 움직였다고 가정

```text
R_c = Δs / Δθ             # 회전 반경
x = R_c sin(Δθ)
y = R_c (1 − cos(Δθ))
```

- 전역 좌표로 누적 (시작 자세 x, y, θ)

```text
x_new = x + R_c (sin(θ + Δθ) − sin θ)
y_new = y − R_c (cos(θ + Δθ) − cos θ)
θ_new = θ + Δθ
```

- 직진이면 Δθ ≈ 0 → R_c가 무한대로 발산 → `x_new = x + Δs cos θ`, `y_new = y + Δs sin θ`
- e.g. d_l = 0.10 m, d_r = 0.20 m, L = 0.50 m → Δs = 0.15 m, Δθ = 0.20 rad (약 11.46°)

### Scan Matching과 ICP

#### Scan Matching

- **Scan to Scan** : 현재와 과거 laser scan 비교 → 상대 운동 → 누적하면 **LiDAR Odometry**
- **Scan to Map** : 현재 laser scan과 지도 비교 → 지도 기준 자세 (**Localization**)

#### ICP (Iterative Closest Point)

- 두 Point Cloud 간 위치 정합
- 반복 과정
  1. 초기 자세로 출발 점군을 목표 점군 쪽에 배치
  2. 각 Point의 Closest Point 대응 관계 탐색
  3. 대응점 사이 오차를 줄이는 Rotation & Translation 계산
  4. 변환 적용 후 대응점 다시 찾기
  5. 오차 최소화/수렴(또는 반복 횟수 제한) 시 종료
- 최소화하는 값 : Σ ‖R pᵢ + t − qᵢ‖²
- 잘못 맞는 경우
  - 긴 복도 (조금 움직여도 벽 모양이 같음), 대칭 구조
  - 겹치는 관측이 적음, 움직이는 물체, 나쁜 초기 자세
  - 가까운 점이 실제로 같은 지점이라는 보장 없음 → 국소 최적해
- 강체 정합(회전 + 이동만, 모양 보존) vs 아핀 변환(스케일, 전단까지 허용, 더 넓은 개념)

#### SVD (Singular Value Decomposition)로 R, t 구하기

- 대응점을 알고 있을 때 한 번의 강체 정합

```text
p̄ = mean(pᵢ),  q̄ = mean(qᵢ)          # 각 점군의 중심
P' = pᵢ − p̄,   Q' = qᵢ − q̄           # 중심을 빼서 이동 성분 분리
H = P'ᵀ Q' = U Σ Vᵀ                   # SVD
R = V D Uᵀ,  D = diag(1, det(V Uᵀ))   # det(R) = +1 보정 (반사 방지)
t = q̄ − R p̄
```

- e.g. (1,0)→(0,1), (0,1)→(−1,0), (−1,0)→(0,−1) : 반시계 90° 회전, R = [[0, −1], [1, 0]], t = (0, 0)
- SVD 한 번 = 대응점 고정된 정합, **ICP 전체는 대응점 탐색 + 변환 계산의 반복**
- 점들이 한 직선에 몰리거나 관측이 부족하면 변환이 잘 결정되지 않음

### Bayesian Estimation

- 센서 관측에는 노이즈 → 측정값을 바로 정답으로 두지 않음
- 이전까지의 믿음(사전확률) + 현재 관측의 가능도 → 상태의 확률분포 갱신

```text
p(x | z) = p(z | x) × p(x) / p(z)
사후확률 ∝ 가능도 × 사전확률
```

- **Prediction** : 이전 상태 + 운동 입력으로 현재 상태와 불확실성 예측 → 불확실성 커짐
- **Update** : 실제 관측과 예측 관측의 차이로 보정 → 불확실성 줄어듦
- 측정이 잠시 없으면 예측만 이어감 (e.g. 가려졌다가 다시 보이는 농구공 추적)

#### Deterministic vs Stochastic Method

- Deterministic 결정론적
  - 1개 위치만 예측
  - 유사한/대칭 구조에 취약
- Stochastic 확률론적
  - 확률 모델(분포) 사용하여 pose 추론
  - 유사한/대칭 구조들에 가능성 열어둠

#### Kalman Filter

- Localization / Tracking에 사용
- Previous State + Current Measurement = Current State
- Prediction & Update Step
- 상태의 **평균과 공분산**을 같이 갱신
- 이점
  - 이전 상태 추정에 과거 정보가 요약되어 있어서 높은 정확도
  - 센서 노이즈 감소
    - 움직임 예측 + 측정값으로 보정 (센서 측정에만 의존하지 않음)
    - 추정 위치를 Gaussian으로 추정
- 단점
  - 초기값 없으면 매우 불안정
  - **선형 시스템 / 가우시안 노이즈** 가정에 국한 → 비선형은 EKF, UKF (robot_localization에서 제공)
  - 1개 위치만 예측 (봉우리 하나인 가우시안)
- 주의 : 칼만 필터는 가우시안 분포를 쓰는 **확률론적** 방법이지만 봉우리가 하나라서 1개 위치만 예측함 → "1개 위치 = 결정론적"이 아님

| 비교 | 칼만 필터 계열 | 파티클 필터 |
|---|---|---|
| 믿음 표현 | 가우시안 하나 (평균, 공분산) | 가중치를 가진 여러 샘플 |
| 비선형성 | EKF, UKF로 다룸 | 샘플로 다룰 수 있음 |
| 여러 위치 후보 | 표현 어려움 | 표현 가능 |

### Particle Filter

- 파티클 하나 = 로봇이 있을 수 있는 위치의 가설 (x, y, θ) + 가중치 w
- 비슷한 복도, 대칭 구조에서 여러 후보를 동시에 유지 가능

#### 4가지 Step

1. **초기화 (Initialization)**
   - 지도 위에 N개의 particle을 뿌림
   - 초기 위치를 알면 그 주변에, 모르면 지도 전체에
   - 모든 가중치를 1/N로 시작
2. **예측 (Prediction / Motion Update)**
   - 각 particle을 odometry(엔코더, IMU)만큼 이동
   - 이동에 노이즈를 섞어서 움직임의 불확실성 반영 → particle이 퍼짐
   - 바퀴가 1 m 갔다고 실제로 1 m 간 건 아니니까. 노이즈는 실제 운동 오차를 반영하는 크기로
3. **가중치 갱신 (Update / Measurement Update)**
   - 각 particle 위치에서 예상되는 scan과 실제 scan을 비교 (현재 라이다 관측과 지도의 일치 정도)
   - 잘 맞을수록 높은 가중치, 합이 1이 되도록 정규화

   ```text
   wᵢ ∝ wᵢ(이전) × p(z | xᵢ, map)
   wᵢ = wᵢ / Σⱼ wⱼ
   ```

4. **리샘플링 (Resampling)**
   - 가중치에 비례해서 particle을 중복 허용으로 다시 뽑음
   - 가중치 높은 particle은 복제, 낮은 particle은 사라질 수 있음 (상위 N개를 고르는 것과 다름)
   - 뽑은 뒤 가중치는 다시 1/N
   - 이후 2번으로 돌아가 반복

#### Resampling Step의 문제점

- 매번 Resampling하면 가중치 높은 particle만 복제되어 다양성 감소
- → **Particle Depletion** (Sample Impoverishment)
- 대칭 환경에서 잘못된 후보에 몰린 채 다른 가능성을 잃을 수 있음

#### 해결책 : Adaptive Resampling

- ESS가 임계값보다 낮을 때만 Resampling (보통 N/2)
- ESS : Effective Sample Size (유효 샘플 수)

  ```text
  N_eff = 1 / Σ wᵢ²   (정규화된 가중치 기준)
  모두 wᵢ = 1/N  → N_eff = N
  하나만 wᵢ = 1  → N_eff = 1
  ```

  - 실제로 위치 추정에 기여하는 particle 수
  - 가중치가 고르면 N에 가깝고, 소수에 몰리면 1에 가까워짐
  - 공간적으로 모였다고 ESS가 낮은 게 아니라 **가중치가 쏠렸을 때** 낮음
  - ESS가 높다고 위치가 정확하다는 보장은 없음
- 불필요한 Resampling을 줄여 particle의 과도한 제거 방지

#### 그 밖의 완화 방법

| 방법 | 작용 | 한계 |
|---|---|---|
| 샘플 수 증가 | 더 많은 가설 표현 | 연산량 증가 |
| Jittering | 복제한 particle 주변에 작은 변화 추가 | 멀리 떨어진 후보는 회복 어려움 |
| Systematic Resampling | 난수 하나로 시작해 일정 간격으로 CDF 순회 | 낮은 가중치 구간 생존 보장 X |
| Adaptive Resampling | 필요할 때만 리샘플링 | |

### Monte Carlo 추정법

- 랜덤 샘플을 많이 뽑아서 확률을 근사하는 방법
- 랜덤 샘플이 많을수록 실제 값으로 수렴하는 성질
- 오차 존재 : 샘플이 많을수록 오차 줄어듦 (표준오차 ∝ **1/√n**, 분산 ∝ 1/n)

### AMCL (Adaptive Monte Carlo Localization)

- **이미 있는 지도**와 센서 관측으로 지도 안에서 로봇 위치를 찾음
- SLAM(지도 + 자세 동시 추정)과 다름
- 고정되지 않은 Particle 수
  - 로봇 위치 확실 → Downsample (적은 샘플로도 충분히 표현)
  - 로봇 위치 불확실 → 샘플 늘림
  - KLD 샘플링으로 `min_particles` ~ `max_particles` 안에서 조절 (KLD : 두 분포의 차이를 재는 척도)
  - e.g. 강의의 2,000개 / 500개는 예시
- 로봇을 잃어버렸을 때 → 기존 Sample + **지도 전체에 임의 particle 추가** (`recovery_alpha_fast`, `recovery_alpha_slow`)
- 고정되지 않은 Resampling 주기 (Adaptive Resampling, Nav2에서는 `resample_interval` 등)
- 입자 수, 리샘플링 주기, 임의 particle 추가는 **각각 다른 메커니즘** (전부 ESS 하나로 정하는 게 아님)
- RViz에서 보면 : 초기 자세가 틀리면 스캔과 벽이 어긋남 → 로봇이 움직이며 여러 방향을 관측할수록 particle이 모이고 스캔이 벽에 맞음
- 특징이 적은 빈 공간에서는 위치 구분이 어려움
- particle이 좁게 모였다고 그 위치가 정답이라고 확정할 수는 없음

#### MAP vs map

- MAP (Maximum A Posteriori) : 가중치가 가장 큰 particle을 대표로 고르는 것
- 지도 프레임 `map`과 다른 약자
- 실제 위치 출력은 구현에 따라 particle 군집의 평균, 공분산을 쓰기도 함
