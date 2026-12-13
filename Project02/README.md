
# Project02 - Behavior Tree 기반 자율주행 실패 복구

로봇 자율주행 : 고수준 판단 및 저수준 제어 - Project #2

Nav2의 기본 Behavior Tree(`navigate_to_pose_w_replanning_and_recovery.xml`)를 `nav_to.xml`로 복사해 수정하고, 자율주행 중 **Localization 실패**(Initial Pose 오류)나 **장애물** 때문에 경로 계획이나 주행이 실패했을 때 Recovery를 수행한 뒤 주행을 재개하도록 설계합니다.

설계에 앞서 원본 트리가 같은 실패 상황에서 어떻게 동작하는지 로그로 기록하고, Recovery 동작(Spin, ReinitializeGlobalLocalization)의 효과를 따로 테스트해 노드와 값의 근거로 삼았습니다. 실패 조건은 명령어로 반복 재현했고, 수정한 트리도 같은 조건으로 원본과 비교했습니다. 비교 중 발견한 문제로 Recovery 순서를 한 번 바꿨습니다.

### 실행 영상

**A1 : 초기 위치 1m 오차 → `Goal succeeded`** (원본 트리는 `Goal failed`)

https://github.com/user-attachments/assets/b823e5e5-0cea-4063-a300-2f9253af9fd7

**A2 : 초기 방향 180° 오차 → `Goal succeeded`** (원본 트리는 `Goal failed`)

https://github.com/user-attachments/assets/0b78d466-a94f-49b0-8502-a5b977d3779a

**B2 : 경로를 막은 상자를 복구 중에 삭제 → `Goal succeeded`** (최종 트리)

https://github.com/user-attachments/assets/d80ed65a-6aac-4470-b2b9-ba2f29a9087b

- 왼쪽 위는 터미널(Nav2 로그), 왼쪽 아래는 Gazebo(실제 로봇), 오른쪽은 RViz(AMCL 추정 위치)입니다. 중간에 RViz의 로봇만 순간이동하는 장면은 ④ 전역 위치 재추정으로 추정 위치가 바뀐 것이고, Gazebo의 실제 로봇은 제자리 회전만 합니다 (9.3).

## 1. 파일 구조

```text
Robotics-202138150/Project02/
├── 11_bt/
│   ├── behavior_trees/original/                  # /opt에서 복사한 원본 3개
│   ├── behavior_trees/edit/nav_to.xml            # 수정한 Behavior Tree (최종)
│   ├── behavior_trees/edit/nav_thru.xml          # 수정하지 않음
│   ├── behavior_trees/edit/nav2_tree_nodes.xml   # Groot2 노드 목록 (원본과 같음)
│   ├── config/nav2_params.yaml                   # 제출용 Nav2 파라미터
│   ├── launch/nav_bringup_bt.launch.py
│   └── package.xml, setup.py, setup.cfg, 11_bt/, resource/
├── map/                                          # custom_world.yaml, .pgm (강사님 레포 GachonUniv-Robotics에서 복사)
├── logs/                                         # 테스트별 Nav2 로그 (원본, 1차, 최종 트리)
├── pictures/, videos/                            # 스크린샷, 테스트와 시연 영상
└── README.md
```

## 2. 실행 방법

### 실행 환경
- Ubuntu 24.04 (ARM64, MacBook UTM 가상머신) + ROS 2 Jazzy, Gazebo Sim 8 (Harmonic), Nav2 (AMCL, NavFn, MPPI), Groot2 v1.9.0 (Linux aarch64 AppImage, 교육장 PC는 수업가이드 E의 x86_64 버전)
- 필요한 패키지 : [`261205/6_gazebo`](../261205/6_gazebo)(custom_world 월드), [`261206/9_navigation`](../261206/9_navigation)(Gazebo 실행과 로봇 스폰, `turtlebot3_gazebo` 필요), `11_bt`
- 지도 : [`map/`](./map)의 `custom_world.yaml`, `.pgm`을 `~/robot_navigation/colcon_ws/map/`에 복사합니다.

### 빌드와 실행

```bash
cd ~/robot_navigation/colcon_ws
colcon build
source install/setup.bash
# 터미널 1 : Gazebo (custom_world, 로봇 스폰 위치 (-2.0, -0.5))
ros2 launch 9_navigation my_nav_world.launch.py
# 터미널 2 : RViz
rviz2
# 터미널 3 : Nav2 + 수정한 Behavior Tree
ros2 launch 11_bt nav_bringup_bt.launch.py \
  map:=$HOME/robot_navigation/colcon_ws/map/custom_world.yaml \
  use_sim_time:=true autostart:=true
```

1. RViz에서 **2D Pose Estimate**로 초기 위치를 줍니다. 초기 위치를 받아야 AMCL이 `map → odom` TF를 발행하고, 그 뒤에 global costmap과 `bt_navigator`가 활성화됩니다 (4.1).
2. 터미널 3에 `Managed nodes are active`가 두 번째로 뜨면(`ros2 lifecycle get /bt_navigator`가 `active`) **2D Goal Pose**로 목표를 줍니다.

- BT xml은 `~/robot_navigation/colcon_ws/src/11_bt/`에서 직접 읽으므로, 워크스페이스가 이 경로에 있어야 합니다 (5.1).
- `logs/` 파일은 터미널 3 명령 끝에 `2>&1 | tee 파일명.txt`를 붙여 Nav2 출력을 저장한 것입니다.

### 실패 상황 재현 (명령어)
RViz에서 손으로 찍으면 조건이 매번 달라지므로, 테스트는 아래 명령으로 같은 조건을 만들었습니다.

```bash
# 로봇을 Gazebo에서 스폰 위치로 되돌리기 (월드 이름 dqn, 모델 이름 burger)
gz service -s /world/dqn/set_pose --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 2000 \
  --req 'name: "burger", position: {x: -2.0, y: -0.5, z: 0.01}, orientation: {w: 1.0}'
# 초기 위치 보내기 : 정확한 위치 (실제 위치와 같음)
ros2 topic pub --times 3 -r 2 /initialpose geometry_msgs/msg/PoseWithCovarianceStamped "{header: {frame_id: map}, pose: {pose: {position: {x: -2.0, y: -0.5}, orientation: {z: 0.0, w: 1.0}}, covariance: [0.25,0,0,0,0,0, 0,0.25,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0.0685]}}"
# costmap 비우기 (순간이동으로 남은 장애물 제거)
ros2 service call /local_costmap/clear_entirely_local_costmap nav2_msgs/srv/ClearEntireCostmap
ros2 service call /global_costmap/clear_entirely_global_costmap nav2_msgs/srv/ClearEntireCostmap
# 목표 보내기 (테스트에서 사용한 목표)
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 0.47, y: 0.26}, orientation: {w: 1.0}}}}"
```

- 틀린 초기 위치는 위 `/initialpose` 명령에서 방향 +20°는 `orientation: {z: 0.1736, w: 0.9848}`, +90°는 `{z: 0.7071, w: 0.7071}`, 180°(시나리오 A2)는 `{z: 1.0, w: 0.0}`로, 위치 1m(시나리오 A1)는 `position: {x: -2.0, y: 0.5}`로 바꿉니다. covariance는 RViz 2D Pose Estimate의 기본값(x, y 분산 0.25, yaw 분산 0.0685)과 같습니다.
- custom_world 지도의 `map` 좌표는 Gazebo 월드 좌표와 같다고 보고 사용했습니다. RViz로 스캔을 벽에 맞춰 찍은 초기 위치가 (−1.97, −0.59)로, 스폰 위치 (−2.0, −0.5)와 약 0.1 m(지도 2칸) 차이였고, 손으로 찍은 오차 범위 안이라고 판단했습니다.
- 시나리오 B의 상자는 Gazebo GUI의 Box 도구로 놓고 Pose를 X -1.22, Y -0.96으로 맞췄으며, 삭제는 Entity Tree에서 `box`를 선택해 Delete 키로 했습니다.

## 3. 이론적 배경

### 3.1 Behavior Tree
- Behavior Tree는 루트에서 자식 노드로 일정 주기마다 **tick**을 보내고, 각 노드는 `SUCCESS`, `FAILURE`, `RUNNING` 중 하나를 돌려줍니다. 부모 노드는 자식의 결과에 따라 다음에 어떤 자식을 실행할지 정합니다.
- FSM은 상태와 전이를 모두 직접 정의해야 해서 상태가 늘어날수록 전이가 복잡해지지만, Behavior Tree는 동작을 노드로 나누고 제어 노드로 조합하므로 Recovery 같은 동작을 끼워 넣거나 순서를 바꾸기 쉽습니다. 실제로 이 프로젝트에서 Recovery 순서를 바꿀 때 XML 블록 위치만 옮겼습니다 (8.3).

| 종류 | 노드 | 동작 |
|---|---|---|
| Control | `Sequence` | 자식을 순서대로 실행. 하나라도 실패하면 실패, 모두 성공하면 성공 |
| Control | `Fallback` | 자식을 순서대로 시도. 하나라도 성공하면 성공, 모두 실패하면 실패 |
| Control | `ReactiveFallback` | 매 tick마다 첫 자식부터 다시 확인. 앞의 조건이 성공으로 바뀌면 실행 중인 뒤 자식을 중단 |
| Control (Nav2) | `PipelineSequence` | 자식을 순서대로 실행하되, 이미 성공한 앞 자식들도 매 tick 다시 실행. 그래서 경로 재계획(앞)과 경로 추종(뒤)이 함께 돌아감 |
| Control (Nav2) | `RecoveryNode` | 첫 자식이 실패하면 둘째 자식(Recovery)을 실행하고, 성공하면 첫 자식을 다시 시도. `number_of_retries`번까지 반복 |
| Control (Nav2) | `RoundRobin` | 실행할 때마다 자식을 하나씩 돌아가며 실행. 다음 실행은 마지막으로 실행한 자식의 다음부터 시작. 자식이 실패하면 같은 tick에 다음 자식으로 넘어감 |
| Decorator | `ForceSuccess` | 자식이 실패해도 `SUCCESS`를 돌려줌 |
| Decorator (Nav2) | `RateController` | 자식을 정해진 주기(hz)로만 tick |
| Condition (Nav2) | `GoalUpdated` | 새 목표가 들어왔는지 확인 |
| Condition (Nav2) | `WouldAPlannerRecoveryHelp`, `WouldAControllerRecoveryHelp` | 플래너, 컨트롤러의 에러 코드가 Recovery로 나아질 수 있는 종류인지 확인 |
| Action (Nav2) | `ComputePathToPose`, `FollowPath` | planner_server, controller_server에 경로 계획, 경로 추종 요청 |
| Action (Nav2) | `Spin`, `Wait`, `BackUp` | behavior_server에 제자리 회전, 대기, 후진 요청 |
| Action (Nav2) | `ClearEntireCostmap` | costmap 전체를 비우는 서비스 호출 |
| Action (Nav2) | `ReinitializeGlobalLocalization` | AMCL의 전역 위치 재추정 서비스 호출 (3.4) |

### 3.2 Nav2 구조와 실패 판단
- **bt_navigator** : Behavior Tree XML을 읽어 실행합니다. `NavigateToPose` 요청을 받으면 `default_nav_to_pose_bt_xml`의 트리를 실행합니다.
- **planner_server (NavFn)** : global costmap 위에서 출발점부터 목표까지 경로를 계산합니다. 출발점이나 경로가 장애물로 막히면 `Failed to create plan`으로 실패합니다.
- **controller_server (MPPI)** : local costmap을 보고 경로를 따라갈 속도 명령을 계산합니다. progress checker가 **10초(`movement_time_allowance`) 동안 0.5m(`required_movement_radius`)를 못 움직이면** `Failed to make progress`로 실패 처리합니다.
- **behavior_server** : Spin, BackUp, Wait 같은 Recovery 동작을 실행합니다. Spin과 BackUp은 local costmap으로 충돌을 확인하고, 충돌이 예상되면 `Collision Ahead`로 중단합니다.
- 실패하면 각 Action 노드가 에러 코드를 Blackboard(`compute_path_error_code`, `follow_path_error_code`)에 남기고, Condition 노드가 이 값을 보고 Recovery 여부를 정합니다.

| 실패 | 로그 | 에러 코드 |
|---|---|---|
| 경로 계획 실패 | `GridBased plugin failed to plan ... Failed to create plan` | 208 (NO_VALID_PATH) |
| 경로 추종 실패 | `controller_server: Failed to make progress` | |
| Spin 중단 | `Collision Ahead - Exiting Spin`, `ros2 action send_goal /spin ...` 결과 `ABORTED` | 703 (COLLISION_AHEAD) |

- 208과 703은 `send_goal` 결과에서 직접 확인한 값입니다.

### 3.3 Costmap
- **global costmap**은 플래너가 지도 전체에서 경로를 계산할 때 쓰고(static + obstacle + inflation, 1Hz), **local costmap**은 컨트롤러(MPPI)가 지금 움직일 궤적을 고를 때 쓰는 로봇 주변 3m × 3m rolling window입니다(voxel + inflation, 5Hz).
- `robot_radius` : 로봇을 원으로 보고, 장애물에서 이 반지름 안쪽 칸을 "로봇이 들어갈 수 없는 칸"으로 처리합니다. 크면 좁은 곳에 경로가 생기지 않고, 출발점이 벽 근처면 경로 계획이 바로 실패합니다.
- global costmap에도 obstacle layer가 있어서 LiDAR 스캔이 반영됩니다. 그래서 **위치 추정이 틀리면 실제 벽의 스캔이 지도의 엉뚱한 곳에 장애물로 찍히고**, 이 가짜 장애물이 경로를 막을 수 있습니다.

### 3.4 AMCL
- AMCL은 파티클 필터입니다. 파티클 하나하나가 "로봇이 여기 있을 것"이라는 후보이고, 새 LiDAR 스캔이 지도와 잘 맞는 후보에 가중치를 주고 다시 뽑는 과정을 반복해 한 곳으로 모읍니다.
- 갱신은 로봇이 0.25m 이동(`update_min_d`)하거나 0.2rad 회전(`update_min_a`)할 때마다 일어납니다. 그래서 제자리 Spin도 위치를 고치는 동작이 됩니다. Spin 3.14는 약 15번, Spin 6.28 두 번은 약 60번 갱신할 기회가 됩니다.
- `/initialpose`(2D Pose Estimate)를 받으면 기존 파티클을 버리고, 준 위치를 중심으로 covariance만큼 퍼진 파티클을 새로 만듭니다. yaw 분산 0.0685는 표준편차 약 0.26rad(약 15°)입니다.
- `recovery_alpha_fast`, `recovery_alpha_slow`가 0이라 위치를 잃어도 무작위 파티클을 새로 넣지 않습니다. 그래서 실제 위치가 파티클 범위 밖에 있으면 스캔을 더 받아도 실제 위치로 갈 수 없습니다.
- `reinitialize_global_localization` 서비스(`ReinitializeGlobalLocalization` 노드)는 파티클을 **지도의 빈 공간 전체에 다시 뿌립니다**. 실제 위치가 어디든 후보에 들어가지만, 모으려면 회전이 더 필요하고 비슷한 모양의 다른 곳으로 모일 수도 있습니다.

## 4. 수행 과정

### 4.1 패키지 구성 (강사님 Project02 안내 1~5번)

- `ros2 pkg create --build-type ament_python 11_bt`로 패키지를 만들고, `/opt/ros/jazzy/share`의 `nav2_tree_nodes.xml`과 원본 BT 2개를 `original/`에 복사한 뒤, `edit/`에 복사해 `nav_to.xml`, `nav_thru.xml`로 이름을 바꿨습니다.
- `nav2_params.yaml`은 `10_costmap`에서 복사했습니다. 안내에는 `nav_bringup_bt.launch.py` 실행 명령만 있어서, `10_costmap`의 launch 파일을 복사해 패키지 이름만 바꿨습니다 (5.2).
- 처음 실행했을 때 `bt_navigator`가 `inactive`로 남고 `Action server is inactive. Rejecting the goal.`이 나왔습니다. 로그를 처음부터 보니 global costmap이 `map` 프레임을 기다리다가 **2D Pose Estimate를 받은 뒤에야** 활성화되고, 그다음 `bt_navigator`가 켜졌습니다. 초기 위치를 주기 전에 상태를 확인해서 `inactive`로 보였던 것입니다.

### 4.2 원본 Behavior Tree 해석

![원본 Behavior Tree (Groot2)](pictures/11_bt_groot2_original.png)

- 전체 노드 구조는 8.1 트리에서 "원본과 같음" 표시로 확인할 수 있습니다.
- **주행** (`PipelineSequence`) : 1초마다 경로를 다시 계산(`RateController 1Hz`)하면서 그 경로를 따라갑니다. 주행 중 `Passing new path to controller.`가 1초 간격으로 찍히는 이유입니다. 경로 계획과 경로 추종은 각각 실패하면 해당 costmap만 비우고 한 번 더 시도합니다.
- **복구** (`Sequence` → `ReactiveFallback` → `RoundRobin`) : 그래도 실패하면, 에러가 Recovery로 나아질 종류일 때만 `RoundRobin`이 비우기, Spin 1.57, Wait 5.0, BackUp 0.30을 **실패할 때마다 하나씩 순서대로** 실행합니다. 새 목표가 오면(`GoalUpdated`) 복구를 멈춥니다. 바깥 `RecoveryNode`(`number_of_retries=6`)가 이 과정을 6번까지 반복하고, 그래도 실패하면 `Goal failed`로 끝납니다.

### 4.3 원본 Behavior Tree 실패 기록
같은 조건으로 수정본과 비교하기 위해, 수정 전 원본이 어떻게 실패하는지 로그로 남겼습니다.

**(1) 정상 초기 위치에서도 실패** (`logs/original_bt_nav2_log_20261209_1515.txt`, global `robot_radius` 0.5)

- 경로 계획 실패가 4번 이어지며 RoundRobin 차례대로 costmap 비우기 → Spin 1.57rad → Wait 5초(실제 약 5.8초) → BackUp 0.3m가 실행됐고, BackUp 뒤 경로 계획이 성공했습니다 (로그 337~366줄).
- 이후 `Failed to make progress`가 2번 나서 비우기 → Spin이 실행됐고, 재시도 6회를 다 써서 `Goal failed`로 끝났습니다 (로그 406~482줄).

**(2) 시나리오 A, Initial Pose 오류** (`logs/original_bt_scenarioA_wrong_pose_log_20261209.txt`, global `robot_radius` 0.5)
- 초기 위치를 (1.747, -0.563, 1.87rad)로 틀리게 주자 처음부터 끝까지 경로 계획만 실패했고, (1)과 같은 순서로 복구하다 약 20초 만에 재시도 6회를 다 써서 `Goal failed`로 끝났습니다. 로봇은 거의 제자리인데 추정 위치가 (1.69, -0.54)에서 (1.08, -0.38)까지 바뀌었고, 특히 Spin 직후에 크게 바뀌었습니다.

**(3) global `robot_radius`를 0.22로 바꾼 뒤** (5.3)

![틀린 위치에서 Goal succeeded](pictures/11_bt_wrong_goal_succeeded.png)

- 틀린 초기 위치로도 경로 계획과 주행이 성공해 `Goal succeeded`가 나왔지만, 실제 로봇은 엉뚱한 곳에 있었습니다. 스캔(빨간 점)이 지도의 벽과 어긋나 있습니다. 원본은 실패가 나야 복구를 시작하므로, **실패로 드러나지 않는 위치 추정 오류는 감지하지 못합니다.**
- 경로 옆에 큰 상자를 놓았을 때(`pictures/11_bt_gazebo_obstacle.png`)는 1Hz 재계획으로 우회 경로가 나와 복구 없이 도착했습니다 (`videos/11_bt_rviz_obstacle_goal_succeeded.mov`). 그래서 시나리오 B는 **우회로가 없도록 통로를 완전히 막는 위치**(6.5)로 다시 정했습니다.

## 5. 파일 세부 설명과 파라미터 수정 과정

### 5.1 `config/nav2_params.yaml`
`10_costmap`의 설정을 복사하고, 수업가이드 42번의 두 줄을 `NavigateThroughPosesNavigator` plugin 줄 밑에 추가했습니다. 나머지(AMCL, MPPI, costmap 레이어 등)는 `10_costmap`과 같습니다.

```yaml
default_nav_to_pose_bt_xml: "$(env HOME)/robot_navigation/colcon_ws/src/11_bt/behavior_trees/edit/nav_to.xml"
default_nav_through_poses_bt_xml: "$(env HOME)/robot_navigation/colcon_ws/src/11_bt/behavior_trees/edit/nav_thru.xml"
```

- src 폴더의 `edit/` 파일을 직접 가리키므로, `nav_to.xml`을 고친 뒤에는 빌드 없이 Nav2만 다시 실행하면 됩니다. 적용된 경로는 `ros2 param get /bt_navigator default_nav_to_pose_bt_xml`로 확인했습니다.
- `$(env HOME)`은 launch 치환식입니다. launch 파일이 이 yaml을 `ParameterFile(..., allow_substs=True)`로 읽어 실행할 때 홈 경로로 바뀌므로, 사용자 이름이 다른 PC에서도 그대로 실행됩니다. 수업가이드처럼 `"$HOME/..."`을 쓰면 bt_navigator가 문자열을 그대로 파일 경로로 열어 바뀌지 않습니다.

### 5.2 `launch/nav_bringup_bt.launch.py`, `setup.py`
- launch는 `10_costmap`의 것(`nav2_bringup`의 `bringup_launch.py` 구조)을 복사해 `localization_launch.py`(map_server, AMCL)와 `navigation_launch.py`(planner, controller, behavior, bt_navigator 등)를 실행합니다. 바꾼 곳은 `params_file` 기본값을 정하는 `bringup_dir2 = get_package_share_directory('11_bt')`(원래 `'10_costmap'`) 한 줄이라, `params_file:=`를 생략하면 install 폴더의 `11_bt/config/nav2_params.yaml`을 씁니다.
- `setup.py`의 `data_files`에 `glob('launch/*.launch.py')`, `glob('config/*.yaml')`을 share 폴더로 설치하는 두 줄을 추가했습니다 (`from glob import glob` 포함).

### 5.3 파라미터 수정 과정

| 파일, 파라미터 | 변경 | 이유와 근거 |
|---|---|---|
| `nav2_params.yaml` global costmap `robot_radius` | 0.5 → 0.22 | custom_world 지도는 4.8m × 4.8m로 좁아, 0.5m로는 벽 근처 출발점이 "들어갈 수 없는 칸"이 되어 경로 계획이 바로 실패했습니다 (4.3의 (1)). Nav2 기본값이자 local costmap과 같은 0.22로 맞춘 뒤에는 정상 출발 시 실패가 없었습니다 (6.4의 3a). |
| `nav_to.xml` 바깥 `RecoveryNode`의 `number_of_retries` | 6 → 8 | Recovery 4단계를 두 바퀴 (8.2) |
| `nav_to.xml` `RoundRobin` 내부 | 원본 4개 동작 → 4단계 Sequence | 8장, 순서를 한 번 바꿈 (8.3) |
| `nav_to.xml` `ReinitializeGlobalLocalization`의 `server_timeout` | 20(기본값) → 1000, `ForceSuccess`로 감쌈 | AMCL 응답이 20ms를 넘어 BT가 실패로 처리하고 Spin을 건너뛴 문제(E2) 해결 (8.2) |

- 맥북 VM에서 MPPI가 목표 20Hz 대신 5.7Hz밖에 내지 못해 `Failed to make progress`가 난 적이 있어 임시 설정을 시험했지만, 다시 확인했을 때 제출용 설정으로도 `/cmd_vel`이 약 20Hz로 나와 **모든 테스트는 `nav2_params.yaml`로 진행했습니다.**
- Groot2 에디터에서 빈 포트를 XML에 쓰지 않는 옵션을 켜고 저장해, 값을 주지 않은 포트(`server_name` 등)는 `nav_to.xml`에 기록되지 않습니다. 끝의 `TreeNodesModel`은 Groot2용 노드 목록으로 트리 동작과 관계없습니다. `Wait`, `BackUp`, `ReinitializeGlobalLocalization`은 Groot2 노드 목록에 없어서 Model Importer로 포트를 직접 등록했습니다.

## 6. Recovery 동작 테스트 (설계 근거)
원본의 Recovery가 Localization 실패를 잘 고치지 못한 이유를 확인하고, 수정할 트리에 넣을 노드와 값을 정하기 위해 Recovery 동작만 따로 실행해 봤습니다. 모두 제출용 `nav2_params.yaml`(global `robot_radius` 0.22)로 진행했습니다.

### 6.1 Spin 소요 시간
`total_elapsed_time` 기준 1.57rad 1.76~1.89초, 3.14rad 3.31~3.38초, 6.28rad 6.44~6.53초로, 약 1rad/s로 회전합니다.

### 6.2 테스트 1 : Spin만으로 위치 추정이 고쳐지는가
순서 : 로봇 되돌리기 → 정확한 초기 위치 → **방향만 틀린 초기 위치** → Spin 한 번 → `/amcl_pose` 확인. 실제 위치 (-2.0, -0.5)에서 제자리 회전했다고 보고, Spin 3.14 후 180°, 6.28 후 0°로 비교했습니다.

| 시도 | 오차 | Spin | AMCL 방향 | 방향 오차 | AMCL 위치 | 위치 오차 | 판단 |
|---|---|---|---|---|---|---|---|
| 1 | 20° | 3.14 | 약 187° | 약 7° | (-1.78, -0.36) | 약 0.26m | 거의 고쳐짐 |
| 2 | 20° | 6.28 | 약 -11° | 약 11° | (-1.83, -0.38) | 약 0.21m | 거의 고쳐짐 |
| 3 | 90° | 3.14 | 약 284° | 약 104° | (-1.78, -0.01) | 약 0.54m | 안 고쳐짐 |
| 4 | 90° | 6.28 | 약 107° | 약 107° | (-1.74, 0.17) | 약 0.68m | 안 고쳐짐 (악화) |

| 90° 오차, Spin 전 | Spin 3.14 후 | Spin 6.28 후 |
|---|---|---|
| ![](pictures/test1_90deg_wrongpose_before_spin.png) | ![](pictures/test1_90deg_spin3p14_after.png) | ![](pictures/test1_90deg_spin6p28_after.png) |

- AMCL 방향은 쿼터니언에서 yaw = 2 × atan2(z, w)로 계산했습니다. 테스트 1, 2의 로그는 `logs/test1_spin.txt`입니다.
- **결과 분석** : 20°는 초기 파티클 범위(표준편차 약 15°) 근처라 Spin으로 스캔을 더 받자 고쳐졌습니다. 90°는 실제 방향 근처에 파티클이 없어서, Spin을 해도 틀린 후보 사이에서만 옮겨 다니다 오히려 나빠졌습니다 (3.4). 20°에서 3.14와 6.28의 차이는 뚜렷하지 않았습니다.

### 6.3 테스트 2 : ReinitializeGlobalLocalization + Spin
순서 : 로봇 되돌리기 → 정확한 초기 위치 → **방향 90° 틀린 초기 위치** → `ros2 service call /reinitialize_global_localization std_srvs/srv/Empty` → Spin 6.28 한 번 또는 두 번.

- Spin 한 바퀴 : 1번은 다른 곳으로 잘못 수렴(`videos/test2_try1_reinit_spin1x_wrong_convergence.mov`), 1번은 Spin이 2.34초 만에 `ABORTED`(`error_code: 703`, `videos/test2_try2_reinit_spin_aborted_703.mov`)
- Spin 두 바퀴 : 2번 모두 실제 위치 근처로 수렴 (`videos/test2_try3_reinit_spin2x_near_true.mov`, `videos/test2_try4_reinit_spin2x_converged_best.mov`)
- 두 바퀴 후 `/amcl_pose`(실제 (-2.0, -0.5), 0° 가정) : A (-1.76, -0.27), 위치 오차 약 0.33m, 방향 오차 약 9°, 방향 표준편차 약 70° / B (-1.69, -0.15), 약 0.47m, 약 12°, 약 86°
- **결과 분석** : Spin만으로는 100° 넘게 틀렸던 90° 오차가, 파티클을 지도 전체에 다시 뿌린 뒤 두 바퀴 돌자 방향 오차 10° 안팎, 위치 오차 0.3~0.5m까지 줄었습니다. 방향 표준편차가 70~86°로 아직 커서 완전히 수렴한 상태는 아니고, 이후 주행하며 좁혀질 것으로 봅니다. 한 바퀴만 돌았을 때는 잘못 수렴하거나 Spin이 중단되어 불안정했습니다.
- Spin 중단(703)은 `gz`로 순간이동시킨 이동을 바퀴 오도메트리가 모르기 때문에, local costmap에 남은 장애물이 로봇 주변의 엉뚱한 곳에 남아 충돌로 판단된 것으로 추정합니다. 이후 되돌린 직후 costmap을 비우는 단계를 추가했습니다.

### 6.4 테스트 3 : 시나리오 A에서 경로 계획 실패가 나는 조건 (원본 트리)
순서 : 로봇 되돌리기 → 정확한 초기 위치 → **틀린 초기 위치** → costmap 비우기 → 목표 (0.47, 0.26).

| 시도 | 틀린 초기 위치 | 결과 | 실행된 복구 | 최종 | 로그 |
|---|---|---|---|---|---|
| 3a | (-2.3, -0.5), 0° | 실패 없음 | 없음 | `Goal succeeded` | `logs/test3a.txt` |
| 3b | (-2.0, -0.5), 180° | 처음부터 경로 계획 실패 | 비우기 → Spin → Wait → BackUp → 비우기 → Spin | `Goal failed`, 208, 약 19.4초 | `logs/test3b.txt` |
| 3c | (-2.0, 0.5), 0° | 처음부터 경로 계획 실패 | 비우기 → Spin → Wait → BackUp → 비우기 → Spin | `Goal failed`, 208, 약 19.3초 | `logs/test3c.txt` |

| 3b 틀린 위치 (가짜 장애물) | 3b 실패 |
|---|---|
| ![](pictures/test3_b_180deg_wrongpose_phantom_box.png) | ![](pictures/test3_b_180deg_goal_failed_208.png) |

- **3a** : 0.3m 오차는 초기 파티클 범위(위치 표준편차 0.5m) 안이라 AMCL이 주행하며 스스로 고친 것으로 봅니다. `logs/test3a.txt`는 이후 같은 파일명으로 다시 실행한 기록(bringup 실패로 중단)에 덮어써져 3a의 결과가 들어 있지 않고, 결과는 실행 당시 화면(`pictures/test3_a_wall_side_before_goal.png`, `pictures/test3_a_wall_side_goal_succeeded.png`)으로 남겼습니다.
- **3b (180°)** : 추정 위치가 (-1.94, -0.45) → (-1.58, 0.38)로 실제 위치에서 **점점 멀어졌습니다**. 방향이 반대라 실제 벽의 스캔이 거꾸로 찍혀 **로봇을 둘러싼 가짜 장애물**이 생겼고, costmap을 비워도 다음 스캔에서 다시 생겨 경로가 나오지 않았습니다.
- **3c (1m)** : 추정 위치가 (-1.88, 0.44) → (-1.75, -0.34)로 Spin과 BackUp 때마다 **실제 위치 쪽으로 다가갔지만**, 오차가 약 0.3m까지 줄었을 때 재시도 6회가 끝나 포기했습니다.
- 두 경우 모두 원본의 Wait(약 5.8초)는 위치 추정 오류에 효과가 없었습니다. 3b, 3c를 수정한 트리의 시나리오 **A2, A1**로 사용했습니다.

### 6.5 테스트 4 : 시나리오 B, 통로를 완전히 막는 장애물 (원본 트리)
순서 : 상자를 (-1.22, -0.96)에 놓기 → 로봇 되돌리기 → **정확한** 초기 위치 → costmap 비우기 → 목표 (0.47, 0.26).

![상자 위치](pictures/test4_box_placed_x-1p22_y-0p96.png)

| 시도 | 조건 | 최종 | 기록 |
|---|---|---|---|
| 4a | 상자를 그대로 둠 | `Goal failed`, 약 27.3초 | `logs/test4a.txt`, `videos/test4a_box_blocked_spin_collision_goal_failed.mov` |
| 4b | Wait 중에 상자 삭제 | `Goal succeeded`, 약 28.1초 | `videos/test4b_box_removed_during_wait_goal_succeeded.mov` (`logs/test4b.txt`는 이후 실행에 덮어써져 Nav2 시작 부분만 남음, 결과는 테스트 당시 grep 출력으로 기록) |

- 위치 추정은 맞는데도 **시나리오 A와 똑같이 경로 계획 실패(208)**로 나타났습니다. 에러 종류만으로는 "위치가 틀렸는지, 장애물이 막았는지"를 구분할 수 없습니다.
- 4a에서 Spin 3번과 BackUp 2번이 모두 `Collision Ahead`로 중단되었고, 중단된 Spin을 거치며 맞던 추정 위치가 (-1.90, -0.42)에서 (-1.80, -0.26)으로 조금씩 밀렸습니다 (8.3과 관련). 4b는 장애물이 사라지는 경우 Wait가 효과가 있다는 것을 보여줍니다.

## 7. 설계 방향 (테스트 결과 정리)
위치 오류(6.4)와 장애물(6.5)이 같은 경로 계획 실패(208)로 나타나 원인을 구분할 수 없으므로, 원인을 가리지 않고 **가벼운 복구부터 무거운 복구 순서**로 Wait, Spin 3.14, BackUp, ReinitializeGlobalLocalization + Spin 두 바퀴의 4단계를 두었습니다. 여기에 가짜 장애물(6.4의 3b)과 Spin 중단(6.3, 6.5의 4a)에 대비한 costmap 비우기와 `ForceSuccess`, 재시도 6회가 약 19초 만에 소진된 것(6.4)에 대비한 재시도 8회를 더했습니다. 단계별 근거는 8.2에 있습니다.

## 8. 수정한 Behavior Tree

### 8.1 최종 트리 (Groot2)

![최종 Behavior Tree 전체 (Groot2)](pictures/new_bt_groot2_final_full.png)

| 주행 부분(원본과 같음, 재시도만 8)과 복구 ① WaitForObstacle(오른쪽 아래) | 복구 ②~④ LocalizationFix, MakeSpace, GlobalRelocalization |
|---|---|
| ![주행 부분과 복구 1단계](pictures/new_bt_groot2_main_navigation.png) | ![복구 부분 2~4단계](pictures/new_bt_groot2_recovery.png) |

```text
RecoveryNode (NavigateRecovery, number_of_retries=8)          ← 원본 6
├── PipelineSequence (NavigateWithReplanning)                 ← 원본과 같음
│   ├── ControllerSelector (FollowPath), PlannerSelector (GridBased)
│   ├── RateController (hz=1.0)
│   │   └── RecoveryNode (ComputePathToPose, number_of_retries=1)
│   │       ├── ComputePathToPose
│   │       └── Sequence : WouldAPlannerRecoveryHelp → ClearEntireCostmap (global)
│   └── RecoveryNode (FollowPath, number_of_retries=1)
│       ├── FollowPath
│       └── Sequence : WouldAControllerRecoveryHelp → ClearEntireCostmap (local)
└── Sequence (복구)                                           ← 원본과 같음
    ├── Fallback : WouldAControllerRecoveryHelp / WouldAPlannerRecoveryHelp
    └── ReactiveFallback (RecoveryFallback)
        ├── GoalUpdated
        └── RoundRobin (RecoveryActions)                      ← 교체 (원본 : 비우기 → Spin 1.57 → Wait 5.0 → BackUp 0.30)
            ├── ① WaitForObstacle      : 비우기(local) → 비우기(global) → Wait 5.0
            ├── ② LocalizationFix      : 비우기(local) → ForceSuccess(Spin 3.14) → 비우기(global)
            ├── ③ MakeSpace            : ForceSuccess(BackUp 0.30) → 비우기(local) → 비우기(global)
            └── ④ GlobalRelocalization : ForceSuccess(Reinit, server_timeout 1000) → 비우기(local) → ForceSuccess(Spin 6.28) × 2
                                         → 비우기(local) → 비우기(global)
```

전체 XML은 `11_bt/behavior_trees/edit/nav_to.xml`에 있습니다.

### 8.2 Behavior Tree 해석

**동작 흐름** : 주행 부분은 원본과 같이 1Hz로 경로를 다시 계산하며 따라가고, 실패하면 해당 costmap을 비우고 한 번 더 시도합니다. 그래도 실패하면 `RoundRobin`이 ①~④ 중 **한 단계**(`Sequence`라서 안의 동작을 순서대로 모두 실행)를 실행하고, 바깥 `RecoveryNode`가 주행을 다시 시도합니다. 또 실패하면 다음 단계로 넘어가며, 재시도 8회는 ①②③④①②③④ 두 바퀴입니다. 그래도 실패하면 `Goal failed`로 끝납니다.

**단계별 역할**

| 단계 | 대상 | 동작 | 값과 근거 |
|---|---|---|---|
| ① WaitForObstacle | 사라지는 장애물 | costmap을 비우고 5초 기다림 | 원본과 같은 5.0초. 장애물이 사라지는 경우 효과가 있었음 (6.5의 4b). 위치를 건드리지 않는 가장 가벼운 복구라 맨 앞에 둠 (8.3) |
| ② LocalizationFix | 작은 위치 오차 | 제자리 반 바퀴 회전으로 AMCL 갱신 | 3.14 : 20° 오차를 고쳤고(6.2), 6.28과 효과 차이가 뚜렷하지 않아 시간이 짧은 쪽(약 3.3초)을 선택 |
| ③ MakeSpace | 벽, 장애물에 붙은 경우 | 0.3m 후진 후 costmap 비우기 | 원본과 같은 0.30m, 0.15m/s. 원본 4.3의 (1)에서 후진 후 경로 계획이 성공했음 |
| ④ GlobalRelocalization | 큰 위치 오차 | 파티클을 지도 전체에 다시 뿌리고 두 바퀴 회전 | 한 바퀴는 잘못 수렴하거나 중단, 두 바퀴는 실제 위치 근처로 수렴 (6.3). 가장 무겁고 위치를 크게 바꾸므로 마지막에 둠 |

**공통 설계**
- **costmap 비우는 위치** : Spin 앞에서는 local costmap을 비워 남은 장애물 때문에 Spin이 중단되지 않게 했습니다 (6.3의 703). 위치를 고친 뒤에는 global costmap을 비워, 틀린 위치에서 찍힌 가짜 장애물(6.4의 3b)을 지웁니다.
- **`ForceSuccess`** : Spin과 BackUp은 장애물 근처에서 `Collision Ahead`로 자주 실패합니다 (6.5). `RoundRobin`은 자식이 실패하면 같은 tick에 다음 자식으로 넘어가므로, 감싸지 않으면 그 단계의 나머지가 건너뛰어지고 다음 단계까지 연달아 실행됩니다. B1 로그에서 `spin failed` 직후 다음 노드가 실행된 것을 확인했습니다 (9.4).
- **Reinit의 `server_timeout` 1000과 `ForceSuccess`** : BT의 서비스 노드는 기본으로 응답을 20ms(`default_server_timeout`)까지만 기다립니다. E2(9.6)에서 AMCL은 약 31ms에 재초기화를 마쳤는데 BT가 시간 초과로 실패 처리해, `RoundRobin`이 같은 tick에 ①로 넘어가 **파티클만 흩고 두 바퀴 Spin은 건너뛰었습니다.** 그래서 이 노드만 최대 1초까지 기다리고, 넘어도 성공으로 넘겨 Spin이 반드시 돌게 했습니다. 수정 후 A2에서 Reinit 직후 Spin이 두 번 도는 것을 확인했습니다 (`logs/timeoutfix_A2.txt`, 약 50.2초에 성공).
- **Spin `time_allowance` 10.0, 재시도 8** : Spin 6.28이 약 6.5초 걸리므로(6.1) 여유를 두었고, 첫 바퀴의 ④가 위치를 고친 뒤 ①~③이 다시 필요할 수 있어 4단계를 두 바퀴 돌게 했습니다.

### 8.3 개선 과정 : 1차 트리 → 최종 트리 (순서 변경)

1차 트리는 순서가 **Spin → Wait → BackUp → Reinit**이었습니다. 시나리오 B2(상자를 복구 중에 삭제)를 두 번 테스트했는데, 두 번 모두 상자가 없어진 뒤에도 경로 계획이 계속 실패했고 ④까지 가서야 성공했습니다 (약 42.8초, 42.9초). Spin 전후 추정 위치는 첫 촬영 (-1.93, -0.43) → (-1.73, -0.22), 재촬영(`new_4b.txt`) (-1.94, -0.41) → (-1.72, -0.16)이었습니다.



https://github.com/user-attachments/assets/48f615c4-55dd-4b1f-8d06-61065454981a



- 실제 로봇은 (-2.0, -0.5)에서 제자리 회전만 했는데, Spin 뒤 추정 위치가 두 번 모두 약 0.3m 밀렸습니다. 재촬영에서는 Wait 도중에 상자를 지웠는데도 Wait 다음 경로 계획이 실패했습니다. 원본 트리의 4a에서도 상자가 있는 상태의 Spin 뒤 추정 위치가 약 0.2m 밀렸습니다 (6.5).
- **추론** : 지도에 없는 상자가 스캔에 보이는 상태에서 Spin하면 AMCL이 상자를 지도의 벽과 잘못 맞춰 위치가 밀리고, 밀린 위치에서 찍힌 벽 스캔이 좁은 통로를 막아 상자가 사라져도 경로가 나오지 않은 것으로 봅니다. 직접 검증하지는 않았습니다.

그래서 위치를 건드리지 않는 **Wait를 맨 앞**으로 옮겼습니다. `nav_to.xml`에서 `WaitForObstacle` 블록을 `LocalizationFix` 위로 옮기기만 하면 되는 변경입니다. 결과는 9.2에 있습니다.

## 9. 결과 분석

### 9.1 비교 조건
- 원본 트리와 수정한 트리를 같은 명령(2장)과 같은 목표 (0.47, 0.26)로 테스트했습니다.
- 소요 시간은 로그의 **첫 경로 계획 실패부터 `Goal succeeded` 또는 `Goal failed`까지**입니다. 시나리오 A1 = 6.4의 3c, A2 = 6.4의 3b, B1 = 6.5의 4a, B2 = 6.5의 4b와 같은 조건입니다.

### 9.2 원본 대비 결과

| 시나리오 | 원본 트리 | 1차 트리 | 최종 트리 | 최종 트리에서 해결한 단계 |
|---|---|---|---|---|
| A1 : 위치 1m 오차 | 실패, 약 19.3초 | 성공, 약 18.3초 (`new_3c.txt`) | **성공, 약 43.5초** (`reorder_A1.txt`) | ④ |
| A2 : 방향 180° 오차 | 실패, 약 19.4초 | 성공, 약 42.7초 (`new_3b.txt`) | **성공, 약 53.5초** (`reorder_A2.txt`) | ④ |
| B1 : 상자 유지 | 실패, 약 27.3초 | 실패, 약 33.2초 (`new_4a.txt`) | 측정하지 않음 (아래 참고) | 탈출 불가 |
| B2 : 상자 삭제 | 성공, 약 28.1초 | 성공, 약 42.8초 / 42.9초 | **성공, 약 27.8초** (`reorder_B2.txt`) | ③ 이후, ④ 없이 |

- 원본이 실패한 위치 오류(A1, A2)를 모두 복구했습니다. 장애물이 사라지는 경우(B2)는 순서를 바꾼 뒤 원본과 같은 수준(약 28초)으로 복구했고, 위치 추정도 유지했습니다.
- B1은 최종 트리로 다시 측정하지 않았습니다. 상자가 그대로라 4단계를 모두 돌고 8회 뒤 실패하는 동작은 같을 것으로 예상합니다.
- 최종 트리의 A1, A2, B2는 Reinit `server_timeout` 수정(8.2) 전에 측정했습니다. 세 번 모두 Reinit 시간 초과는 없었고 ④의 Spin 두 바퀴가 정상 실행되었습니다. 수정 후에는 A2를 다시 실행해 약 50.2초에 성공하는 것을 확인했습니다 (`logs/timeoutfix_A2.txt`).

### 9.3 시나리오 A (위치 오류) 분석
- 최종 트리에서는 A1, A2 모두 ①~③으로는 해결되지 않고 ④ 직후 경로 계획이 성공했습니다.
- 1차 트리의 A1(`new_3c.txt`)은 맨 앞의 Spin 3.14 뒤 추정 위치가 (-1.89, 0.44)에서 (-1.85, -0.24)로 실제 위치에 약 0.3m까지 다가가, ④ 없이 약 18.3초에 성공했습니다. 최종 트리(`reorder_A1.txt`)에서는 같은 Spin(②) 뒤 추정 위치가 (-1.69, 0.01)로 실제 위치와 약 0.5m 떨어져 있어 경로 계획이 계속 실패했고, ④까지 갔습니다. 시나리오마다 한 번씩만 측정해서 Spin 결과가 실행마다 얼마나 달라지는지는 확인하지 못했습니다.
- A2(180°)에서는 ②의 Spin 뒤 추정 위치가 (-1.97, -0.41)에서 (-1.85, 0.80)으로 오히려 1.2m 멀어졌습니다. 6.2, 6.4에서 본 "큰 오차에서 Spin은 악화"와 같은 결과입니다. 이때 틀린 위치에서 경로가 잠깐 나와 FollowPath가 실행되다가 다시 실패해 ④로 넘어간 것으로 보입니다 (로그상 약 9초의 경로 계획 실패 공백).
- **RViz의 순간이동** : ④의 `ReinitializeGlobalLocalization`이 실행되는 순간으로, 터미널에 `amcl: Initializing with uniform distribution`, `Global initialisation done!`이 찍힙니다. RViz의 로봇은 AMCL 추정 위치에 그려지므로 파티클이 지도 전체로 흩어지면 튀었다가, 두 바퀴 동안 파티클이 모이며 제자리로 돌아옵니다. 같은 시간 Gazebo의 실제 로봇은 제자리에서 회전만 합니다.

### 9.4 시나리오 B (장애물) 분석

**B2 (최종 트리)** : `logs/reorder_B2.txt`, `videos/new_bt_reorder_B2_box_removed_goal_succeeded.mov`
- 진행 : ① Wait → ② Spin(성공) → ③ BackUp(성공) → costmap 비우기 → 경로 계획 성공 → 도착. ④는 실행되지 않았습니다. ②의 Spin 중 추정 위치 변화는 0.14m로, 1차 트리(약 0.3m)보다 작았습니다. 이번에는 Spin이 상자가 사라진 뒤에 돌았기 때문으로 보이며, 8.3의 추론과 맞는 결과입니다.
- 상자는 영상과 로그 시각을 맞춰 보면 Wait가 끝난 직후(약 0.5초 뒤, 오차 1초 안팎)에 삭제되었습니다. Spin 뒤에도 경로 계획이 두 번 실패하고 ③ 뒤에 성공했는데, 후진으로 벽에서 떨어진 것과 남은 상자 흔적을 지운 것 중 무엇이 결정적이었는지는 로그로 구분할 수 없습니다.

**B1 (1차 트리)** : `logs/new_4a.txt`


https://github.com/user-attachments/assets/58ab8f4e-cc3f-4876-9970-89e81c3026ff


- ①②③④①②③④ 8회를 모두 실행한 뒤 `Goal failed`로 끝났습니다. 탈출할 수 없는 상황이므로 예상한 결과이고, 정해진 횟수 뒤에 포기하는 것을 확인했습니다. Spin과 BackUp은 매번 `Collision Ahead`로 실패했지만 바로 다음 노드(costmap 비우기, ④의 두 번째 Spin)가 실행되어, `ForceSuccess`가 의도대로 동작했습니다.
- **부작용** : 처음에는 위치 추정이 맞았는데(-1.92, -0.43), ④가 파티클을 흩은 뒤 Spin이 충돌 판단으로 0.4~2.6초 만에 멈춰 파티클이 다시 모이지 못했습니다. 그래서 추정 위치가 (-0.08, -0.39), (-1.13, 0.25)처럼 엉뚱한 곳에 간 상태로 끝났습니다. 원본(4a)은 실패 후에도 위치 추정이 맞는 상태로 남습니다.

### 9.5 설계 절충 : 위치 오류에서 시간이 더 걸리는 이유

최종 트리는 위치 오류(A1, A2)에서 원본보다 2배 넘게 걸립니다 (약 43~54초). 최종 트리에서는 ①~③(약 15초)을 거친 뒤 ④에서 해결되었기 때문입니다. 위치 오류와 장애물이 모두 같은 경로 계획 실패(208)로 나타나 BT가 원인을 구분할 수 없으므로, 아래 이유로 이 순서를 택했습니다. 원인을 구분하는 Condition 노드가 있으면 위치 오류에서 바로 ④를 실행할 수 있습니다 (10장 개선 방향).

1. **빠른 실패보다 느린 성공** : 원본 트리는 위치 오류에서 약 19초 만에 `Goal failed`로 끝났습니다. 시간이 더 걸려도 목표에 도착하는 쪽이 낫다고 판단했습니다.
2. **장애물 상황을 빠르게 처리** : 사람이나 물건이 길을 막는 상황이 위치를 크게 잃는 상황보다 흔하다고 봤습니다. Nav2 개발진이 대학 건물에서 로봇 두 대로 22.8시간 주행한 실험에서도, 복구가 일어난 주된 경우는 붐비는 공간과 긴 복도에서 위치 신뢰도가 떨어진 경우였고, 후자는 Spin으로 회복되었습니다 ([Marathon 2 논문](https://arxiv.org/abs/2003.00368)). 그래서 위치를 건드리지 않는 가벼운 복구(①~③)를 앞에, 위치를 지도 전체로 흩는 ④를 마지막에 두었고, 그 결과 B2는 원본과 같은 수준(약 28초)으로 복구했습니다.


### 9.6 추가 테스트 : 극단적인 초기 위치와 좁은 틈 (최종 트리)

과제의 예외 상황을 더 넓게 보려고 두 종류를 추가로 시험했습니다. 좌표는 강사님 레포의 `custom_world` 지도에서 장애물까지의 거리를 계산해 정했습니다.

| 테스트 | 실제 로봇 위치 | 초기 위치 | 상자 | 결과 | 기록 |
|---|---|---|---|---|---|
| E1 : 먼 곳, 넓은 공간 | 스폰 (-2.0, -0.5) | (1.5, 0.3), 지도 반대편 | 없음 | `Goal succeeded`, 약 60.9초 | `logs/extreme_E1.txt` |
| E2 : 좁은 구석 | (-2.12, -0.36), 주변 벽까지 약 0.20m | (1.5, 0.3) | 없음 | 로봇이 움직이지 못하고 복구만 반복 (약 100초 동안 결과 없음) | `logs/extreme_E2.txt` |
| D1 : 틈 약 0.40m | 스폰 | 정확 | X -0.72, Y -0.96 | `Goal failed`, 8회 재시도, 약 84.7초 | `logs/gap_D1.txt` |
| D2 : 틈 약 0.50m | 스폰 | 정확 | X -0.62, Y -0.96 | `Goal succeeded`, 복구 없이 약 24.0초에 통과 | `logs/gap_D2.txt` |

<table>
  <tr><th>E1 : 먼 곳, 넓은 공간 (성공)</th><th>E2 : 좁은 구석 (복구 반복)</th></tr>
  <tr>
    <td><video src="https://github.com/user-attachments/assets/655159f8-8e0f-4fb5-8089-64a06477cb89" controls width="100%"></video></td>
    <td><video src="https://github.com/user-attachments/assets/29f73001-d4d9-4f27-ab81-98d5a9c3c332" controls width="100%"></video></td>
  </tr>
  <tr><th>D1 : 틈 0.40 m (실패)</th><th>D2 : 틈 0.50 m (성공)</th></tr>
  <tr>
    <td><video src="https://github.com/user-attachments/assets/26c79bb0-438b-4efc-a826-2e016b247e11" controls width="100%"></video></td>
    <td><video src="https://github.com/user-attachments/assets/4c292f47-a776-4aea-92ba-7f6faad08296" controls width="100%"></video></td>
  </tr>
</table>

- **E1 (먼 곳)** : 틀린 위치에서 찍힌 벽 스캔이 가짜 장애물이 되어(6.4의 3b와 같은 현상, 추정) 처음부터 경로 계획이 실패해 복구가 시작됐습니다. ①→②→③→④를 거친 뒤 추정 위치가 (-1.52, -0.33)으로 실제 위치에 약 0.5m까지 다가갔고, 한 라운드(①)를 더 돈 뒤 도착했습니다.
- **E2 (좁은 구석)** : ② Spin은 `Collision Ahead` 없이 약 14초 뒤 `spin failed`로 끝났고(3.14 회전은 원래 약 3.3초, `time_allowance` 10초), ③ BackUp은 시작하자마자 `Collision Ahead`로 실패했습니다. 이후 경로가 잠깐 나와 FollowPath가 돌았지만 `Failed to make progress`가 반복됐습니다. 움직임이 시작될 때마다 `[collision_monitor]: Robot to approach for 1.2 seconds away from collision`이 찍혔습니다. collision_monitor는 모든 속도 명령이 마지막에 거치는 안전장치로, 이번 설정(`FootprintApproach`)은 로봇 발자국(반지름 0.22m) 기준으로 1.2초 안에 부딪히지 않을 속도까지만 허용합니다.
- **해석 (추론)** : 벽에서 약 0.20m라 이미 발자국 안에 벽이 들어온 상태였습니다. 그래서 어떤 움직임도 곧 충돌로 판단되어 속도가 0이 되었고, 회전을 못 하니 AMCL도 갱신되지 않았습니다. 모든 복구 동작이 "움직여야" 효과가 있으므로, BT로는 빠져나올 수 없는 교착 상태입니다. 이 테스트에서 ④의 Reinit 시간 초과 문제를 발견해 고쳤습니다 (8.2).
- **D1, D2 (좁은 틈)** : 상자(1m)의 X만 바꿔 상자 모서리와 `box_obstacle` 사이 틈을 조절했습니다. 경로 계획은 장애물에서 `robot_radius`(0.22m) 안쪽 칸을 지나가지 못하므로, 지도로 계산했을 때 틈이 약 0.44~0.48m보다 넓어야 통과할 것으로 예상했고, 예상대로 0.50m(D2)는 복구 없이 통과했고, 0.40m(D1)는 경로가 나오지 않아 8회 재시도 후 실패했습니다. D1에서도 B1처럼 ④가 맞던 위치 추정을 흩어, 끝날 때 추정 위치가 벽 반대편(y 0.2~0.35)에 가 있었습니다. 실제 Burger의 폭은 약 0.2m라 물리적으로는 0.40m 틈도 지나갈 수 있습니다. 통과 여부를 정하는 것은 BT가 아니라 costmap의 `robot_radius`입니다.

## 10. 한계
- **실패로 드러나지 않는 위치 오류** : Recovery는 실패가 나야 실행됩니다. 위치 추정이 틀려도 경로 계획과 주행이 성공하면(4.3의 (3)) 복구가 실행되지 않습니다.
- **원인 구분 없음** : 위치 오류와 장애물이 같은 에러(208)로 나타나 정해진 순서로 복구합니다. 그래서 위치 오류에서는 ①~③에 약 15초를 쓰고, 탈출할 수 없는 장애물(B1)에서는 ④가 맞던 위치 추정을 망가뜨린 채 끝나 다음 목표 전에 초기 위치를 다시 줘야 합니다. **개선 방향**으로, ④ 앞에 "위치 추정이 불확실한지"를 확인하는 조건(예 : AMCL covariance가 기준보다 클 때만 Reinit)을 두면, 위치가 맞는 장애물 상황에서는 ④를 건너뛸 수 있을 것으로 봅니다. 기본 Nav2 노드에는 없어 직접 Condition 노드를 만들어야 하므로 이번에는 적용하지 않았습니다.
- **움직일 수 없는 위치** : 발자국(반지름 0.22m) 안에 벽이 들어온 위치에서는 collision_monitor가 모든 속도 명령을 막아 어떤 복구도 효과가 없습니다 (9.6의 E2). 빠져나오려면 BT 밖에서 collision_monitor 영역이나 `robot_radius`를 조정하거나, 안전장치를 우회하는 탈출 동작이 필요합니다.
- **좁은 틈** : `robot_radius` 0.22m 때문에 약 0.45m보다 좁은 틈은 경로 계획에서 막힙니다 (9.6의 D1). 반지름을 줄이면 다른 결과가 모두 바뀌므로 이번에는 그대로 두었습니다.
- **잘못된 수렴** : ReinitializeGlobalLocalization은 비슷한 모양이 있는 다른 곳으로 잘못 수렴할 수 있습니다 (6.3에서 1회 관찰).
