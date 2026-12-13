# 최종 프로젝트 3번 (narrow_world 동서남북 자율주행) 시뮬레이션용 런치.
# 261206 9_navigation의 my_nav_world.launch.py에서 월드만 narrow_world로 바꾸고
# 스폰 위치를 중앙 (0, 0)으로 둔다.
#
# 필요한 것
#   - 9_navigation 패키지 (burger 모델, Twist bridge 스폰 런치)
#   - export TURTLEBOT3_MODEL=burger
#   - worlds/는 setup.py로 설치하지 않으므로 소스 폴더의 월드를 읽는다
#     (~/robot_navigation/colcon_ws/src/final_project/worlds/narrow_world.world)

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    tb3_launch_dir = os.path.join(get_package_share_directory('turtlebot3_gazebo'), 'launch')
    spawn_launch_dir = os.path.join(get_package_share_directory('9_navigation'), 'launch')
    ros_gz_sim = get_package_share_directory('ros_gz_sim')

    world = os.path.join(
        os.path.expanduser('~'), 'robot_navigation', 'colcon_ws',
        'src', 'final_project', 'worlds', 'narrow_world.world')

    x_pose = LaunchConfiguration('x_pose')
    y_pose = LaunchConfiguration('y_pose')

    declare_x_pose_cmd = DeclareLaunchArgument(
        'x_pose', default_value='0.0', description='Spawn x (map center)')
    declare_y_pose_cmd = DeclareLaunchArgument(
        'y_pose', default_value='0.0', description='Spawn y (map center)')

    gzserver_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': ['-r -s -v2 ', world], 'on_exit_shutdown': 'true'}.items())

    gzclient_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': '-g -v2 ', 'on_exit_shutdown': 'true'}.items())

    robot_state_publisher_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(tb3_launch_dir, 'robot_state_publisher.launch.py')),
        launch_arguments={'use_sim_time': 'true'}.items())

    spawn_turtlebot_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(spawn_launch_dir, 'spawn_my_burger_edit.launch.py')),
        launch_arguments={'x_pose': x_pose, 'y_pose': y_pose}.items())

    set_env_vars_resources = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH',
        os.path.join(get_package_share_directory('turtlebot3_gazebo'), 'models'))

    ld = LaunchDescription()
    ld.add_action(declare_x_pose_cmd)
    ld.add_action(declare_y_pose_cmd)
    ld.add_action(gzserver_cmd)
    ld.add_action(gzclient_cmd)
    ld.add_action(spawn_turtlebot_cmd)
    ld.add_action(robot_state_publisher_cmd)
    ld.add_action(set_env_vars_resources)
    return ld
