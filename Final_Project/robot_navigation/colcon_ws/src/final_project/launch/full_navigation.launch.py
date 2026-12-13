# 실제 로봇 자율주행에 필요한 PC 쪽 노드를 한 번에 실행한다.
#   1. pcb_robot_state_publisher : URDF -> /tf_static
#   2. odom_dynamic_tf           : /odom -> odom -> base_footprint TF
#   3. nav_bringup_final         : map_server, AMCL, Nav2 (수정한 nav_to.xml 사용)
#   4. rviz2                     : final_config.rviz
# micro-ROS Agent와 ESP32 펌웨어는 따로 실행한다 (README 실행 방법 참고).

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory('final_project')
    launch_dir = os.path.join(pkg_dir, 'launch')
    ws_dir = os.path.join(os.path.expanduser('~'), 'robot_navigation', 'colcon_ws')

    map_yaml_file = LaunchConfiguration('map')
    rviz_config = LaunchConfiguration('rviz_config')

    declare_map_cmd = DeclareLaunchArgument(
        'map',
        default_value=os.path.join(ws_dir, 'map', 'final_map.yaml'),
        description='Full path to map yaml file to load')

    declare_rviz_config_cmd = DeclareLaunchArgument(
        'rviz_config',
        default_value=os.path.join(ws_dir, 'rviz', 'final_config.rviz'),
        description='Full path to the RViz config file')

    robot_state_publisher_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_dir, 'pcb_robot_state_publisher.launch.py')))

    odom_dynamic_tf_cmd = Node(
        package='final_project',
        executable='odom_dynamic_tf',
        name='odom_dynamic_tf',
        output='screen')

    nav_bringup_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_dir, 'nav_bringup_final.launch.py')),
        launch_arguments={
            'map': map_yaml_file,
            'use_sim_time': 'false',
            'autostart': 'true',
        }.items())

    rviz_cmd = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        output='screen')

    ld = LaunchDescription()
    ld.add_action(declare_map_cmd)
    ld.add_action(declare_rviz_config_cmd)
    ld.add_action(robot_state_publisher_cmd)
    ld.add_action(odom_dynamic_tf_cmd)
    ld.add_action(nav_bringup_cmd)
    ld.add_action(rviz_cmd)
    return ld
