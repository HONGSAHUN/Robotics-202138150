# turtlebot3_gazebo의 robot_state_publisher.launch.py를 바탕으로 수정 (12/12 수업 시연)
# - URDF를 final_project 패키지의 pcb_robot.urdf로 변경
# - 실제 로봇이므로 use_sim_time, TURTLEBOT3_MODEL, frame_prefix 제거

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    urdf_path = os.path.join(
        get_package_share_directory('final_project'),
        'urdf',
        'pcb_robot.urdf')

    # URDF 전체 텍스트를 robot_description 파라미터로 넘긴다
    with open(urdf_path, 'r') as infp:
        robot_desc = infp.read()

    return LaunchDescription([
        # URDF의 fixed joint들을 /tf_static으로 발행
        # (base_footprint -> base_link -> base_scan, 바퀴와 외형 링크)
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{
                'robot_description': robot_desc,
            }],
        ),
    ])
