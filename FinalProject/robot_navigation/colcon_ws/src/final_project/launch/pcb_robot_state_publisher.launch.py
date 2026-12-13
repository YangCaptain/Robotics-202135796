import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')

    # 강사님 제공 URDF: base_footprint -> base_link -> (바퀴 4개, base_scan)
    # 모든 joint가 fixed 이므로 joint_state_publisher 없이 /tf_static 으로만 발행된다
    urdf_path = os.path.join(
        get_package_share_directory('final_project'),
        'urdf',
        'pcb_robot.urdf'
    )
    with open(urdf_path, 'r') as f:
        robot_description = f.read()

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation (Gazebo) clock if true')

    robot_state_publisher_cmd = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'robot_description': robot_description,
        }],
    )

    ld = LaunchDescription()
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(robot_state_publisher_cmd)

    return ld
