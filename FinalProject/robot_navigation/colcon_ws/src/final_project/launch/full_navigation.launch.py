import os

from ament_index_python.packages import get_package_share_directory
from ament_index_python.packages import PackageNotFoundError
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory('final_project')
    launch_dir = os.path.join(pkg_dir, 'launch')

    # git clone 후 cp 로 옮겨 두는 위치 (README 실행 방법 참고)
    ws_dir = os.path.join(os.path.expanduser('~'), 'robot_navigation', 'colcon_ws')

    use_sim_time = LaunchConfiguration('use_sim_time')
    slam = LaunchConfiguration('slam')
    map_yaml_file = LaunchConfiguration('map')
    bt_xml_file = LaunchConfiguration('bt_xml')
    params_file = LaunchConfiguration('params_file')
    rviz_config = LaunchConfiguration('rviz_config')
    use_rviz = LaunchConfiguration('use_rviz')
    use_agent = LaunchConfiguration('use_agent')
    agent_port = LaunchConfiguration('agent_port')

    declare_cmds = [
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='Use simulation (Gazebo) clock if true'),
        DeclareLaunchArgument(
            'slam', default_value='False',
            description='True: slam_toolbox로 맵핑, False: map + AMCL로 자율주행'),
        DeclareLaunchArgument(
            'map', default_value=os.path.join(ws_dir, 'map', 'final_map.yaml'),
            description='Full path to map yaml file to load'),
        DeclareLaunchArgument(
            'bt_xml', default_value=os.path.join(ws_dir, 'behavior_trees', 'nav_to.xml'),
            description='NavigateToPose behavior tree xml'),
        DeclareLaunchArgument(
            'params_file', default_value=os.path.join(pkg_dir, 'config', 'nav2_params.yaml'),
            description='Nav2 parameters file'),
        DeclareLaunchArgument(
            'rviz_config', default_value=os.path.join(ws_dir, 'rviz', 'final_config.rviz'),
            description='RViz2 config file'),
        DeclareLaunchArgument(
            'use_rviz', default_value='true', description='Whether to start RViz2'),
        DeclareLaunchArgument(
            'use_agent', default_value='true',
            description='Whether to start micro-ROS Agent (UDP)'),
        DeclareLaunchArgument(
            'agent_port', default_value='8888', description='micro-ROS Agent UDP port'),
    ]

    # 1. 정적 TF: base_footprint -> base_link -> base_scan (URDF)
    robot_state_publisher_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_dir, 'pcb_robot_state_publisher.launch.py')),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
    )

    # 2. 동적 TF: odom -> base_footprint (ESP32 /odom 메시지로부터)
    odom_dynamic_tf_cmd = Node(
        package='final_project',
        executable='odom_dynamic_tf',
        name='odom_dynamic_tf',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
    )

    # 3. Nav2 (map_server + AMCL 또는 slam_toolbox, planner/controller/BT)
    nav_bringup_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_dir, 'nav_bringup_final.launch.py')),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'slam': slam,
            'map': map_yaml_file,
            'bt_xml': bt_xml_file,
            'params_file': params_file,
        }.items(),
    )

    # 4. RViz2
    rviz_cmd = Node(
        condition=IfCondition(use_rviz),
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen',
    )

    ld = LaunchDescription()
    for cmd in declare_cmds:
        ld.add_action(cmd)

    # 5. micro-ROS Agent (ESP32 <-> ROS2). 같은 colcon_ws에 빌드되어 있을 때만 실행
    try:
        get_package_share_directory('micro_ros_agent')
        ld.add_action(Node(
            condition=IfCondition(use_agent),
            package='micro_ros_agent',
            executable='micro_ros_agent',
            name='micro_ros_agent',
            arguments=['udp4', '--port', agent_port, '-v4'],
            output='screen',
        ))
    except PackageNotFoundError:
        ld.add_action(LogInfo(
            msg='micro_ros_agent 패키지가 없어 Agent는 실행하지 않음 (별도 터미널에서 실행)'))

    ld.add_action(robot_state_publisher_cmd)
    ld.add_action(odom_dynamic_tf_cmd)
    ld.add_action(nav_bringup_cmd)
    ld.add_action(rviz_cmd)

    return ld
