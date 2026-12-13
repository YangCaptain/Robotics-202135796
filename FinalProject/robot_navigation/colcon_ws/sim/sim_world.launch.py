# 시뮬레이션 재현용 launch (final_project 패키지에 설치하지 않는 보관용 파일)
#
# 실제 PCB 로봇과 같은 인터페이스로 Gazebo 로봇을 띄운다.
#   - Gazebo 가 주는 것은 /scan, /odom, /clock 토픽뿐이다 (ESP32 가 주는 것과 같음).
#   - TF 는 Gazebo 에서 받지 않는다. final_project 의 full_navigation.launch.py 가
#     pcb_robot_state_publisher(URDF) + odom_dynamic_tf(/odom -> TF) 로 직접 만든다.
#   - 몸체는 TurtleBot3 burger 모델을 쓰고, LiDAR 위치만 PCB 로봇과 같게(base 기준 x=0.064) 옮겼다.
#
# 사용법 (ros2 launch 에 파일 경로를 직접 준다):
#   ros2 launch ~/robot_navigation/colcon_ws/sim/sim_world.launch.py world:=narrow
#   ros2 launch ~/robot_navigation/colcon_ws/sim/sim_world.launch.py world:=custom x:=-2.0 y:=-0.5
#   gui:=true 를 주면 Gazebo 화면도 띄운다.
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.abspath(__file__))
WORLDS = os.path.join(HERE, '..', 'src', 'final_project', 'worlds')


def setup(context):
    world_name = LaunchConfiguration('world').perform(context)
    x = LaunchConfiguration('x').perform(context)
    y = LaunchConfiguration('y').perform(context)
    yaw = LaunchConfiguration('yaw').perform(context)
    gui = LaunchConfiguration('gui').perform(context) == 'true'
    world = os.path.abspath(os.path.join(WORLDS, f'{world_name}_world.world'))

    ros_gz_sim = get_package_share_directory('ros_gz_sim')

    actions = [
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH',
                                  os.path.join(get_package_share_directory('turtlebot3_gazebo'), 'models')),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(ros_gz_sim, 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': ['-r -s -v2 ', world], 'on_exit_shutdown': 'true'}.items()),
        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-name', 'burger', '-file', os.path.join(HERE, 'model_pcb', 'model.sdf'),
                        '-x', x, '-y', y, '-z', '0.01', '-Y', yaw]),
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
             arguments=['--ros-args', '-p', f'config_file:={os.path.join(HERE, "bridge_pcb.yaml")}']),
    ]
    if gui:
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(ros_gz_sim, 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': '-g -v2 ', 'on_exit_shutdown': 'true'}.items()))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='narrow', description='narrow | custom'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('gui', default_value='false'),
        OpaqueFunction(function=setup),
    ])
