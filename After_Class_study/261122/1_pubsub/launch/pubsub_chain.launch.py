from launch import LaunchDescription
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessStart
from launch_ros.actions import Node


def generate_launch_description():
    talker = Node(package='1_pubsub', executable='talker', output='screen')
    processor = Node(package='1_pubsub', executable='processor', output='screen')

    # listener 코드는 /demo_topic 그대로 두고, 실행할 때 /processed_topic 으로 리매핑
    listener = Node(
        package='1_pubsub', executable='listener', output='screen',
        remappings=[('/demo_topic', '/processed_topic')])

    # talker 가 시작되면 processor, processor 가 시작되면 listener 실행
    start_processor = RegisterEventHandler(
        OnProcessStart(target_action=talker, on_start=[processor]))
    start_listener = RegisterEventHandler(
        OnProcessStart(target_action=processor, on_start=[listener]))

    return LaunchDescription([
        talker,
        start_processor,
        start_listener,
    ])
