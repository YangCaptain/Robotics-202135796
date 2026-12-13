import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class Processor(Node):
    def __init__(self):
        super().__init__('processor')

        # talker 가 보낸 /demo_topic 을 받아서 가공한 뒤 /processed_topic 으로 다시 보낸다
        self.subscription_ = self.create_subscription(String, '/demo_topic', self.callback, 10)
        self.publisher_ = self.create_publisher(String, '/processed_topic', 10)

    def callback(self, msg):
        # 타이머 없이 메시지를 받을 때마다 바로 발행 (event 기반)
        # "Hello ROS2: 30" 에서 ':' 뒤 숫자가 talker 의 경과 시간(초)
        try:
            elapsed = int(msg.data.split(':')[-1])
        except ValueError:
            self.get_logger().warn(f'cannot read elapsed time: "{msg.data}"')
            return

        parity = 'even' if elapsed % 2 == 0 else 'odd'

        out = String()
        out.data = f'{msg.data.upper()} | elapsed={elapsed}s ({parity})'
        self.publisher_.publish(out)
        self.get_logger().info(f'Processed: "{out.data}"')


def main():
    rclpy.init()
    node = Processor()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
