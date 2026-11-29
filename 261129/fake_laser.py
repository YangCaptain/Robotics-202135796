import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
import math

class FakeLaser(Node):
    def __init__(self):
        super().__init__('fake_laser')
        self.publisher = self.create_publisher(LaserScan, '/scan', 10)
        self.timer = self.create_timer(0.1, self.publish_scan)

    def publish_scan(self):
        scan = LaserScan()
        scan.header.stamp = self.get_clock().now().to_msg()
        scan.header.frame_id = 'hello_laser'

        scan.angle_min = 0.0
        scan.angle_max = math.radians(359)
        scan.angle_increment = math.radians(1)
        scan.range_min = 0.1
        scan.range_max = 5.0

        scan.ranges = [float('inf')] * 360
        scan.ranges[0] = 1.0
        scan.ranges[90] = 0.5
        scan.ranges[180] = 2.0

        self.publisher.publish(scan)

def main():
    rclpy.init()
    node = FakeLaser()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
