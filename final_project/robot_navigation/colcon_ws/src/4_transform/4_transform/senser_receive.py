import rclpy
from rclpy.node import Node
from tf2_geometry_msgs import PointStamped
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
import tf2_ros



class sensor_receive(Node):
    def __init__(self):
        super().__init__('sensor_receive')

        self.sensor_buffer = tf2_ros.Buffer()
        self.sensor_listener = tf2_ros.TransformListener(self.sensor_buffer, self)

        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        print(self.scan_sub)


    def scan_callback(self, scan: LaserScan):
        values = [value for value in scan]
        return values


def main():
    rclpy.init()
    node = sensor_receive()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()