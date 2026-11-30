import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from tf2_geometry_msgs import PointStamped
import tf2_ros

class TFListenerLaser(Node):
    def __init__(self):
        super().__init__('tf_listener_laser')

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)

    def scan_callback(self, msg: LaserScan):
        for i, r in enumerate(msg.ranges):
            if not math.isfinite(r):
                continue

            angle = msg.angle_min + i * msg.angle_increment

            point = PointStamped()
            point.header.frame_id = msg.header.frame_id
            point.header.stamp = rclpy.time.Time().to_msg()
            point.point.x = r * math.cos(angle)
            point.point.y = r * math.sin(angle)
            point.point.z = 0.0

            try:
                transformed = self.tf_buffer.transform(point, 'hello_odom')
                # transformed = self.tf_buffer.transform(point, 'hello_base_link')

                self.get_logger().info(f"[{i}] {math.degrees(angle):.0f}deg {r:.2f}m -> TF point: x={transformed.point.x:.2f}, y={transformed.point.y:.2f}, z={transformed.point.z:.2f}")

            except Exception as e:
                self.get_logger().warn(f"TF not ready: {e}")
                return

def main():
    rclpy.init()
    node = TFListenerLaser()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
