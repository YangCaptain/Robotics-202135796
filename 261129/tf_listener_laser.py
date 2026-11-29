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

        self.scan = None
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        

        self.timer = self.create_timer(0.5, self.lookup_tf)

    def scan_callback(self, msg):
        self.scan = msg

    def lookup_tf(self):
        if self.scan is None:
            return

        for i, r in enumerate(self.scan.ranges):
            if not math.isfinite(r):
                continue

            angle = self.scan.angle_min + i * self.scan.angle_increment

            point = PointStamped()
            point.header.frame_id = 'hello_laser'
            point.header.stamp = rclpy.time.Time().to_msg()
            point.point.x = r * math.cos(angle)
            point.point.y = r * math.sin(angle)
            point.point.z = 0.0

            try:
                transformed = self.tf_buffer.transform(point, 'hello_odom')
                #transformed = self.tf_buffer.transform(point, 'hello_laser')
                # transformed = self.tf_buffer.transform(point, 'hello_base_link')
        
                self.get_logger().info(f"TF point: x={transformed.point.x:.2f}, y={transformed.point.y:.2f}, z={transformed.point.z:.2f}")

            except Exception as e:
                self.get_logger().warn(f"TF not ready: {e}")

def main():
    rclpy.init()
    node = TFListenerLaser()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()