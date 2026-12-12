import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster

class StaticFramePublisher(Node):
    def __init__(self):
        super().__init__('static_tf_broadcaster') # node name
        self.broadcaster = StaticTransformBroadcaster(self)
        
        tf1 = TransformStamped()
        tf1.header.stamp = self.get_clock().now().to_msg() # current time
        tf1.header.frame_id = 'hello_base_link'
        # base: center of the robot
        tf1.child_frame_id = 'hello_laser'
        
        tf1.transform.translation.x = 0.2
        tf1.transform.translation.y = 0.3
        tf1.transform.translation.z = 1.0

        tf1.transform.rotation.x = 0.0
        tf1.transform.rotation.y = 0.0
        tf1.transform.rotation.z = 0.0
        tf1.transform.rotation.w = 1.0
        # no rotation (0, 0, 0, 1)
        # quaternoin

        self.broadcaster.sendTransform(tf1)
        # pub.publish --> sendTransform

        tf2 = TransformStamped()
        tf2.header.stamp = self.get_clock().now().to_msg()
        tf2.header.frame_id = 'hello_base_link'
        tf2.child_frame_id = 'hello_imu'
        
        tf2.transform.translation.x = 0.0
        tf2.transform.translation.y = 0.0
        tf2.transform.translation.z = -1.0
        # 1 step down

        tf2.transform.rotation.x = 0.0
        tf2.transform.rotation.y = 0.0
        tf2.transform.rotation.z = 0.0
        tf2.transform.rotation.w = 1.0

        self.broadcaster.sendTransform(tf2)

        # t1, t2: two coordinate transforms program

def main():
    rclpy.init()
    node = StaticFramePublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
