"""
ESP32가 보낸 /odom 을 TF(odom -> base_footprint)로 바꿔 방송하는 노드.

Gazebo에서는 DiffDrive 플러그인이 /odom 토픽과 odom -> base_footprint TF를
둘 다 발행했지만, 실제 로봇의 ESP32는 엔코더로 계산한 /odom 토픽만 보낸다.
AMCL, costmap, MPPI는 TF 트리에서 이 변환을 찾으므로
/odom 메시지를 받을 때마다 같은 위치/자세를 동적 TF로 다시 방송한다.
(4_transform 패키지의 tf_dynamic 과 같은 TransformBroadcaster 구조)
"""

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from tf2_ros import TransformBroadcaster


class OdomDynamicTF(Node):

    def __init__(self):
        super().__init__('odom_dynamic_tf')

        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_footprint')
        # ESP32는 micro-ROS Agent와 시간을 동기화한 뒤 메시지 stamp를 찍는다.
        # stamp가 현재 시각과 이 값(초) 이상 차이나면 동기화 실패로 보고 현재 시각을 쓴다.
        self.declare_parameter('max_stamp_offset', 0.5)

        odom_topic = self.get_parameter('odom_topic').value
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.max_offset = Duration(
            seconds=float(self.get_parameter('max_stamp_offset').value))

        self.tf_broadcaster = TransformBroadcaster(self)

        # 센서 데이터이므로 Best Effort (ESP32의 Reliable publisher와도 연결된다)
        self.odom_sub = self.create_subscription(
            Odometry, odom_topic, self.odom_callback, qos_profile_sensor_data)

        self.count = 0
        self.create_timer(5.0, self.report)
        self.get_logger().info(
            f'{odom_topic} -> TF {self.odom_frame} -> {self.base_frame}')

    def odom_callback(self, msg: Odometry):
        now = self.get_clock().now()
        stamp = Time.from_msg(msg.header.stamp)

        t = TransformStamped()
        if abs((now - stamp).nanoseconds) > self.max_offset.nanoseconds:
            t.header.stamp = now.to_msg()
            self.get_logger().warn(
                '/odom stamp가 현재 시각과 맞지 않음 -> 현재 시각 사용 '
                '(ESP32 시간 동기화 확인)', throttle_duration_sec=5.0)
        else:
            t.header.stamp = msg.header.stamp

        t.header.frame_id = self.odom_frame
        t.child_frame_id = self.base_frame

        t.transform.translation.x = msg.pose.pose.position.x
        t.transform.translation.y = msg.pose.pose.position.y
        t.transform.translation.z = 0.0
        t.transform.rotation = msg.pose.pose.orientation

        self.tf_broadcaster.sendTransform(t)
        self.count += 1

    def report(self):
        # /odom 이 들어오지 않으면 ESP32 또는 micro-ROS Agent 연결 문제
        if self.count == 0:
            self.get_logger().warn('5초 동안 /odom 수신 없음 (ESP32/Agent 확인)')
        else:
            self.get_logger().info(f'/odom {self.count / 5.0:.1f} Hz')
        self.count = 0


def main():
    rclpy.init()
    node = OdomDynamicTF()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
