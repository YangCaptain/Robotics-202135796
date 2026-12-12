import math
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry

THRESHOLD = 0.35  
FORWARD_SPEED = 0.15 
TURN_SPEED = 0.6 
ROTATION_ANGLE = math.pi / 6  
TOLERANCE = 0.05  

STUCK_TURN_COUNT = 3 
STUCK_WINDOW = 10.0    
STUCK_DISTANCE = 0.3    

BACKUP_SPEED = 0.1        
BACKUP_DISTANCE = 0.25   
BACKUP_TIMEOUT = 4.0     
REAR_THRESHOLD = 0.2   
ESCAPE_ANGLE = math.radians(120) 


def normalize_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_from_quaternion(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def clean(values, range_max):
    result = []
    for v in values:
        if math.isinf(v):
            result.append(range_max)
        elif math.isnan(v) or v <= 0.0:
            continue
        else:
            result.append(v)
    return result if result else [range_max]


class EscapeObstacleAvoider(Node):
    def __init__(self):
        super().__init__('escape_obstacle_avoider')

        self.cmd_pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0

        self.state = 'MOVE'          # MOVE, TURN, BACKUP, ESCAPE_TURN
        self.turn_dir = 1
        self.target_yaw = 0.0

        self.turn_history = []

        self.backup_start_x = 0.0
        self.backup_start_y = 0.0
        self.backup_start_time = 0.0

        self.get_logger().info('Escape obstacle avoider started. state=MOVE')

    def odom_callback(self, msg):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        self.yaw = yaw_from_quaternion(msg.pose.pose.orientation)

    def scan_callback(self, msg):
        r = msg.ranges
        rmax = msg.range_max

        left = clean(r[0:30], rmax)
        right = clean(r[-30:], rmax)
        front_min = min(left + right)

        left_side = clean(r[30:90], rmax)
        right_side = clean(r[-90:-30], rmax)

        rear_min = min(clean(r[150:210], rmax))

        ts = TwistStamped()
        ts.header.stamp = self.get_clock().now().to_msg()

        if self.state == 'MOVE':
            self.handle_move(ts, front_min, left + left_side, right + right_side)
        elif self.state == 'TURN':
            self.handle_turn(ts)
        elif self.state == 'BACKUP':
            self.handle_backup(ts, rear_min, left + left_side, right + right_side)
        elif self.state == 'ESCAPE_TURN':
            self.handle_turn(ts, escape=True)

        self.cmd_pub.publish(ts)


    def handle_move(self, ts, front_min, left_all, right_all):
        if front_min > THRESHOLD:
            ts.twist.linear.x = FORWARD_SPEED
            ts.twist.angular.z = 0.0
            return


        if self.is_stuck():
            self.start_backup()
            return

        self.record_turn()
        self.turn_dir = 1 if avg(left_all) > avg(right_all) else -1
        self.target_yaw = normalize_angle(self.yaw + self.turn_dir * ROTATION_ANGLE)
        self.change_state('TURN', f'obstacle {front_min:.2f} m, turn '
                                  f'{"left" if self.turn_dir > 0 else "right"}')

    def handle_turn(self, ts, escape=False):
        diff = normalize_angle(self.target_yaw - self.yaw)
        if abs(diff) > TOLERANCE:
            ts.twist.linear.x = 0.0
            ts.twist.angular.z = self.turn_dir * TURN_SPEED
        else:
            if escape:
                self.turn_history.clear() 
                self.change_state('MOVE', 'escape finished')
            else:
                self.change_state('MOVE', 'turn finished')

    def handle_backup(self, ts, rear_min, left_all, right_all):
        moved = math.hypot(self.x - self.backup_start_x, self.y - self.backup_start_y)
        elapsed = time.time() - self.backup_start_time

        if moved < BACKUP_DISTANCE and elapsed < BACKUP_TIMEOUT and rear_min > REAR_THRESHOLD:
            ts.twist.linear.x = -BACKUP_SPEED
            ts.twist.angular.z = 0.0
            return


        self.turn_dir = 1 if avg(left_all) > avg(right_all) else -1
        self.target_yaw = normalize_angle(self.yaw + self.turn_dir * ESCAPE_ANGLE)
        self.change_state('ESCAPE_TURN', f'backed up {moved:.2f} m, turn 120 deg '
                                         f'{"left" if self.turn_dir > 0 else "right"}')

    def record_turn(self):
        now = time.time()
        self.turn_history.append((now, self.x, self.y))
        self.turn_history = [h for h in self.turn_history if now - h[0] < STUCK_WINDOW]

    def is_stuck(self):
        now = time.time()
        recent = [h for h in self.turn_history if now - h[0] < STUCK_WINDOW]
        if len(recent) < STUCK_TURN_COUNT:
            return False
        _, first_x, first_y = recent[0]
        return math.hypot(self.x - first_x, self.y - first_y) < STUCK_DISTANCE

    def start_backup(self):
        self.backup_start_x = self.x
        self.backup_start_y = self.y
        self.backup_start_time = time.time()
        self.change_state('BACKUP', f'stuck detected ({len(self.turn_history)} turns '
                                    f'in {STUCK_WINDOW:.0f} s)')

    def change_state(self, new_state, reason):
        self.get_logger().info(f'[{self.state} -> {new_state}] {reason}')
        self.state = new_state


def avg(values):
    return sum(values) / len(values)


def main():
    rclpy.init()
    node = EscapeObstacleAvoider()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        stop = TwistStamped()
        node.cmd_pub.publish(stop)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()