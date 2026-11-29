import math
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from tf_transformations import euler_from_quaternion


class SimpleYawObstacleAvoider(Node):
    def __init__(self):
        super().__init__('simple_yaw_obstacle_avoider')

        self.cmd_pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)

        self.state = "MOVE"

        self.front_threshold = 0.25
        self.linear_speed = 0.2
        self.angular_speed = 0.5
        
        self.current_yaw = 0.0
        self.target_yaw = 0.0
        self.yaw_tolerance = 0.05
        self.rotation_angle = math.pi / 6

        self.stuck_distance = 0.1         # 회전과 회전 사이에 이보다 적게 움직였으면 '진전 없음'
        self.stuck_turns = 3              # 진전 없는 회전이 이 횟수 이상이면 갇힘으로 판단
        self.turn_count = 0               # 진전 없이 반복된 회전 횟수

        self.back_speed = 0.1             # 후진 속도
        self.back_distance = 0.15         # 후진 거리 상한 (m)
        self.rear_threshold = 0.2         # 뒤쪽이 이보다 가까우면 후진 중단
        self.escape_angle = math.pi / 2   # 후진 후 회전 각도 (90도)

        self.current_x = 0.0
        self.current_y = 0.0
        self.last_turn_x = 0.0            # 마지막으로 TURN을 시작한 위치
        self.last_turn_y = 0.0
        

    def odom_callback(self, msg: Odometry):
        quat = [msg.pose.pose.orientation.x, msg.pose.pose.orientation.y, msg.pose.pose.orientation.z, msg.pose.pose.orientation.w]
        _, _, self.current_yaw = euler_from_quaternion(quat)

        # 현재 위치 저장
        self.current_x = msg.pose.pose.position.x
        self.current_y = msg.pose.pose.position.y

    def scan_callback(self, scan: LaserScan):
        left_vals = [distance for distance in scan.ranges[:31] if math.isfinite(distance)]
        left_avg = sum(left_vals) / len(left_vals) if left_vals else 0.0

        right_vals = [distance for distance in scan.ranges[-30:] if math.isfinite(distance)]
        right_avg = sum(right_vals) / len(right_vals) if right_vals else 0.0

        front_vals = left_vals + right_vals
        front_min = min(front_vals) if front_vals else float('inf')

        ts = TwistStamped()

        # BACK 상태: 후진 → 넓은 쪽으로 90도 회전
        prev_state = self.state

        if self.state == "BACK":
            rear_vals = [distance for distance in scan.ranges[150:211] if math.isfinite(distance)]
            rear_min = min(rear_vals) if rear_vals else float('inf')

            back_dist = math.sqrt((self.current_x - self.last_turn_x) ** 2 + (self.current_y - self.last_turn_y) ** 2)

            if back_dist < self.back_distance and rear_min > self.rear_threshold:
                ts.twist.linear.x = -self.back_speed
                ts.twist.angular.z = 0.0
            else:
                self.state = "TURN"
                self.turn_count = 0

                turn_dir = 1 if left_avg > right_avg else -1
                self.target_yaw = self.normalize_angle(self.current_yaw + turn_dir * self.escape_angle)

                ts.twist.linear.x = 0.0
                ts.twist.angular.z = self.angular_speed * turn_dir

            self.cmd_pub.publish(ts)
            return

        if self.state == "TURN":
            angle_diff = self.normalize_angle(self.target_yaw - self.current_yaw)

            if abs(angle_diff) > self.yaw_tolerance:
                ts.twist.linear.x = 0.0
                ts.twist.angular.z = self.angular_speed * (1 if angle_diff > 0 else -1)
            else:
                self.state = "MOVE"

        else:
            if front_min > self.front_threshold:
                ts.twist.linear.x = self.linear_speed
                ts.twist.angular.z = 0.0
            else:
                self.state = "TURN"

                turn_dir = 1 if left_avg > right_avg else -1
                self.target_yaw = self.normalize_angle(self.current_yaw + turn_dir * self.rotation_angle)

                ts.twist.linear.x = 0.0
                ts.twist.angular.z = self.angular_speed * turn_dir

        # 갇힘 판정: MOVE → TURN으로 바뀔 때마다 검사
        if prev_state == "MOVE" and self.state == "TURN":
            moved = math.sqrt((self.current_x - self.last_turn_x) ** 2 + (self.current_y - self.last_turn_y) ** 2)

            if moved < self.stuck_distance:
                self.turn_count += 1      # 거의 못 움직이고 또 회전 → 진전 없음
            else:
                self.turn_count = 0       # 충분히 움직였으면 초기화

            self.last_turn_x = self.current_x
            self.last_turn_y = self.current_y

            if self.turn_count >= self.stuck_turns:
                self.state = "BACK"

                ts.twist.linear.x = -self.back_speed
                ts.twist.angular.z = 0.0

        self.cmd_pub.publish(ts)  # 값이 설정된 TwistStamped 메세지를 Publish

    def normalize_angle(self, angle):
        return math.atan2(math.sin(angle), math.cos(angle))


def main():
    rclpy.init()
    node = SimpleYawObstacleAvoider()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
