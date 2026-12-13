import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster


class OdomDynamicTF(Node):
    """MCU가 발행한 /odom을 받아 odom -> base_footprint Dynamic TF로 방송한다.

    Gazebo에서는 diff drive 플러그인이 /odom과 TF를 같이 냈지만,
    실제 로봇의 MCU는 /odom 메시지만 보내므로 TF 방송은 PC에서 한다.
    """

    def __init__(self):
        super().__init__('odom_dynamic_tf')

        # 프레임 이름은 URDF 루트 링크, Nav2 설정과 맞춘다
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_footprint')
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value

        self.broadcaster = TransformBroadcaster(self)

        # best_effort로 구독하면 MCU가 reliable, best_effort 어느 쪽으로 발행해도 받을 수 있다
        self.subscription = self.create_subscription(
            Odometry, '/odom', self.odom_callback, qos_profile_sensor_data)

        self.get_logger().info(
            f'/odom -> TF ({self.odom_frame} -> {self.base_frame})')

    def odom_callback(self, msg):
        tf = TransformStamped()

        # MCU 시간이 동기화되지 않아 stamp가 0이면 PC 시간을 대신 쓴다
        if msg.header.stamp.sec == 0 and msg.header.stamp.nanosec == 0:
            tf.header.stamp = self.get_clock().now().to_msg()
        else:
            tf.header.stamp = msg.header.stamp

        tf.header.frame_id = self.odom_frame
        tf.child_frame_id = self.base_frame

        # 위치와 자세를 그대로 옮긴다 (2D 주행이라 z는 0에 가깝다)
        tf.transform.translation.x = msg.pose.pose.position.x
        tf.transform.translation.y = msg.pose.pose.position.y
        tf.transform.translation.z = msg.pose.pose.position.z
        tf.transform.rotation = msg.pose.pose.orientation

        self.broadcaster.sendTransform(tf)


def main():
    rclpy.init()
    node = OdomDynamicTF()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
