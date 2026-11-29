import rclpy
from rclpy.node import Node
from tf2_geometry_msgs import PointStamped
from sensor_msgs.msg import LaserScan
import tf2_ros
import math

class TFListener(Node):
    def __init__(self):
        super().__init__('tf_listener')

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)  
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)

    def scan_callback(self, msg: LaserScan):

        i = len(msg.ranges) // 2
        distance = msg.ranges[i]
        angle = msg.angle_min + i * msg.angle_increment

        point = PointStamped()
        point.header = msg.header
        point.header.frame_id = 'hello_laser'
        point.header.stamp = rclpy.time.Time().to_msg()
        point.point.x = distance * math.cos(angle)
        point.point.y = distance * math.sin(angle)
        point.point.z = 0.0

        try:
            transformed = self.tf_buffer.transform(point, 'hello_base_link')
            # transformed = self.tf_buffer.transform(point, 'hello_base_link')
            # transformed = self.tf_buffer.transform(point, 'hello_odom')
            self.get_logger().info(f"TF point: x={transformed.point.x:.2f}, y={transformed.point.y:.2f}, z={transformed.point.z:.2f}")

        except Exception as e:
            self.get_logger().warn(f"TF not ready: {e}")

def main(): 
    rclpy.init()
    node = TFListener()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()


# hello laser가 작동한다고 가정하고, 강사님이 임의로 제공하는 거 파악하기
# rviz없이 좌표보고 리스너에서 좌표 찍힌 거 보고 판단하기
# laser scan