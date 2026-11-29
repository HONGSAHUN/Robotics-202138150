import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from tf2_geometry_msgs import PointStamped
from visualization_msgs.msg import Marker, MarkerArray
import tf2_ros
from rclpy.duration import Duration
import math


class LidarMapper(Node):
    def __init__(self):
        super().__init__('lidar_mapper')

        self.sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/lidar_points', 10)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.points = []

    def scan_callback(self, msg: LaserScan):
        for i, distance in enumerate(msg.ranges):
            if not (msg.range_min < distance < msg.range_max):
                continue
            angle = msg.angle_min + i * msg.angle_increment

            point = PointStamped()
            point.header = msg.header
            point.header.stamp = rclpy.time.Time().to_msg()
            point.point.x = distance * math.cos(angle)
            point.point.y = distance * math.sin(angle)
            point.point.z = 0.0

            try:
                transformed = self.tf_buffer.transform(point, 'odom')
                # transformed = self.tf_buffer.transform(point, 'hello_base_link')
                # transformed = self.tf_buffer.transform(point, 'hello_odom')
                self.points.append(transformed.point)
                
            except Exception as e:
                self.get_logger().warn(f"TF not ready: {e}")

        self.publish_markers()

    def publish_markers(self):
        marker_array = MarkerArray()

        for i, p in enumerate(self.points[-2000:]):

            marker = Marker()
            marker.header.frame_id = "odom"
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns = "lidar_points"
            marker.id = i
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD

            marker.pose.position.x = p.x
            marker.pose.position.y = p.y
            marker.pose.position.z = 0.0

            marker.scale.x = 0.05
            marker.scale.y = 0.05
            marker.scale.z = 0.05

            marker.color.a = 1.0
            marker.color.r = 1.0
            marker.color.g = 0.2
            marker.color.b = 0.2

            marker_array.markers.append(marker)

        self.marker_pub.publish(marker_array)


def main():
    rclpy.init()
    node = LidarMapper()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
