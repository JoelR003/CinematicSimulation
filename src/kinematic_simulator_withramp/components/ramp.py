from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point
import numpy as np

class Ramp:
    """Manages ramp parameters, detection, and visualization"""
    def __init__(self, node, ramp_x, ramp_y, ramp_length, ramp_width, ramp_height):
        self.node = node
        self.ramp_x = ramp_x
        self.ramp_y = ramp_y
        self.ramp_length = ramp_length
        self.ramp_width = ramp_width
        self.ramp_height = ramp_height
        try:
            self.ramp_slope = ramp_height / ramp_length
        except ZeroDivisionError:
            self.node.get_logger().error("ramp_length is zero, setting ramp_slope to 0.0")
            self.ramp_slope = 0.0
        self.marker_pub = node.create_publisher(Marker, '/ramp', 10)

    def publish_marker(self):
        """Publish ramp marker"""
        stamp = self.node.get_clock().now().to_msg()
        marker = Marker()
        marker.header.frame_id = "odom"
        marker.header.stamp = stamp
        marker.ns = "ramp"
        marker.id = 1
        marker.type = Marker.TRIANGLE_LIST
        marker.action = Marker.ADD
        marker.pose.position.z = 0.0
        marker.pose.orientation.w = 1.0
        marker.scale.x = marker.scale.y = marker.scale.z = 1.0
        marker.color.r = 1.0
        marker.color.g = 0.5
        marker.color.b = 0.0
        marker.color.a = 1.0
        marker.lifetime.sec = 0
        marker.lifetime.nanosec = 200000000
        half_width = self.ramp_width / 2.0
        x0, x1 = self.ramp_x, self.ramp_x + self.ramp_length
        y0, y1 = self.ramp_y - half_width, self.ramp_y + half_width
        z0, z1 = 0.0, self.ramp_height
        marker.points = [
            Point(x=x0, y=y0, z=z0), Point(x=x1, y=y0, z=z1), Point(x=x0, y=y1, z=z0),
            Point(x=x1, y=y0, z=z1), Point(x=x1, y=y1, z=z1), Point(x=x0, y=y1, z=z0)
        ]
        self.marker_pub.publish(marker)

    def is_on_ramp(self, x, y, z, theta, robot_length, on_ramp):
        """Check if the robot's front edge can enter or stay on the ramp"""
        x_front = x + (robot_length / 2.0) * np.cos(theta)
        y_front = y + (robot_length / 2.0) * np.sin(theta)
        x_min = self.ramp_x
        x_max = self.ramp_x + self.ramp_length
        y_min = self.ramp_y - self.ramp_width / 2.0
        y_max = self.ramp_y + self.ramp_width / 2.0
        if not (x_min <= x_front <= x_max and y_min <= y_front <= y_max):
            return False, 0.0
        x_rel = x_front - self.ramp_x
        ramp_z = x_rel * self.ramp_slope if 0 <= x_rel <= self.ramp_length else 0.0
        if on_ramp:
            return True, ramp_z
        height_tolerance = 0.05
        if abs(x_front - self.ramp_x) < 0.1 and abs(z - ramp_z) < height_tolerance:
            return True, ramp_z
        elif abs(z - ramp_z) < height_tolerance:
            return True, ramp_z
        return False, 0.0

    def get_ramp_height(self, x):
        """Calculate the z-height on the ramp based on x position"""
        x_rel = x - self.ramp_x
        if 0 <= x_rel <= self.ramp_length:
            return x_rel * self.ramp_slope
        return 0.0
