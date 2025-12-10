from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point

class Ground:
    """Manages ground plane parameters and visualization"""
    def __init__(self, node, ground_size):
        self.node = node
        self.ground_size = ground_size
        self.marker_pub = node.create_publisher(Marker, '/ground_plane', 10)

    def publish_marker(self):
        """Publish ground plane marker"""
        stamp = self.node.get_clock().now().to_msg()
        marker = Marker()
        marker.header.frame_id = "odom"
        marker.header.stamp = stamp
        marker.ns = "ground_plane"
        marker.id = 0
        marker.type = Marker.CUBE
        marker.action = Marker.ADD
        marker.pose.position.z = 0.0
        marker.pose.orientation.w = 1.0
        marker.scale.x = self.ground_size
        marker.scale.y = self.ground_size
        marker.scale.z = 0.01
        marker.color.r = 0.0
        marker.color.g = 1.0
        marker.color.b = 0.0
        marker.color.a = 1.0
        marker.lifetime.sec = 0
        marker.lifetime.nanosec = 200000000
        self.marker_pub.publish(marker)
