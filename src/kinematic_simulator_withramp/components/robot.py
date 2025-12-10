from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point, Quaternion
import numpy as np
from transforms3d.euler import euler2quat

class Robot:
    """Manages robot parameters, kinematics, and visualization"""
    def __init__(self, node, params):
        self.node = node
        self.kappa_v = params['kappa_v']
        self.kappa_omega = params['kappa_omega']
        self.sigma_squared = params['sigma_squared']
        self.dt = params['dt']
        self.L = params['L']
        self.robot_length = params['robot_length']
        self.robot_width = params['robot_width']
        self.robot_height = params['robot_height']
        self.track_length = params['track_length']
        self.track_width = params['track_width']
        self.track_height = params['track_height']
        # State
        self.x = 0.0
        self.y = 0.0
        self.z = 0.0
        self.theta = 0.0
        self.phi = 0.0
        self.on_ramp = False
        self.history = []
        # Publishers
        self.body_pub = node.create_publisher(Marker, '/robot_chassis', 10)
        self.left_track_pub = node.create_publisher(Marker, '/left_track', 10)
        self.right_track_pub = node.create_publisher(Marker, '/right_track', 10)

    def update_state(self, vl, vr, ramp, ground_size):
        """Update robot state based on wheel velocities and ramp interaction"""
        v = (vr + vl) / 2.0
        omega = (vr - vl) / self.L
        epsilon = np.random.normal(0, np.sqrt(self.sigma_squared))
        v_perp = self.kappa_v * v + self.kappa_omega * omega + epsilon
        x_dot = v * np.cos(self.theta) - v_perp * np.sin(self.theta)
        y_dot = v * np.sin(self.theta) + v_perp * np.cos(self.theta)
        new_x = self.x + x_dot * self.dt
        new_y = self.y + y_dot * self.dt
        new_theta = self.theta + omega * self.dt
        # Check ramp interaction
        entrance, ramp_z = ramp.is_on_ramp(new_x, new_y, self.z, new_theta, self.robot_length, self.on_ramp)
        if entrance:
            if not self.on_ramp:
                self.node.get_logger().info("Robot entered ramp")
            self.on_ramp = True
            new_z = ramp_z
            new_phi = - np.arctan(ramp.ramp_slope)
        else:
            if self.on_ramp:
                self.node.get_logger().info("Robot exited ramp")
            self.on_ramp = False
            new_z = 0.0
            new_phi = 0.0
        # Boundaries
        half_size = ground_size / 2.0
        new_x = np.clip(new_x, -half_size + self.robot_length/2, half_size - self.robot_length/2)
        new_y = np.clip(new_y, -half_size + self.robot_length/2, half_size - self.robot_length/2)
        # New state
        self.x = new_x
        self.y = new_y
        self.z = new_z
        self.theta = new_theta
        self.phi = new_phi
        self.history.append((self.x, self.y, self.z, self.theta, self.phi))
        return self.x, self.y, self.z, self.theta, self.phi

    def publish_markers(self):
        """Publish robot body and track markers"""
        stamp = self.node.get_clock().now().to_msg()
        w, x, y, z = euler2quat(0.0, self.phi, self.theta, axes='sxyz')
        # Body marker
        body = Marker()
        body.header.frame_id = "odom"
        body.header.stamp = stamp
        body.ns = "robot"
        body.id = 2
        body.type = Marker.CUBE
        body.action = Marker.ADD
        body.pose.position.x = self.x
        body.pose.position.y = self.y
        body.pose.position.z = self.z + self.robot_height / 2.0
        body.pose.orientation.x = x
        body.pose.orientation.y = y
        body.pose.orientation.z = z
        body.pose.orientation.w = w
        body.scale.x = self.robot_length
        body.scale.y = self.robot_width
        body.scale.z = self.robot_height
        body.color.r = 0.0
        body.color.g = 0.0
        body.color.b = 1.0
        body.color.a = 1.0
        body.lifetime.sec = 0
        body.lifetime.nanosec = 200000000
        self.body_pub.publish(body)
        # Track markers
        cos_theta = np.cos(self.theta)
        sin_theta = np.sin(self.theta)
        track_positions = {}
        for side, marker_id in [('left_track', 3), ('right_track', 4)]:
            track = Marker()
            track.header.frame_id = "odom"
            track.header.stamp = stamp
            track.ns = "robot"
            track.id = marker_id
            track.type = Marker.CUBE
            track.action = Marker.ADD
            y_offset = (-1 if side == 'left_track' else 1) * (self.robot_width / 2.0 + self.track_width / 2.0)
            x_local = 0.0
            y_local = y_offset
            track.pose.position.x = self.x + x_local * cos_theta - y_local * sin_theta
            track.pose.position.y = self.y + x_local * sin_theta + y_local * cos_theta
            track.pose.position.z = self.z + self.track_height / 2.0
            track.pose.orientation.x = x
            track.pose.orientation.y = y
            track.pose.orientation.z = z
            track.pose.orientation.w = w
            track.scale.x = self.track_length
            track.scale.y = self.track_width
            track.scale.z = self.track_height
            track.color.r = track.color.g = track.color.b = 0.5
            track.color.a = 1.0
            track.lifetime.sec = 0
            track.lifetime.nanosec = 200000000
            getattr(self, f"{side}_pub").publish(track)
            track_positions[side] = (track.pose.position.x, track.pose.position.y)
            
    def reset(self):
        """Reset robot state"""
        self.x = self.y = self.z = self.theta = self.phi = 0.0
        self.on_ramp = False
        self.history.clear()
