import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64, Float64MultiArray, Bool
from components.ground import Ground
from components.ramp import Ramp
from components.robot import Robot

class KinematicSimulator(Node):
    """Coordinates simulation components: ground, ramp, and robot and kinematics"""
    def __init__(self):
        super().__init__('kinematic_simulator_withramp')
        self.get_logger().info("KinematicSimulator node started")

        # load parameters
        self._initialize_parameters()

        # Simulation components
        self.ground = Ground(self, self.params['ground_size'])
        self.ramp = Ramp(
            self,
            self.params['ramp_x'],
            self.params['ramp_y'],
            self.params['ramp_length'],
            self.params['ramp_width'],
            self.params['ramp_height']
        )
        self.robot = Robot(self, self.params)

        # Publishers
        self.state_pubs = {
            'x': self.create_publisher(Float64, '/x', 10),
            'y': self.create_publisher(Float64, '/y', 10),
            'z': self.create_publisher(Float64, '/z', 10),
            'theta': self.create_publisher(Float64, '/theta', 10),
            'phi': self.create_publisher(Float64, '/phi', 10),
        }

        # Subscriptions
        self.wheel_sub = self.create_subscription(
            Float64MultiArray,
            '/wheel_velocities',
            self.wheel_callback,
            10
        )
        self.reset_sub = self.create_subscription(
            Bool,
            '/reset_simulation',
            self.reset_callback,
            10
        )

        # Markers publish rate(10 Hz)
        self.timer = self.create_timer(0.01, self.publish_markers)

        # Initial publish
        self.publish_markers()

    def _initialize_parameters(self):
        """Load parameters from YAML, otherwise, default"""
        param_defaults = {
            'kappa_v': 0.05,
            'kappa_omega': 0.1,
            'sigma_squared': 0.0025,
            'dt': 0.01,
            'L': 0.3,
            'ground_size': 10.0,
            'ramp_x': 2.0,
            'ramp_y': 0.0,
            'ramp_length': 2.0,
            'ramp_width': 1.0,
            'ramp_height': 0.5,
            'robot_length': 0.5,
            'robot_width': 0.3,
            'robot_height': 0.1,
            'track_length': 0.6,
            'track_width': 0.075,
            'track_height': 0.05
        }
        self.params = {}
        loaded_params = []
        for param, default in param_defaults.items():
            self.declare_parameter(param, default)
            value = self.get_parameter(param).get_parameter_value().double_value
            self.params[param] = value
            loaded_params.append(f"{param}: {value}")
        self.get_logger().info(f"Loaded parameters: {', '.join(loaded_params)}")

    def publish_markers(self):
        """Publish all component markers"""
        self.ground.publish_marker()
        self.ramp.publish_marker()
        self.robot.publish_markers()

    def wheel_callback(self, msg: Float64MultiArray):
        """Handle wheel velocity input and update robot state"""
        try:
            vl = msg.data[0]
            vr = msg.data[1]
            self.get_logger().info(f"Received wheel velocities: vl={vl}, vr={vr}")
        except IndexError:
            self.get_logger().warn('Incorrect wheel message format')
            return
        # Update robot state
        x, y, z, theta, phi = self.robot.update_state(vl, vr, self.ramp, self.params['ground_size'])
        # Publish new state
        for key, value in zip(['x', 'y', 'z', 'theta', 'phi'], [x, y, z, theta, phi]):
            self.state_pubs[key].publish(Float64(data=value))

    def reset_callback(self, msg: Bool):
        """Reset the simulation"""
        if msg.data:
            self.get_logger().info('Reseteando simulación')
            self.robot.reset()
            self.publish_markers()

def main(args=None):
    rclpy.init(args=args)
    node = KinematicSimulator()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
