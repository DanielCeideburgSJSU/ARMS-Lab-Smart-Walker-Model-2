import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64


class RobotSimulator(Node):
    def __init__(self):
        super().__init__('robot_simulator')
        self.declare_parameter('wheel_diameter', 0.235)  # meters
        self.declare_parameter('wheel_base', 0.660)       # meters
        self.wheel_diameter = self.get_parameter('wheel_diameter').get_parameter_value().double_value
        self.wheel_base = self.get_parameter('wheel_base').get_parameter_value().double_value

        self.publisher_ = self.create_publisher(JointState, 'encoder_data', 10)
        self.left_wheel_velocity_subscription = self.create_subscription(
            Float64, 'left_wheel_velocity', self.left_wheel_velocity_sub, 10)
        self.right_wheel_velocity_subscription = self.create_subscription(
            Float64, 'right_wheel_velocity', self.right_wheel_velocity_sub, 10)

        self.left_vel  = 0.0
        self.right_vel = 0.0
        self.left_pos  = 0.0
        self.right_pos = 0.0

        self.encoder_msg = JointState()
        self.encoder_msg.name = ['left_wheel', 'right_wheel']

        self.frequency = 30  # Hz
        self.dt = 1.0 / self.frequency
        self.timer = self.create_timer(self.dt, self.timer_callback)

    def left_wheel_velocity_sub(self, msg: Float64) -> None:
        self.left_vel = msg.data

    def right_wheel_velocity_sub(self, msg: Float64) -> None:
        self.right_vel = msg.data

    def timer_callback(self) -> None:
        self.left_pos  += self.left_vel  * self.dt
        self.right_pos += self.right_vel * self.dt
        self.encoder_msg.header.stamp = self.get_clock().now().to_msg()
        self.encoder_msg.position = [self.left_pos,  self.right_pos]
        self.encoder_msg.velocity = [self.left_vel,  self.right_vel]
        self.publisher_.publish(self.encoder_msg)


def main(args=None):
    rclpy.init(args=args)
    robot_simulator = RobotSimulator()
    try:
        rclpy.spin(robot_simulator)
    except KeyboardInterrupt:
        pass
    finally:
        robot_simulator.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
