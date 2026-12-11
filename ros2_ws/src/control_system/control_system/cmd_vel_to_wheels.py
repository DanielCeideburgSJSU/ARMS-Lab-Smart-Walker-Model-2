#!/usr/bin/env python3
"""Convert cmd_vel Twist to left/right wheel angular velocities.

Subscribes to `cmd_vel` (geometry_msgs/Twist) and publishes
`left_wheel_velocity` and `right_wheel_velocity` (std_msgs/Float64).
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64
from geometry_msgs.msg import Twist


class CmdVelToWheels(Node):

    def __init__(self):
        super().__init__('cmd_vel_to_wheels')
        self.declare_parameter('wheel_radius', 0.1175)  # m
        self.declare_parameter('walker_width', 0.660)  # m

        self.wheel_radius: float = self.get_parameter('wheel_radius').value
        self.walker_width: float = self.get_parameter('walker_width').value

        self.left_pub = self.create_publisher(Float64, 'left_wheel_velocity', 10)
        self.right_pub = self.create_publisher(Float64, 'right_wheel_velocity', 10)
        self.create_subscription(Twist, 'input_twist', self._cmd_vel_cb, 10)

    def _cmd_vel_cb(self, msg: Twist) -> None:
        v = msg.linear.x
        w = msg.angular.z
        v_r = v + w * self.walker_width / 2.0
        v_l = v - w * self.walker_width / 2.0
        self.right_pub.publish(Float64(data=v_r / self.wheel_radius))
        self.left_pub.publish(Float64(data=v_l / self.wheel_radius))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CmdVelToWheels()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
