# SPDX-FileCopyrightText: 2026 Yusuke Kimura
# SPDX-License-Identifier: MIT

from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger

from cmd_vel_guard.safety_filter import GuardConfig, VelocityGuardFilter


class CmdVelGuardNode(Node):
    """ROS 2 node that guards Twist velocity commands before sending to a robot."""

    def __init__(self) -> None:
        super().__init__('cmd_vel_guard')

        self.declare_parameter('publish_rate', 20.0)
        self.declare_parameter('max_linear_vel', 0.5)
        self.declare_parameter('max_lateral_vel', 0.0)
        self.declare_parameter('max_angular_vel', 1.5)
        self.declare_parameter('max_linear_accel', 1.0)
        self.declare_parameter('max_lateral_accel', 1.0)
        self.declare_parameter('max_angular_accel', 3.0)
        self.declare_parameter('watchdog_timeout', 0.5)

        publish_rate = float(self.get_parameter('publish_rate').value)
        if publish_rate <= 0.0:
            raise ValueError('publish_rate must be positive')

        config = GuardConfig(
            max_linear_vel=float(self.get_parameter('max_linear_vel').value),
            max_lateral_vel=float(self.get_parameter('max_lateral_vel').value),
            max_angular_vel=float(self.get_parameter('max_angular_vel').value),
            max_linear_accel=float(self.get_parameter('max_linear_accel').value),
            max_lateral_accel=float(self.get_parameter('max_lateral_accel').value),
            max_angular_accel=float(self.get_parameter('max_angular_accel').value),
            watchdog_timeout=float(self.get_parameter('watchdog_timeout').value),
        )
        self._filter = VelocityGuardFilter(config)
        self._last_step_time = self._now_sec()
        self._last_status = ''

        self._cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self._status_pub = self.create_publisher(String, 'guard_status', 10)
        self._estop_pub = self.create_publisher(Bool, 'estop_active', 10)
        self._raw_sub = self.create_subscription(
            Twist, 'cmd_vel_raw', self._on_raw_cmd, 10
        )
        self._estop_srv = self.create_service(SetBool, 'estop', self._on_estop)
        self._reset_srv = self.create_service(Trigger, 'reset_guard', self._on_reset)
        self._timer = self.create_timer(1.0 / publish_rate, self._on_timer)

        self.get_logger().info(
            'cmd_vel_guard started '
            f'(max_lin={config.max_linear_vel}, max_lat={config.max_lateral_vel}, '
            f'max_ang={config.max_angular_vel}, watchdog={config.watchdog_timeout}s)'
        )

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_raw_cmd(self, msg: Twist) -> None:
        sanitized = self._filter.set_command(
            msg.linear.x,
            msg.angular.z,
            self._now_sec(),
            linear_y=msg.linear.y,
        )
        if sanitized:
            self.get_logger().warn(
                'Non-finite velocity command received; replaced with 0.0'
            )

    def _on_estop(
        self, request: SetBool.Request, response: SetBool.Response
    ) -> SetBool.Response:
        self._filter.set_estop(request.data)
        response.success = True
        if request.data:
            response.message = 'Emergency stop activated'
            self.get_logger().warn(response.message)
        else:
            response.message = 'Emergency stop released'
            self.get_logger().info(response.message)
        return response

    def _on_reset(
        self, _request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        if self._filter.reset():
            response.success = True
            response.message = 'Guard state reset to IDLE'
            self.get_logger().info(response.message)
        else:
            response.success = False
            response.message = 'Cannot reset while emergency stop is active'
            self.get_logger().warn(response.message)
        return response

    def _on_timer(self) -> None:
        now = self._now_sec()
        dt = max(now - self._last_step_time, 0.0)
        self._last_step_time = now

        output = self._filter.step(now, dt)

        twist_msg = Twist()
        twist_msg.linear.x = output.linear_x
        twist_msg.linear.y = output.linear_y
        twist_msg.angular.z = output.angular_z
        self._cmd_pub.publish(twist_msg)

        status_msg = String()
        status_msg.data = output.status
        self._status_pub.publish(status_msg)

        estop_msg = Bool()
        estop_msg.data = self._filter.estop_active
        self._estop_pub.publish(estop_msg)

        if output.status != self._last_status:
            self.get_logger().info(f'Guard status changed: {output.status}')
            self._last_status = output.status


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CmdVelGuardNode()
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
