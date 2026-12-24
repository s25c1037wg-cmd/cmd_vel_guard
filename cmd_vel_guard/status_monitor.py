# SPDX-FileCopyrightText: 2026 Yusuke Kimura
# SPDX-License-Identifier: MIT

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String


class GuardStatusMonitorNode(Node):
    """Companion node that monitors /guard_status and /estop_active transitions."""

    def __init__(self) -> None:
        super().__init__('guard_status_monitor')
        self._last_status = ''
        self._last_estop = None

        self.create_subscription(String, 'guard_status', self._on_status, 10)
        self.create_subscription(Bool, 'estop_active', self._on_estop, 10)
        self.get_logger().info('guard_status_monitor started')

    def _on_status(self, msg: String) -> None:
        if msg.data == self._last_status:
            return
        self._last_status = msg.data
        if msg.data in ('ESTOP', 'TIMEOUT'):
            self.get_logger().warn(f'Safety alert: guard status is {msg.data}')
        else:
            self.get_logger().info(f'Guard status: {msg.data}')

    def _on_estop(self, msg: Bool) -> None:
        if msg.data == self._last_estop:
            return
        self._last_estop = msg.data
        if msg.data:
            self.get_logger().warn('Emergency stop state: ACTIVE')
        else:
            self.get_logger().info('Emergency stop state: RELEASED')


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GuardStatusMonitorNode()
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
