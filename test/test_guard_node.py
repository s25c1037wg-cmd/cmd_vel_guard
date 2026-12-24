# SPDX-FileCopyrightText: 2026 Yusuke Kimura
# SPDX-License-Identifier: MIT

import math
import subprocess
import time
from typing import Callable, List

from geometry_msgs.msg import Twist
import pytest
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger


class _GuardTestClient(Node):
    def __init__(self, namespace: str) -> None:
        super().__init__('guard_test_client', namespace=namespace)
        self.twists: List[Twist] = []
        self.statuses: List[str] = []
        self.estops: List[bool] = []

        self.raw_pub = self.create_publisher(Twist, 'cmd_vel_raw', 10)
        self.create_subscription(Twist, 'cmd_vel', self._on_twist, 10)
        self.create_subscription(String, 'guard_status', self._on_status, 10)
        self.create_subscription(Bool, 'estop_active', self._on_estop, 10)
        self.estop_client = self.create_client(SetBool, 'estop')
        self.reset_client = self.create_client(Trigger, 'reset_guard')

    def _on_twist(self, msg: Twist) -> None:
        self.twists.append(msg)

    def _on_status(self, msg: String) -> None:
        self.statuses.append(msg.data)

    def _on_estop(self, msg: Bool) -> None:
        self.estops.append(msg.data)

    def publish_raw(
        self, linear_x: float, angular_z: float, linear_y: float = 0.0
    ) -> None:
        msg = Twist()
        msg.linear.x = linear_x
        msg.linear.y = linear_y
        msg.angular.z = angular_z
        self.raw_pub.publish(msg)

    def spin_until(self, predicate: Callable[[], bool], timeout: float = 5.0) -> bool:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            if predicate():
                return True
        return False

    def call_estop(self, active: bool, timeout: float = 5.0) -> SetBool.Response:
        assert self.estop_client.wait_for_service(timeout_sec=timeout)
        req = SetBool.Request()
        req.data = active
        future = self.estop_client.call_async(req)
        assert self.spin_until(future.done, timeout=timeout)
        return future.result()

    def call_reset(self, timeout: float = 5.0) -> Trigger.Response:
        assert self.reset_client.wait_for_service(timeout_sec=timeout)
        future = self.reset_client.call_async(Trigger.Request())
        assert self.spin_until(future.done, timeout=timeout)
        return future.result()


def _terminate_process(proc: subprocess.Popen) -> None:
    if proc.poll() is None:
        proc.terminate()
        try:
            proc.wait(timeout=5.0)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait(timeout=5.0)


@pytest.fixture(scope='module', autouse=True)
def ros_context():
    rclpy.init()
    yield
    if rclpy.ok():
        rclpy.shutdown()


def test_guard_node_clamp_and_watchdog() -> None:
    namespace = '/test_guard_run'
    proc = subprocess.Popen(
        [
            'ros2',
            'run',
            'cmd_vel_guard',
            'guard_node',
            '--ros-args',
            '-r',
            f'__ns:={namespace}',
            '-p',
            'publish_rate:=20.0',
            '-p',
            'max_linear_vel:=0.4',
            '-p',
            'max_angular_vel:=1.0',
            '-p',
            'max_linear_accel:=4.0',
            '-p',
            'max_angular_accel:=8.0',
            '-p',
            'watchdog_timeout:=0.3',
        ],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )
    client = _GuardTestClient(namespace)
    try:
        assert client.spin_until(lambda: 'IDLE' in client.statuses, timeout=5.0)

        client.twists.clear()
        client.statuses.clear()
        end_pub = time.monotonic() + 0.35
        while time.monotonic() < end_pub:
            client.publish_raw(1.2, -2.5)
            rclpy.spin_once(client, timeout_sec=0.05)

        assert client.twists, 'No /cmd_vel messages received'
        latest = client.twists[-1]
        assert latest.linear.x == pytest.approx(0.4, abs=0.05)
        assert latest.angular.z == pytest.approx(-1.0, abs=0.1)
        assert 'LIMITED' in client.statuses

        client.twists.clear()
        client.statuses.clear()
        assert client.spin_until(
            lambda: 'TIMEOUT' in client.statuses
            and bool(client.twists)
            and abs(client.twists[-1].linear.x) < 1e-6
            and abs(client.twists[-1].angular.z) < 1e-6,
            timeout=3.0,
        )
    finally:
        client.destroy_node()
        _terminate_process(proc)


def test_guard_node_estop_service_and_topic() -> None:
    namespace = '/test_guard_estop'
    proc = subprocess.Popen(
        [
            'ros2',
            'run',
            'cmd_vel_guard',
            'guard_node',
            '--ros-args',
            '-r',
            f'__ns:={namespace}',
            '-p',
            'publish_rate:=20.0',
            '-p',
            'max_linear_vel:=0.5',
            '-p',
            'max_linear_accel:=10.0',
            '-p',
            'watchdog_timeout:=1.0',
        ],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )
    client = _GuardTestClient(namespace)
    try:
        assert client.spin_until(
            lambda: 'IDLE' in client.statuses and False in client.estops,
            timeout=5.0,
        )

        res_on = client.call_estop(True)
        assert res_on.success is True

        client.twists.clear()
        client.statuses.clear()
        client.estops.clear()
        end_pub = time.monotonic() + 0.25
        while time.monotonic() < end_pub:
            client.publish_raw(0.3, 0.4)
            rclpy.spin_once(client, timeout_sec=0.05)

        assert 'ESTOP' in client.statuses
        assert True in client.estops
        assert client.twists[-1].linear.x == pytest.approx(0.0, abs=1e-6)
        assert client.twists[-1].angular.z == pytest.approx(0.0, abs=1e-6)

        drain_end = time.monotonic() + 0.15
        while time.monotonic() < drain_end:
            rclpy.spin_once(client, timeout_sec=0.05)

        res_off = client.call_estop(False)
        assert res_off.success is True

        client.twists.clear()
        client.statuses.clear()
        client.estops.clear()
        assert client.spin_until(
            lambda: 'IDLE' in client.statuses and False in client.estops,
            timeout=3.0,
        )
        assert client.twists[-1].linear.x == pytest.approx(0.0, abs=1e-6)

        end_pub = time.monotonic() + 0.25
        while time.monotonic() < end_pub:
            client.publish_raw(0.25, 0.0)
            rclpy.spin_once(client, timeout_sec=0.05)

        assert client.twists[-1].linear.x == pytest.approx(0.25, abs=0.05)
        assert 'PASS' in client.statuses
    finally:
        client.destroy_node()
        _terminate_process(proc)


def test_guard_node_sanitizes_non_finite_input() -> None:
    namespace = '/test_guard_nan'
    proc = subprocess.Popen(
        [
            'ros2',
            'run',
            'cmd_vel_guard',
            'guard_node',
            '--ros-args',
            '-r',
            f'__ns:={namespace}',
            '-p',
            'publish_rate:=20.0',
            '-p',
            'watchdog_timeout:=1.0',
        ],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )
    client = _GuardTestClient(namespace)
    try:
        assert client.spin_until(lambda: 'IDLE' in client.statuses, timeout=5.0)

        client.twists.clear()
        client.statuses.clear()
        end_pub = time.monotonic() + 0.25
        while time.monotonic() < end_pub:
            client.publish_raw(math.nan, math.inf)
            rclpy.spin_once(client, timeout_sec=0.05)

        assert 'LIMITED' in client.statuses
        assert client.twists[-1].linear.x == pytest.approx(0.0, abs=1e-6)
        assert client.twists[-1].angular.z == pytest.approx(0.0, abs=1e-6)
    finally:
        client.destroy_node()
        _terminate_process(proc)


def test_guard_node_lateral_and_reset_service() -> None:
    namespace = '/test_guard_lateral'
    proc = subprocess.Popen(
        [
            'ros2',
            'run',
            'cmd_vel_guard',
            'guard_node',
            '--ros-args',
            '-r',
            f'__ns:={namespace}',
            '-p',
            'publish_rate:=20.0',
            '-p',
            'max_lateral_vel:=0.3',
            '-p',
            'max_lateral_accel:=10.0',
            '-p',
            'watchdog_timeout:=0.25',
        ],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )
    client = _GuardTestClient(namespace)
    try:
        assert client.spin_until(lambda: 'IDLE' in client.statuses, timeout=5.0)

        client.twists.clear()
        end_pub = time.monotonic() + 0.25
        while time.monotonic() < end_pub:
            client.publish_raw(0.0, 0.0, linear_y=0.9)
            rclpy.spin_once(client, timeout_sec=0.05)

        assert client.twists[-1].linear.y == pytest.approx(0.3, abs=0.05)

        client.statuses.clear()
        assert client.spin_until(lambda: 'TIMEOUT' in client.statuses, timeout=3.0)

        reset_ok = client.call_reset()
        assert reset_ok.success is True
        client.statuses.clear()
        assert client.spin_until(lambda: 'IDLE' in client.statuses, timeout=3.0)

        assert client.call_estop(True).success is True
        reset_blocked = client.call_reset()
        assert reset_blocked.success is False
    finally:
        client.destroy_node()
        _terminate_process(proc)


def test_launch_file_runs_guard_node() -> None:
    proc = subprocess.Popen(
        [
            'ros2',
            'launch',
            'cmd_vel_guard',
            'guard.launch.py',
            'max_linear_vel:=0.25',
            'max_linear_accel:=10.0',
            'watchdog_timeout:=0.5',
        ],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )
    client = _GuardTestClient('')
    try:
        assert client.spin_until(lambda: 'IDLE' in client.statuses, timeout=8.0)

        client.twists.clear()
        end_pub = time.monotonic() + 0.3
        while time.monotonic() < end_pub:
            client.publish_raw(0.9, 0.0)
            rclpy.spin_once(client, timeout_sec=0.05)

        assert client.twists
        assert client.twists[-1].linear.x == pytest.approx(0.25, abs=0.05)
    finally:
        client.destroy_node()
        _terminate_process(proc)
