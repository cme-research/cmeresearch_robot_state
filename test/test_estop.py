# Copyright 2026 CME Research
# SPDX-License-Identifier: GPL-3.0-only

"""
Software e-stop of sm_robot (not a safety function, see sm_robot.hpp).

* /robot_state and /hardware/e_stop are republished every 200 ms (heartbeat).
* /hardware/e_stop_trigger enters the e-stop (idempotent) and cancels the
  Nav2 goals (a fake /navigate_to_pose server receives the cancel request).
* /hardware/e_stop_reset and /robot_cmd "reset" are refused while the wheel
  joints move or /joint_states is stale, and accepted when standing still.
"""

import threading
import time
import unittest

from cmeresearch_msgs.msg import RobotState
import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
from nav2_msgs.action import NavigateToPose
import pytest
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

LATCHED = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)
WHEELS = ['front_left_wheel_joint', 'front_right_wheel_joint',
          'rear_left_wheel_joint', 'rear_right_wheel_joint']


@pytest.mark.launch_test
def generate_test_description():
    return launch.LaunchDescription([
        launch_ros.actions.Node(
            package='cmeresearch_robot_state',
            executable='sm_robot_node',
            name='sm_robot',
            output='screen',
            parameters=[{'init_timeout_sec': 0.5,
                         'standstill_velocity': 0.05,
                         'standstill_max_age': 0.5}],
        ),
        launch_testing.actions.ReadyToTest(),
    ])


class TestEstop(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('test_estop')
        cls.lock = threading.Lock()
        cls.states = []          # (monotonic receive time, state)
        cls.e_stop = []          # bool values
        cls.wheel_velocity = 0.0
        cls.publish_joints = True
        cls.cancel_requests = 0
        cls.stop_goals = False
        group = ReentrantCallbackGroup()

        cls.node.create_subscription(RobotState, '/robot_state', cls._on_state, LATCHED)
        cls.node.create_subscription(Bool, '/hardware/e_stop', cls._on_e_stop, LATCHED)
        cls.cmd = cls.node.create_publisher(String, '/robot_cmd', 10)
        cls.joints = cls.node.create_publisher(JointState, '/joint_states', 10)
        cls.node.create_timer(0.05, cls._publish_joints)
        cls.trigger = cls.node.create_client(Trigger, '/hardware/e_stop_trigger')
        cls.reset = cls.node.create_client(Trigger, '/hardware/e_stop_reset')

        cls.nav_server = ActionServer(
            cls.node, NavigateToPose, '/navigate_to_pose',
            execute_callback=cls._execute,
            goal_callback=lambda _goal: GoalResponse.ACCEPT,
            cancel_callback=cls._on_cancel,
            callback_group=group)
        cls.nav_client = ActionClient(cls.node, NavigateToPose, '/navigate_to_pose',
                                      callback_group=group)

        cls.executor = MultiThreadedExecutor(num_threads=4)
        cls.executor.add_node(cls.node)
        cls.thread = threading.Thread(target=cls.executor.spin, daemon=True)
        cls.thread.start()

    @classmethod
    def tearDownClass(cls):
        cls.stop_goals = True
        time.sleep(0.2)
        cls.executor.shutdown()
        cls.nav_server.destroy()
        cls.nav_client.destroy()
        cls.node.destroy_node()
        rclpy.shutdown()

    # ---- callbacks -------------------------------------------------------

    @classmethod
    def _on_state(cls, msg):
        with cls.lock:
            cls.states.append((time.monotonic(), msg.state))

    @classmethod
    def _on_e_stop(cls, msg):
        with cls.lock:
            cls.e_stop.append(msg.data)

    @classmethod
    def _publish_joints(cls):
        if not cls.publish_joints:
            return
        msg = JointState()
        msg.header.stamp = cls.node.get_clock().now().to_msg()
        msg.name = WHEELS + ['lidar_joint']
        msg.position = [0.0] * 5
        msg.velocity = [cls.wheel_velocity] * 4 + [1.0]
        cls.joints.publish(msg)

    @classmethod
    def _on_cancel(cls, _goal_handle):
        with cls.lock:
            cls.cancel_requests += 1
        return CancelResponse.ACCEPT

    @classmethod
    def _execute(cls, goal_handle):
        while not goal_handle.is_cancel_requested and not cls.stop_goals:
            time.sleep(0.05)
        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
        else:
            goal_handle.abort()
        return NavigateToPose.Result()

    # ---- helpers ---------------------------------------------------------

    def last_state(self):
        with self.lock:
            return self.states[-1][1] if self.states else None

    def last_e_stop(self):
        with self.lock:
            return self.e_stop[-1] if self.e_stop else None

    def wait_until(self, predicate, timeout=10.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if predicate():
                return True
            time.sleep(0.05)
        return False

    def call(self, client):
        self.assertTrue(client.wait_for_service(timeout_sec=10.0), client.srv_name)
        future = client.call_async(Trigger.Request())
        self.assertTrue(self.wait_until(future.done, 10.0), f'{client.srv_name} timed out')
        return future.result()

    def set_wheels(self, velocity):
        type(self).wheel_velocity = velocity
        time.sleep(0.3)   # let a few joint_states arrive

    # ---- tests (run in name order) ----------------------------------------

    def test_01_heartbeat(self):
        self.assertTrue(self.wait_until(lambda: self.last_state() == 'idle'),
                        f'never idle, last {self.last_state()}')
        with self.lock:
            before = len(self.states)
        time.sleep(1.0)
        with self.lock:
            received = self.states[before:]
        # 200 ms period -> ~5 per second; allow for jitter.
        self.assertGreaterEqual(len(received), 4, f'heartbeat: {len(received)} msgs in 1 s')
        self.assertTrue(all(s == 'idle' for _, s in received))
        self.assertIs(self.last_e_stop(), False)

    def test_02_reset_refused_when_not_in_estop(self):
        res = self.call(self.reset)
        self.assertFalse(res.success)
        self.assertIn('not in emergency stop', res.message)

    def test_03_trigger_enters_estop_and_cancels_nav_goal(self):
        self.assertTrue(self.nav_client.wait_for_server(timeout_sec=10.0))
        goal_future = self.nav_client.send_goal_async(NavigateToPose.Goal())
        self.assertTrue(self.wait_until(goal_future.done))
        self.assertTrue(goal_future.result().accepted)
        time.sleep(1.0)   # sm_robot must have discovered the fake server

        res = self.call(self.trigger)
        self.assertTrue(res.success)
        self.assertTrue(self.wait_until(lambda: self.last_state() == 'emergency_stop'))
        self.assertTrue(self.wait_until(lambda: self.last_e_stop() is True),
                        '/hardware/e_stop not true')
        self.assertTrue(self.wait_until(lambda: self.cancel_requests > 0),
                        'Nav2 goal was not cancelled')

        # The e-stop is also republished with the heartbeat.
        with self.lock:
            before = len(self.e_stop)
        time.sleep(1.0)
        with self.lock:
            repeated = self.e_stop[before:]
        self.assertGreaterEqual(len(repeated), 4)
        self.assertTrue(all(repeated))

    def test_04_trigger_is_idempotent(self):
        res = self.call(self.trigger)
        self.assertTrue(res.success)
        time.sleep(0.5)
        self.assertEqual(self.last_state(), 'emergency_stop')

    def test_05_reset_refused_while_wheels_move(self):
        self.set_wheels(0.5)
        res = self.call(self.reset)
        self.assertFalse(res.success)
        self.assertIn('not standing still', res.message)
        self.cmd.publish(String(data='reset'))
        time.sleep(1.0)
        self.assertEqual(self.last_state(), 'emergency_stop')
        self.assertIs(self.last_e_stop(), True)

    def test_06_reset_accepted_when_standing_still(self):
        self.set_wheels(0.0)
        res = self.call(self.reset)
        self.assertTrue(res.success, res.message)
        self.assertTrue(self.wait_until(lambda: self.last_state() == 'idle'),
                        f'not idle after reset, last {self.last_state()}')
        self.assertTrue(self.wait_until(lambda: self.last_e_stop() is False))

    def test_07_robot_cmd_reset_needs_fresh_joint_states(self):
        self.cmd.publish(String(data='emergency_stop'))
        self.assertTrue(self.wait_until(lambda: self.last_state() == 'emergency_stop'))
        type(self).publish_joints = False
        time.sleep(1.0)   # older than standstill_max_age
        res = self.call(self.reset)
        self.assertFalse(res.success)
        self.assertIn('too old', res.message)

        type(self).publish_joints = True
        time.sleep(0.3)
        self.cmd.publish(String(data='reset'))
        self.assertTrue(self.wait_until(lambda: self.last_state() == 'idle'),
                        f'not idle after /robot_cmd reset, last {self.last_state()}')
