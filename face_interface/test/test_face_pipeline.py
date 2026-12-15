# Copyright 2026 Etienne Moullet
# SPDX-License-Identifier: Apache-2.0

"""Exercise the installed face launch using synthetic Joy, without hardware."""

import os
from pathlib import Path
import signal
import subprocess
import time
import uuid

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TwistStamped
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import Joy
from std_msgs.msg import Float64MultiArray, String
import yaml


class Pipeline:
    def __init__(self, node, executor, process, topic):
        self.node = node
        self.executor = executor
        self.process = process
        self.publisher = node.create_publisher(Joy, topic, 10)
        self.commands = []
        self.requests = []
        self.gripper_commands = []

    def wait(self, predicate, on_tick=None):
        deadline = time.monotonic() + 10.0
        while time.monotonic() < deadline:
            assert self.process.poll() is None, 'Face launch exited early'
            if on_tick is not None:
                on_tick()
            self.executor.spin_once(timeout_sec=0.02)
            if predicate():
                return
        raise AssertionError('Timed out waiting for face mapper output')

    def pump(self, seconds=0.1):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            self.executor.spin_once(timeout_sec=0.01)

    def message(self, axes, buttons=(0, 0, 0)):
        message = Joy()
        message.header.stamp = self.node.get_clock().now().to_msg()
        message.axes = [float(value) for value in axes]
        message.buttons = list(buttons)
        return message

    def send(self, axes, buttons=(0, 0, 0)):
        previous_count = len(self.commands)
        self.publisher.publish(self.message(axes, buttons))
        self.wait(lambda: len(self.commands) > previous_count)
        return self.commands[-1]


@pytest.fixture
def pipeline(tmp_path):
    # Private topics keep these tests away from any running robot stack.
    prefix = '/face_test_' + uuid.uuid4().hex
    share = Path(get_package_share_directory('face_interface'))
    document = yaml.safe_load((share / 'config' / 'explorer_face_params.yaml').read_text())
    params = document['joystick_mapper']['ros__parameters']
    params.update({
        'joy_topic': prefix + '/joy', 'output_topic': prefix + '/command',
        'mode_request_topic': prefix + '/mode_request',
        'gripper_command_topic': prefix + '/gripper',
    })
    config = tmp_path / 'face.yaml'
    config.write_text(yaml.safe_dump(document))
    context = rclpy.context.Context()
    rclpy.init(context=context)
    node = rclpy.create_node('observer', namespace=prefix, context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    process = None
    log = (tmp_path / 'face_launch.log').open('w+')
    try:
        process = subprocess.Popen([
            'ros2', 'launch', 'face_interface', 'face_interface.launch.py',
            'start_playability:=false', 'start_joy:=false', 'config_file:=' + str(config),
        ], stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        observer = Pipeline(node, executor, process, params['joy_topic'])
        subscriptions = [
            node.create_subscription(
                TwistStamped, params['output_topic'], observer.commands.append, 10),
            node.create_subscription(
                String, params['mode_request_topic'], observer.requests.append, 10),
            node.create_subscription(
                Float64MultiArray, params['gripper_command_topic'],
                observer.gripper_commands.append, 10),
        ]
        observer.wait(lambda: (
            observer.publisher.get_subscription_count() == 1
            and all(subscription.get_publisher_count() == 1 for subscription in subscriptions)
        ))
        # DDS graph discovery can precede reader/writer matching.
        observer.wait(lambda: bool(observer.commands), on_tick=lambda: (
            observer.publisher.publish(observer.message([0.0, 0.0]))))
        observer.pump()
        yield observer
    finally:
        if process is not None:
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=5)
        executor.shutdown()
        node.destroy_node()
        context.shutdown()
        log.seek(0)
        print(log.read())
        log.close()


def _assert_command(command, linear, angular, frame_id='base_link'):
    assert command.header.frame_id == frame_id
    assert command.header.stamp.sec > 0
    vector = command.twist.linear
    assert [vector.x, vector.y, vector.z] == pytest.approx(linear, abs=1e-6)
    vector = command.twist.angular
    assert [vector.x, vector.y, vector.z] == pytest.approx(angular, abs=1e-6)


def test_translation_mapping_dead_zone_saturation_and_missing_axes(pipeline):
    # B1 maps inverted axis 1 to X and axis 0 to Y. Full scale is 0.4.
    for axes, expected in (
        ([0.0, 0.0], [0.0, 0.0, 0.0]),
        ([0.19, -0.19], [0.0, 0.0, 0.0]),
        ([0.2, -0.2], [0.0, 0.0, 0.0]),
        ([0.6, -0.6], [0.2, 0.2, 0.0]),
        ([-1.0, 1.0, 1.0], [-0.4, -0.4, 0.0]),
        ([2.0, -2.0], [0.4, 0.4, 0.0]),
        ([], [0.0, 0.0, 0.0]),
        ([1.0], [0.0, 0.4, 0.0]),
    ):
        _assert_command(pipeline.send(axes, buttons=[]), expected, [0.0] * 3)


def test_button_edges_cycle_modes_and_control_snake_and_gripper(pipeline):
    axes = [0.6, -1.0]
    zero = [0.0, 0.0, 0.0]
    mode_button = (0, 0, 1)
    snake_button = (1, 0, 0)
    gripper_button = (0, 1, 0)
    b1 = ([0.4, 0.2, 0.0], zero, 'base_link')
    b2 = ([0.0, 0.0, -0.4], [0.0, 0.0, 0.2], 'effector_frame')
    b3 = (zero, [0.2, -0.4, 0.0], 'effector_frame')

    _assert_command(pipeline.send(axes), *b1)
    _assert_command(pipeline.send(axes, mode_button), *b2)
    _assert_command(pipeline.send(axes, mode_button), *b2)
    _assert_command(pipeline.send(axes), *b2)
    _assert_command(pipeline.send(axes, mode_button), *b3)
    _assert_command(pipeline.send(axes), *b3)
    _assert_command(pipeline.send(axes, mode_button), *b1)
    _assert_command(pipeline.send(axes, buttons=[0, 0, 0] + [1] * 9), *b1)
    pipeline.pump()
    assert pipeline.requests == []
    assert pipeline.gripper_commands == []

    _assert_command(pipeline.send(axes, snake_button), *b1)
    pipeline.wait(lambda: bool(pipeline.requests))
    pipeline.send(axes, snake_button)
    pipeline.pump()
    assert [request.data for request in pipeline.requests] == ['geometric/snake']
    pipeline.send(axes)
    pipeline.wait(lambda: len(pipeline.requests) >= 2)

    _assert_command(pipeline.send(axes, gripper_button), *b1)
    pipeline.wait(lambda: bool(pipeline.gripper_commands))
    pipeline.send(axes, gripper_button)
    pipeline.send(axes)
    pipeline.pump()
    assert [list(command.data) for command in pipeline.gripper_commands] == [[1.1]]
    pipeline.send(axes, gripper_button)
    pipeline.wait(lambda: len(pipeline.gripper_commands) >= 2)
    pipeline.pump()
    assert [request.data for request in pipeline.requests] == ['geometric/snake', 'geometric/both']
    assert [list(command.data) for command in pipeline.gripper_commands] == [[1.1], [0.2]]
