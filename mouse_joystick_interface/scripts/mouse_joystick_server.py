#!/usr/bin/env python3
# Copyright 2026 Etienne Moullet
# SPDX-License-Identifier: Apache-2.0
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Browser-based mouse joystick interface for ROS 2 teleoperation commands."""

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import os
from pathlib import Path
import subprocess
import threading
from typing import Optional

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Joy, JointState
from std_msgs.msg import String


_OUTPUT_TYPE_JOY = 'joy'
_OUTPUT_TYPE_JOINT  = 'joint'
_JOY_BUTTON_COUNT = 12
_JOINT_SLIDER_COUNT = 7
_SUPPORTED_JOINT_SLIDER_COUNTS = (6, 7)
_JOY_BUTTON_TYPE_PRESS = 'press'
_JOY_BUTTON_TYPE_TOGGLE = 'toggle'
_SUPPORTED_JOY_BUTTON_TYPES = (_JOY_BUTTON_TYPE_PRESS, _JOY_BUTTON_TYPE_TOGGLE)


def _clamp(value: float, minimum: float, maximum: float) -> float:
    """Clamp a floating-point value to an inclusive range."""
    return max(minimum, min(maximum, value))


def _validate_joy_mapping(
    axis_count: int,
    x_axis_index: int,
    x_axis_scale: float,
    y_axis_index: int,
    y_axis_scale: float,
) -> None:
    """Validate the configured mapping from browser coordinates to Joy axes."""
    if axis_count <= 0:
        raise ValueError('joy_axis_count must be greater than zero')

    for axis_name, axis_index in (
        ('joy_axes.x.index', x_axis_index),
        ('joy_axes.y.index', y_axis_index),
    ):
        if axis_index < 0 or axis_index >= axis_count:
            raise ValueError(
                f'{axis_name} must be in [0, {axis_count - 1}], got {axis_index}'
            )

    if x_axis_index == y_axis_index:
        raise ValueError('joy_axes.x.index and joy_axes.y.index must be different')

    for scale_name, scale in (
        ('joy_axes.x.scale', x_axis_scale),
        ('joy_axes.y.scale', y_axis_scale),
    ):
        if not math.isfinite(scale):
            raise ValueError(f'{scale_name} must be finite, got {scale}')


def _build_joy_axes(
    x: float,
    y: float,
    axis_count: int,
    x_axis_index: int,
    x_axis_scale: float,
    y_axis_index: int,
    y_axis_scale: float,
) -> list[float]:
    """Build a zero-filled Joy axis array from normalized browser coordinates."""
    axes = [0.0] * axis_count
    axes[x_axis_index] = _clamp(float(x) * x_axis_scale, -1.0, 1.0)
    axes[y_axis_index] = _clamp(float(y) * y_axis_scale, -1.0, 1.0)
    return axes


def _validate_joy_buttons(buttons: object) -> list[int]:
    """Return a validated 12-entry Joy button array."""
    if not isinstance(buttons, list) or len(buttons) != _JOY_BUTTON_COUNT:
        raise ValueError(f'buttons must be a list of exactly {_JOY_BUTTON_COUNT} entries')

    if any(type(value) is not int or value not in (0, 1) for value in buttons):
        raise ValueError('buttons entries must be integers containing only 0 or 1')

    return list(buttons)


def _validate_joint_sliders(sliders: object) -> list[float]:
    """Return a validated joint slider array for a six- or seven-joint robot."""
    if not isinstance(sliders, list) or len(sliders) not in _SUPPORTED_JOINT_SLIDER_COUNTS:
        raise ValueError(
            'sliders must be a list of exactly 6 or 7 entries'
        )

    if any(
        type(value) not in (int, float) or not math.isfinite(value)
        for value in sliders
    ):
        raise ValueError('sliders entries must be finite numbers')

    return [float(value) for value in sliders]


def _validate_joy_button_types(button_types: object) -> list[str]:
    """Return a validated, index-ordered list of Joy button behaviors."""
    if not isinstance(button_types, list) or len(button_types) != _JOY_BUTTON_COUNT:
        raise ValueError(
            f'joy button types must be a list of exactly {_JOY_BUTTON_COUNT} entries'
        )

    validated_types = []
    for index, button_type in enumerate(button_types):
        if type(button_type) is not str or button_type not in _SUPPORTED_JOY_BUTTON_TYPES:
            supported = ', '.join(_SUPPORTED_JOY_BUTTON_TYPES)
            raise ValueError(
                f'joy_buttons.button_{index}.type must be one of: {supported}'
            )
        validated_types.append(button_type)

    return validated_types


def _validate_button_size(width: object, height: object) -> tuple[int, int]:
    """Require positive integer CSS pixel dimensions."""
    for name, value in (('width_px', width), ('height_px', height)):
        if type(value) is not int or value <= 0:
            raise ValueError(f'joy_buttons.{name} must be a positive integer')
    return width, height


def _validate_joystick_diameter(value: object) -> int:
    """Require a positive integer joystick diameter in CSS pixels."""
    if type(value) is not int or value <= 0:
        raise ValueError('joystick_diameter_px must be a positive integer')
    return value


def _validate_interaction_mode(value: object) -> str:
    """Validate the initial browser joystick interaction mode."""
    if value not in ('click', 'mouseover'):
        raise ValueError('interaction_mode must be click or mouseover')
    return value


def _build_runtime_config(
    joy_button_types: list[str], joy_button_labels: list[str],
    button_width: int, button_height: int, joystick_diameter: int, interaction_mode: str,
) -> dict:
    """Build the browser-visible joystick configuration."""
    return {
        'joystick_diameter_px': joystick_diameter,
        'interaction_mode': interaction_mode,
        'joy_button_types': _validate_joy_button_types(joy_button_types),
        'joy_button_labels': joy_button_labels,
        'joy_button_width_px': button_width,
        'joy_button_height_px': button_height,
    }


def _build_joy_message(
    x: float,
    y: float,
    stamp,
    axis_count: int,
    x_axis_index: int,
    x_axis_scale: float,
    y_axis_index: int,
    y_axis_scale: float,
    buttons: Optional[list[int]] = None,
) -> Joy:
    """Build a timestamped Joy output using the configured axis mapping."""
    joy_msg = Joy()
    joy_msg.header.stamp = stamp
    joy_msg.axes = _build_joy_axes(
        x,
        y,
        axis_count,
        x_axis_index,
        x_axis_scale,
        y_axis_index,
        y_axis_scale,
    )
    joy_msg.buttons = (
        [0] * _JOY_BUTTON_COUNT if buttons is None else _validate_joy_buttons(buttons)
    )
    return joy_msg

def _build_joint_message(
    stamp,
    sliders: list[float],
    JointGoButton: bool,       
) -> Joy:
    joint_msg = Joy()
    joint_msg.header.stamp = stamp
    joint_msg.axes = sliders
    joint_msg.buttons = [JointGoButton]
    return joint_msg


class _TeleopHandler(BaseHTTPRequestHandler):
    """HTTP handler serving the joystick UI and receiving teleop updates."""

    node: Optional['MouseJoystickInterface'] = None
    web_root: Optional[Path] = None

    def _send_json(self, payload: dict, status: int = 200) -> None:
        """Send a JSON response to the browser."""
        data = json.dumps(payload).encode('utf-8')
        self.send_response(status)
        self.send_header('Content-Type', 'application/json')
        self.send_header('Content-Length', str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def _send_html(self, html: bytes) -> None:
        """Send the joystick page HTML."""
        self.send_response(200)
        self.send_header('Content-Type', 'text/html; charset=utf-8')
        self.send_header('Content-Length', str(len(html)))
        self.end_headers()
        self.wfile.write(html)

    def do_GET(self) -> None:
        """Serve the web joystick page or its runtime output configuration."""
        if self.path == '/active_mode':
            if self.node is None:
                self._send_json({'ok': False, 'error': 'server_not_ready'}, status=503)
                return
            self._send_json({'active_mode': self.node.active_mode_})
            return
        if self.path == '/robot_position':
            if self.node is None:
                self._send_json({'ok': False, 'error': 'server_not_ready'}, status=503)
                return
            self._send_json({'robot_position': self.node.robot_position})
            return
        if self.path == '/config':
            if self.node is None:
                self._send_json({'ok': False, 'error': 'server_not_ready'}, status=503)
                return

            self._send_json(
                _build_runtime_config(
                    self.node.joy_button_types_,
                    self.node.joy_button_labels_,
                    self.node.joy_button_width_,
                    self.node.joy_button_height_,
                    self.node.joystick_diameter_,
                    self.node.interaction_mode_,
                )
            )
            return

        if self.path not in ['/', '/index.html']:
            self.send_error(404)
            return

        if self.web_root is None:
            self.send_error(500)
            return

        index_path = self.web_root / 'index.html'
        if not index_path.exists():
            self.send_error(404)
            return

        self._send_html(index_path.read_bytes())

    def do_POST(self) -> None:
        """Accept a joystick command payload and publish it through ROS."""
        if self.path == '/layout-warning':
            if self.node is None:
                self._send_json({'ok': False, 'error': 'server_not_ready'}, status=503)
                return
            self.node.get_logger().warning(
                'Mouse joystick UI scaled down to fit the browser window.'
            )
            self._send_json({'ok': True})
            return
        if self.path != '/teleop':
            self.send_error(404)
            return

        if self.node is None:
            self._send_json({'ok': False, 'error': 'server_not_ready'}, status=503)
            return

        try:
            content_length = int(self.headers.get('Content-Length', '0'))
            body = self.rfile.read(content_length) if content_length > 0 else b'{}'
            payload = json.loads(body.decode('utf-8'))
            if not isinstance(payload, dict):
                raise ValueError('payload must be a JSON object')
            x = float(payload.get('x', 0.0))
            y = float(payload.get('y', 0.0))
            joint_sliders_state = _validate_joint_sliders(
                payload.get('sliders', [0.0] * _JOINT_SLIDER_COUNT)
            )
            joint_go_button = payload.get('JointGoButton', False)

            buttons = (
                [0] * _JOY_BUTTON_COUNT
                if 'buttons' not in payload
                else _validate_joy_buttons(payload['buttons'])
            )
        except (ValueError, TypeError, json.JSONDecodeError):
            self._send_json({'ok': False, 'error': 'invalid_payload'}, status=400)
            return

        x = max(-1.0, min(1.0, x))
        y = max(-1.0, min(1.0, y))
        self.node.publish_teleop_command(x, y, buttons, joint_sliders_state, joint_go_button)
        self._send_json({'ok': True})
        

    def log_message(self, fmt: str, *args: object) -> None:
        """Suppress the default per-request HTTP access log."""
        return


class MouseJoystickInterface(Node):
    """ROS 2 node hosting a web joystick and publishing configured commands."""

    def __init__(self) -> None:
        """Create the publisher and start the local HTTP server."""
        super().__init__('mouse_joystick_interface')

        self.declare_parameter('host', '127.0.0.1')
        self.declare_parameter('port', 8765)
        self.declare_parameter('auto_open_browser', True)
        self.declare_parameter('interaction_mode', 'click')
        self.declare_parameter('active_mode_topic', '/joystick_mapper/mouse/active_mode')
        self.declare_parameter('joystick_diameter_px', 400)
        self.declare_parameter('joy_topic', '/joy')
        self.declare_parameter('joint_topic', '/joint_target_sliders')
        self.declare_parameter('joint_states_topic', '/joint_states')
        self.declare_parameter('joy_axis_count', 2)
        self.declare_parameter('joy_axes.x.index', 0)
        self.declare_parameter('joy_axes.x.scale', 1.0)
        self.declare_parameter('joy_axes.y.index', 1)
        self.declare_parameter('joy_axes.y.scale', 1.0)
        self.declare_parameter('joy_buttons.width_px', 89)
        self.declare_parameter('joy_buttons.height_px', 44)
        for button_index in range(_JOY_BUTTON_COUNT):
            self.declare_parameter(
                f'joy_buttons.button_{button_index}.type',
                _JOY_BUTTON_TYPE_PRESS,
            )
            self.declare_parameter(f'joy_buttons.button_{button_index}.label', '')

        host = self.get_parameter('host').get_parameter_value().string_value
        port = self.get_parameter('port').get_parameter_value().integer_value
        auto_open_browser = (
            self.get_parameter('auto_open_browser').get_parameter_value().bool_value
        )
        self.joystick_diameter_ = _validate_joystick_diameter(
            self.get_parameter('joystick_diameter_px').value
        )
        self.interaction_mode_ = _validate_interaction_mode(
            self.get_parameter('interaction_mode').value
        )
        joy_topic = self.get_parameter('joy_topic').get_parameter_value().string_value
        joint_topic = self.get_parameter('joint_topic').get_parameter_value().string_value
        self.joy_axis_count_ = self.get_parameter('joy_axis_count').value
        self.joy_x_axis_index_ = self.get_parameter('joy_axes.x.index').value
        self.joy_x_axis_scale_ = self.get_parameter('joy_axes.x.scale').value
        self.joy_y_axis_index_ = self.get_parameter('joy_axes.y.index').value
        self.joy_y_axis_scale_ = self.get_parameter('joy_axes.y.scale').value
        self.joy_button_width_, self.joy_button_height_ = _validate_button_size(
            self.get_parameter('joy_buttons.width_px').value,
            self.get_parameter('joy_buttons.height_px').value,
        )
        self.joy_button_types_ = [
            self.get_parameter(f'joy_buttons.button_{button_index}.type').value
            for button_index in range(_JOY_BUTTON_COUNT)
        ]
        self.joy_button_labels_ = [
            self.get_parameter(f'joy_buttons.button_{button_index}.label').value
            or str(button_index)
            for button_index in range(_JOY_BUTTON_COUNT)
        ]

        self.output_type_ = _OUTPUT_TYPE_JOY
        self.active_mode_ = None
        self.robot_position: Optional[dict[str, float]] = None
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.active_mode_sub_ = self.create_subscription(
            String, self.get_parameter('active_mode_topic').value,
            self._active_mode_callback, qos,
        )
        self.robot_position_sub_ = self.create_subscription(
            JointState,
            self.get_parameter('joint_states_topic').value,
            self._robot_position_callback,
            qos_profile_sensor_data,
        )

        self.teleop_pub_ = None
        self.joy_pub_ = None

        _validate_joy_mapping(
            self.joy_axis_count_,
            self.joy_x_axis_index_,
            self.joy_x_axis_scale_,
            self.joy_y_axis_index_,
            self.joy_y_axis_scale_,
        )
        self.joy_button_types_ = _validate_joy_button_types(self.joy_button_types_)
        self.joy_pub_ = self.create_publisher(Joy, joy_topic, 10)
        self.joint_pub_ = self.create_publisher(Joy, joint_topic, 10)

        self.web_root_ = self._resolve_web_root()
        # BaseHTTPRequestHandler instances are constructed by the HTTP server,
        # so shared ROS/web context is attached to the handler class.
        _TeleopHandler.node = self
        _TeleopHandler.web_root = self.web_root_

        self.server_ = ThreadingHTTPServer((host, int(port)), _TeleopHandler)
        self.server_thread_ = threading.Thread(target=self.server_.serve_forever, daemon=True)
        self.server_thread_.start()

        self.url_ = f'http://{host}:{port}/'
        self.get_logger().info(f'Mouse joystick UI available at: {self.url_}')

        if auto_open_browser:
            self._open_browser(self.url_)

    def _active_mode_callback(self, msg: String) -> None:
        """Store the latest mapper state for browser clients."""
        self.active_mode_ = msg.data or None

    def _robot_position_callback(self, msg: JointState) -> None:
        """Store the latest joint positions in radians, keyed by joint name."""
        if len(msg.name) != len(msg.position):
            self.get_logger().warning(
                'Ignoring joint state message with '
                f'{len(msg.name)} names and {len(msg.position)} positions'
            )
            return

        self.robot_position = dict(zip(msg.name, msg.position))

    def _resolve_web_root(self) -> Path:
        """Return the directory containing the installed browser UI assets."""
        try:
            share_path = Path(get_package_share_directory('mouse_joystick_interface'))
            return share_path / 'web'
        except Exception:
            return Path(__file__).resolve().parent.parent / 'web'

    def _open_browser(self, url: str) -> None:
        """Open the joystick UI in the desktop browser when possible."""
        if not os.environ.get('DISPLAY') and not os.environ.get('WAYLAND_DISPLAY'):
            self.get_logger().info(f'No graphical display detected. Open manually: {url}')
            return

        try:
            subprocess.Popen(
                ['xdg-open', url],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
        except Exception as ex:
            self.get_logger().warn(f'Failed to auto-open browser: {ex}')

    def publish_teleop_command(
        self,
        x: float,
        y: float,
        buttons: Optional[list[int]] = None,
        sliders: Optional[list[float]] = None,
        JointGoButton: bool = False
    ) -> None:
        """Publish normalized browser coordinates using the selected output type."""


        was_joint = self.output_type_ == _OUTPUT_TYPE_JOINT

        if JointGoButton or was_joint:
            self.joint_pub_.publish(
                _build_joint_message(
                    self.get_clock().now().to_msg(),
                    sliders,
                    JointGoButton,
                )
            )
        else:
            self.joy_pub_.publish(
                _build_joy_message(
                    x,
                    y,
                    self.get_clock().now().to_msg(),
                    self.joy_axis_count_,
                    self.joy_x_axis_index_,
                    self.joy_x_axis_scale_,
                    self.joy_y_axis_index_,
                    self.joy_y_axis_scale_,
                    buttons,
                )
            )

        self.output_type_ = _OUTPUT_TYPE_JOINT if JointGoButton else _OUTPUT_TYPE_JOY
        return

    def shutdown_server(self) -> None:
        """Stop the HTTP server and release its listening socket."""
        if hasattr(self, 'server_') and self.server_ is not None:
            self.server_.shutdown()
            self.server_.server_close()


def main(args=None) -> None:
    """Run the mouse joystick interface node."""
    rclpy.init(args=args)
    node = MouseJoystickInterface()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown_server()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
