#!/usr/bin/env python3
"""Replay a collected Gento episode by publishing its 21-D actions.

Data_collector_New writes HDF5 directly. LeRobot is only a later training
conversion and is not required here.

Supported files:

- ``raw_episode_XXXXXX.hdf5`` (collector default, ``openpi_gento_raw_hdf5_v2``)
  uses ``actions/values`` and ``actions/timestamp_ns``.
- ``episode_XXXXXX.hdf5`` (decoded training file, ``openpi_gento_hdf5_v2``)
  uses ``action`` and ``timestamps/action_ns``.

Both store the same canonical order:

``[left_arm(7), left_gripper, right_arm(7), right_gripper, lift, waist_yaw, waist_pitch, head_yaw, head_pitch]``

Commands go to the same ``/tj`` topics as ``openpi_client_gento.py``.
"""

from __future__ import annotations

import argparse
import signal
import time

import h5py
import numpy as np
import rclpy
from marvin_msgs.msg import JointcmdArm
from marvin_msgs.msg import JointcmdBody
from marvin_msgs.msg import JointcmdHead
from marvin_msgs.srv import Int
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32
from std_msgs.msg import Float32MultiArray

ACTION_DIM = 21
JOINT_COUNT = 19
LEFT_ARM = slice(0, 7)
RIGHT_ARM = slice(7, 14)
LIFT_INDEX = 14
BODY = slice(15, 17)
HEAD = slice(17, 19)
RAW_FORMAT = "openpi_gento_raw_hdf5_v2"
TRAINING_FORMAT = "openpi_gento_hdf5_v2"


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Replay a collected Gento HDF5 episode on the robot.")
    parser.add_argument("--episode-path", required=True, help="raw_episode_*.hdf5 or episode_*.hdf5")
    parser.add_argument("--speed", type=float, default=1.0, help="Timestamp playback scale. 1 follows the recording.")
    parser.add_argument("--rate", type=float, default=0.0, help="If > 0, ignore file timestamps and play at this Hz.")
    parser.add_argument("--start-index", type=int, default=0)
    parser.add_argument("--max-steps", type=int, default=0, help="Stop after this many actions. 0 plays until the end.")
    parser.add_argument("--hold-seconds", type=float, default=1.0, help="Publish the current pose before replay.")
    parser.add_argument("--set-custom-input", action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument("--state-timeout", type=float, default=20.0)
    parser.add_argument("--max-angular-step", type=float, default=0.12, help="Per-message angular clamp in rad.")
    parser.add_argument("--max-lift-step", type=float, default=0.01, help="Per-message lift clamp in meters.")
    parser.add_argument("--max-gripper-step", type=float, default=0.2, help="Per-message gripper clamp in 0..1.")
    return parser.parse_args()


def _decode_attr(value: object) -> str:
    if isinstance(value, bytes):
        return value.decode("utf-8", errors="replace")
    return str(value)


def load_actions(path: str) -> tuple[np.ndarray, np.ndarray, str]:
    """Return actions [N, 21], timestamps in nanoseconds, and the file format name."""
    with h5py.File(path, "r") as episode:
        data_format = _decode_attr(episode.attrs.get("data_format", ""))
        if "actions" in episode and "values" in episode["actions"]:
            actions = np.asarray(episode["actions/values"], dtype=np.float64)
            timestamps = np.asarray(episode["actions/timestamp_ns"], dtype=np.int64)
            data_format = data_format or RAW_FORMAT
        elif "action" in episode:
            actions = np.asarray(episode["action"], dtype=np.float64)
            if "timestamps/action_ns" in episode:
                timestamps = np.asarray(episode["timestamps/action_ns"], dtype=np.int64)
            else:
                timestamps = np.arange(actions.shape[0], dtype=np.int64)
            data_format = data_format or TRAINING_FORMAT
        else:
            raise ValueError(
                f"{path} has neither actions/values nor action. "
                "Replay reads collector HDF5, not a LeRobot dataset."
            )

    if actions.ndim != 2 or actions.shape[1] != ACTION_DIM:
        raise ValueError(f"expected actions shape [N, {ACTION_DIM}], got {actions.shape}")
    if timestamps.shape != (actions.shape[0],):
        raise ValueError(f"timestamp length {timestamps.shape} does not match actions {actions.shape}")
    if actions.shape[0] == 0:
        raise ValueError("episode has no actions")
    if data_format not in (RAW_FORMAT, TRAINING_FORMAT, ""):
        raise ValueError(f"unsupported data_format {data_format!r}")
    return actions, timestamps, data_format


def clamp_toward(current: np.ndarray, target: np.ndarray, max_step: float) -> np.ndarray:
    delta = np.asarray(target, dtype=np.float64) - np.asarray(current, dtype=np.float64)
    return np.asarray(current, dtype=np.float64) + np.clip(delta, -max_step, max_step)


def clipped_gripper(feedback: Float32MultiArray | None) -> float:
    if feedback is None or len(feedback.data) == 0:
        return 0.0
    return float(np.clip(float(feedback.data[0]), 0.0, 1.0))


class ReplayClient(Node):
    def __init__(self, args: argparse.Namespace) -> None:
        super().__init__("replay_collected_hdf5")
        self.args = args
        self.joint_state: JointState | None = None
        self.left_gripper_feedback: Float32MultiArray | None = None
        self.right_gripper_feedback: Float32MultiArray | None = None
        self.last_arm_a: np.ndarray | None = None
        self.last_arm_b: np.ndarray | None = None
        self.last_body: np.ndarray | None = None
        self.last_head: np.ndarray | None = None
        self.last_lift: float | None = None
        self.last_left_gripper = 0.0
        self.last_right_gripper = 0.0

        self.create_subscription(JointState, "/tj/joint_states", self._joint_state_callback, qos_profile_sensor_data)
        self.create_subscription(
            Float32MultiArray, "/tj/info/gripper_feedback_L", self._left_gripper_callback, qos_profile_sensor_data
        )
        self.create_subscription(
            Float32MultiArray, "/tj/info/gripper_feedback_R", self._right_gripper_callback, qos_profile_sensor_data
        )
        self.arm_a_publisher = self.create_publisher(JointcmdArm, "/tj/control/user/joint_cmd_A", 10)
        self.arm_b_publisher = self.create_publisher(JointcmdArm, "/tj/control/user/joint_cmd_B", 10)
        self.body_publisher = self.create_publisher(JointcmdBody, "/tj/control/user/joint_cmd_body", 10)
        self.head_publisher = self.create_publisher(JointcmdHead, "/tj/control/user/joint_cmd_head", 10)
        self.left_gripper_publisher = self.create_publisher(Float32, "/tj/control/gripperValueL", 10)
        self.right_gripper_publisher = self.create_publisher(Float32, "/tj/control/gripperValueR", 10)
        self.set_input_client = self.create_client(Int, "/tj/control/set_input")

    def _joint_state_callback(self, message: JointState) -> None:
        self.joint_state = message

    def _left_gripper_callback(self, message: Float32MultiArray) -> None:
        self.left_gripper_feedback = message

    def _right_gripper_callback(self, message: Float32MultiArray) -> None:
        self.right_gripper_feedback = message

    def current_state21(self) -> np.ndarray:
        if self.joint_state is None or len(self.joint_state.position) < JOINT_COUNT:
            raise RuntimeError("/tj/joint_states is missing or shorter than 19 positions")
        positions = np.asarray(self.joint_state.position[:JOINT_COUNT], dtype=np.float64)
        state = np.zeros(ACTION_DIM, dtype=np.float64)
        state[0:7] = positions[LEFT_ARM]
        state[7] = clipped_gripper(self.left_gripper_feedback)
        state[8:15] = positions[RIGHT_ARM]
        state[15] = clipped_gripper(self.right_gripper_feedback)
        state[16] = positions[LIFT_INDEX]
        state[17] = positions[BODY][1]
        state[18] = positions[BODY][0]
        state[19] = positions[HEAD][0]
        state[20] = positions[HEAD][1]
        return state

    def wait_for_joints(self) -> bool:
        start = time.monotonic()
        while rclpy.ok() and time.monotonic() - start < self.args.state_timeout:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.joint_state is not None and len(self.joint_state.position) >= JOINT_COUNT:
                return True
        return False

    def set_input(self, mode: int, timeout: float = 5.0) -> bool:
        if not self.set_input_client.wait_for_service(timeout_sec=timeout):
            self.get_logger().error("/tj/control/set_input is unavailable")
            return False
        request = Int.Request()
        request.data = mode
        future = self.set_input_client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if not future.done() or future.exception() is not None:
            self.get_logger().error(f"set_input({mode}) failed or timed out")
            return False
        response = future.result()
        self.get_logger().info(
            f"set_input({mode}): success={response.success}, error_code={response.error_code}, message={response.message}"
        )
        return bool(response.success)

    def publish_action(self, action21: np.ndarray) -> None:
        if self.joint_state is None or len(self.joint_state.position) < JOINT_COUNT:
            raise RuntimeError("cannot publish action without /tj/joint_states")
        action = np.asarray(action21, dtype=np.float64).reshape(-1)
        if action.shape[0] < ACTION_DIM:
            raise ValueError(f"expected at least {ACTION_DIM} action values, got {action.shape}")
        current = np.asarray(self.joint_state.position[:JOINT_COUNT], dtype=np.float64)
        if self.last_arm_a is None:
            self.last_arm_a = current[LEFT_ARM].copy()
            self.last_arm_b = current[RIGHT_ARM].copy()
            self.last_body = np.asarray([current[BODY][1], current[BODY][0]], dtype=np.float64)
            self.last_head = current[HEAD].copy()
            self.last_lift = float(current[LIFT_INDEX])
            self.last_left_gripper = clipped_gripper(self.left_gripper_feedback)
            self.last_right_gripper = clipped_gripper(self.right_gripper_feedback)

        self.last_arm_a = clamp_toward(self.last_arm_a, action[0:7], self.args.max_angular_step)
        self.last_arm_b = clamp_toward(self.last_arm_b, action[8:15], self.args.max_angular_step)
        self.last_lift = float(
            clamp_toward(np.array([self.last_lift]), np.array([action[16]]), self.args.max_lift_step)[0]
        )
        self.last_body = clamp_toward(self.last_body, action[17:19], self.args.max_angular_step)
        self.last_head = clamp_toward(self.last_head, action[19:21], self.args.max_angular_step)
        self.last_left_gripper = float(
            clamp_toward(
                np.array([self.last_left_gripper]),
                np.array([float(np.clip(action[7], 0.0, 1.0))]),
                self.args.max_gripper_step,
            )[0]
        )
        self.last_right_gripper = float(
            clamp_toward(
                np.array([self.last_right_gripper]),
                np.array([float(np.clip(action[15], 0.0, 1.0))]),
                self.args.max_gripper_step,
            )[0]
        )

        stamp = self.get_clock().now().to_msg()
        arm_a = JointcmdArm()
        arm_a.header.stamp = stamp
        arm_a.positions = [float(value) for value in self.last_arm_a]
        self.arm_a_publisher.publish(arm_a)

        arm_b = JointcmdArm()
        arm_b.header.stamp = stamp
        arm_b.positions = [float(value) for value in self.last_arm_b]
        self.arm_b_publisher.publish(arm_b)

        body = JointcmdBody()
        body.header.stamp = stamp
        body.positions = [
            float(self.last_lift),
            float(self.last_body[1]),
            float(self.last_body[0]),
            0.0,
            0.0,
            0.0,
        ]
        self.body_publisher.publish(body)

        head = JointcmdHead()
        head.header.stamp = stamp
        head.positions = [float(self.last_head[0]), float(self.last_head[1]), 0.0]
        self.head_publisher.publish(head)

        left_gripper = Float32()
        left_gripper.data = self.last_left_gripper
        self.left_gripper_publisher.publish(left_gripper)
        right_gripper = Float32()
        right_gripper.data = self.last_right_gripper
        self.right_gripper_publisher.publish(right_gripper)


def wait_until(node: ReplayClient, deadline: float, halt: list[bool]) -> bool:
    """Spin until ``deadline``. Returns false when playback should stop."""
    while True:
        if halt[0] or not rclpy.ok():
            return False
        remaining = deadline - time.monotonic()
        if remaining <= 0.0:
            return True
        rclpy.spin_once(node, timeout_sec=0.0)
        time.sleep(min(0.02, remaining))


def playback_deadlines(timestamps_ns: np.ndarray, speed: float, rate: float) -> np.ndarray:
    if rate > 0.0:
        return np.arange(timestamps_ns.shape[0], dtype=np.float64) / rate
    if speed <= 0.0:
        raise ValueError("--speed must be positive")
    relative_s = (timestamps_ns - timestamps_ns[0]).astype(np.float64) / 1e9
    return relative_s / speed


def main() -> None:
    args = parse_args()
    if args.start_index < 0:
        raise ValueError("--start-index must be non-negative")
    actions, timestamps, data_format = load_actions(args.episode_path)
    if args.start_index >= actions.shape[0]:
        raise ValueError(f"--start-index {args.start_index} is past {actions.shape[0]} actions")
    stop = actions.shape[0] if args.max_steps <= 0 else min(actions.shape[0], args.start_index + args.max_steps)
    actions = actions[args.start_index:stop]
    timestamps = timestamps[args.start_index:stop]
    deadlines = playback_deadlines(timestamps, args.speed, args.rate)

    rclpy.init()
    node = ReplayClient(args)
    halt = [False]
    engaged = False

    def request_stop(_signum=None, _frame=None) -> None:
        halt[0] = True

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    try:
        node.get_logger().info(
            f"loaded {data_format or 'hdf5'} actions={actions.shape[0]} from {args.episode_path}"
        )
        if not node.wait_for_joints():
            raise RuntimeError("timed out waiting for /tj/joint_states")
        hold_started = time.monotonic()
        while time.monotonic() - hold_started < max(args.hold_seconds, 0.0):
            if not wait_until(node, time.monotonic() + 0.02, halt):
                return
            node.publish_action(node.current_state21())
        if args.set_custom_input and not node.set_input(3):
            raise RuntimeError("failed to switch /tj/control/set_input to Custom")
        engaged = bool(args.set_custom_input)

        started = time.monotonic()
        for index, action in enumerate(actions):
            deadline = started + float(deadlines[index])
            if not wait_until(node, deadline, halt):
                break
            node.publish_action(action)
            if index % 50 == 0:
                node.get_logger().info(f"replay {index + 1}/{actions.shape[0]}")
        else:
            node.get_logger().info("replay finished")
    finally:
        if engaged:
            try:
                node.set_input(0)
            except Exception:
                node.get_logger().error("failed to switch /tj/control/set_input back to 0")
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
