#!/usr/bin/env python3
"""Compare the robot's current joints with the first action of a replay file. Subscribes only."""

from __future__ import annotations

import argparse
import time

import h5py
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState

ACTION_DIM = 21
JOINT_COUNT = 19
LEFT_ARM = slice(0, 7)
RIGHT_ARM = slice(7, 14)
LIFT_INDEX = 14
BODY = slice(15, 17)
HEAD = slice(17, 19)
NAMES = [f"L{j}" for j in range(1, 8)] + [f"R{j}" for j in range(1, 8)] + [
    "lift", "waist_17", "waist_18", "head_19", "head_20"
]


def load_actions(path: str) -> np.ndarray:
    with h5py.File(path, "r") as episode:
        if "actions" in episode and "values" in episode["actions"]:
            actions = np.asarray(episode["actions/values"], dtype=np.float64)
        elif "action" in episode:
            actions = np.asarray(episode["action"], dtype=np.float64)
        else:
            raise ValueError(f"{path} has neither actions/values nor action")
    if actions.ndim != 2 or actions.shape[1] != ACTION_DIM:
        raise ValueError(f"expected actions shape [N, {ACTION_DIM}], got {actions.shape}")
    return actions


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--episode-path", required=True)
    parser.add_argument("--start-index", type=int, default=0)
    parser.add_argument("--timeout", type=float, default=10.0)
    args = parser.parse_args()
    actions = load_actions(args.episode_path)
    target = actions[args.start_index]

    rclpy.init()
    node = Node("check_replay_start")
    box: list[JointState] = []
    node.create_subscription(JointState, "/tj/joint_states", box.append, qos_profile_sensor_data)
    start = time.monotonic()
    while not box and time.monotonic() - start < args.timeout:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.shutdown()
    if not box or len(box[-1].position) < JOINT_COUNT:
        raise SystemExit("no /tj/joint_states received")

    p = np.asarray(box[-1].position[:JOINT_COUNT], dtype=np.float64)
    current = np.concatenate([p[LEFT_ARM], p[RIGHT_ARM], [p[LIFT_INDEX], p[BODY][1], p[BODY][0]], p[HEAD]])
    goal = np.concatenate([target[0:7], target[8:15], target[16:21]])
    diff = goal - current
    for name, c, g, d in zip(NAMES, current, goal, diff):
        unit = "m" if name == "lift" else "deg"
        scale = 1.0 if name == "lift" else 57.29578
        flag = "  <-- far" if (abs(d) > 0.02 if name == "lift" else abs(d) * scale > 5.0) else ""
        print(f"{name:9s} now {c * scale:9.3f} first {g * scale:9.3f} diff {d * scale:8.3f} {unit}{flag}")
    arm_deg = np.degrees(np.abs(diff[:14])).max()
    print(f"max arm diff {arm_deg:.2f} deg, lift diff {abs(diff[14]) * 1000:.1f} mm")
    print("OK to start" if arm_deg <= 5.0 and abs(diff[14]) <= 0.02 else "Move the robot to the start pose first")


if __name__ == "__main__":
    main()
