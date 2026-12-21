"""Publish one 30 Hz keyframe as interpolated commands at the control rate."""

from __future__ import annotations

import numpy as np


def publish_keyframe(node, wait_until, halt, start_action, target, t_start, t_end, control_rate) -> bool:
    """Interpolate from ``start_action`` to ``target`` and publish at ``control_rate``.

    ``--max-*-step`` stays the limit for one keyframe interval. Each control tick uses
    that limit divided by the number of ticks in the interval, so the speed limit per
    second stays the same as the old one-publish-per-frame loop.
    """
    start_action = np.asarray(start_action, dtype=np.float64)
    target = np.asarray(target, dtype=np.float64)
    duration = t_end - t_start
    if duration <= 1e-6:
        if not wait_until(node, t_end, halt):
            return False
        node.publish_action(target)
        return True

    steps = max(1, int(round(duration * control_rate)))
    saved = (node.args.max_angular_step, node.args.max_lift_step, node.args.max_gripper_step)
    node.args.max_angular_step = saved[0] / steps
    node.args.max_lift_step = saved[1] / steps
    node.args.max_gripper_step = saved[2] / steps
    try:
        for k in range(1, steps + 1):
            alpha = k / steps
            if not wait_until(node, t_start + duration * alpha, halt):
                return False
            node.publish_action(start_action + alpha * (target - start_action))
        return True
    finally:
        node.args.max_angular_step, node.args.max_lift_step, node.args.max_gripper_step = saved
