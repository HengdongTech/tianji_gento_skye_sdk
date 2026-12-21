#!/usr/bin/env python3
"""Scheme 6 Orin replay. Offline by default; only --execute imports ROS or publishes."""

from __future__ import annotations

import argparse
from collections import deque
import multiprocessing as mp
from pathlib import Path
import queue
import signal
import time
import traceback

import h5py
import numpy as np
from replay_tcp_ik_realtime import ARM_INI
from replay_tcp_ik_realtime import SDK_DIR
from wholebody_ik_v6 import DT
from wholebody_ik_v6 import arm_angles
from wholebody_ik_v6 import limits
from wholebody_ik_v6 import segments

JOINT_NAMES = [f"Joint{i}_{side}" for side in "LR" for i in range(1, 8)] + [
    "waist_joint_1",
    "waist_joint_2",
    "waist_joint_3",
    "Head_J1_Joint",
    "Head_J2_Joint",
]
GRIP = [7, 15]
PASSTHROUGH = [*GRIP, 19, 20]  # Both grippers and head belong to the same source frame as IK.


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--episode-path", required=True)
    parser.add_argument("--sdk-dir", default=SDK_DIR)
    parser.add_argument("--arm-ini", default=ARM_INI)
    parser.add_argument("--speed", type=float, default=0.5, help="requested speed ceiling in (0, 1]")
    parser.add_argument("--max-steps", type=int, default=0)
    parser.add_argument("--min-flange-gap-mm", type=float, help="minimum distance between flange origins")
    parser.add_argument("--min-flange-z-mm", type=float, help="minimum world-frame flange height")
    parser.add_argument("--log", type=Path, help="new NPZ file; existing logs are not overwritten")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--dry-run", action="store_true", help="default; validate all samples without waiting")
    mode.add_argument("--realtime", action="store_true", help="wall-clock dry run, no ROS")
    mode.add_argument("--execute", action="store_true", help="LIVE robot, requires --log")
    parser.set_defaults(
        j6_limit_deg=58,
        margin_deg=1.5,
        step_limit_deg=6,
        lift_mm=[430, 665],
        pitch_deg=[-50, 0],
        yaw_deg=[-24, 24],
        # ReplayClient's last-resort clamps are outside the planner's per-tick bounds.
        max_angular_step=0.01,
        max_lift_step=0.0005,
        max_gripper_step=0.04,
    )
    args = parser.parse_args()
    if not 0 < args.speed <= 1 or args.max_steps < 0:
        parser.error("invalid speed or frame count")
    for bound in (args.min_flange_gap_mm, args.min_flange_z_mm):
        if bound is not None and not np.isfinite(bound):
            parser.error("invalid flange guard")
    if args.min_flange_gap_mm is not None and args.min_flange_gap_mm <= 0:
        parser.error("minimum flange distance must be positive")
    if args.execute and not args.log:
        parser.error("--execute requires --log")
    if args.log and (args.log.exists() or not args.log.parent.is_dir() or args.log.suffix != ".npz"):
        parser.error("--log must be a new .npz path in an existing directory")
    return args


def load_episode(args):
    # The v5 loader imports ROS at module scope; keep dry runs independent of ROS.
    with h5py.File(args.episode_path, "r") as f:
        fmt = f.attrs.get("data_format", "")
        if isinstance(fmt, bytes):
            fmt = fmt.decode()
        if fmt not in ("openpi_gento_hdf5_v2", "openpi_gento_raw_hdf5_v2", ""):
            raise ValueError(f"unknown episode format: {fmt}")
        keys = ("actions/values", "actions/timestamp_ns") if "actions" in f else ("action", "timestamps/action_ns")
        stop = args.max_steps or None
        actions = np.asarray(f[keys[0]][:stop], dtype=float)
        stamps = np.asarray(f[keys[1]][:stop], dtype=np.int64)
    if not len(actions) or actions.shape != (len(actions), 21) or not np.isfinite(actions).all():
        raise ValueError("expected nonempty finite N x 21 episode")
    if stamps.shape != (len(actions),) or np.any(np.diff(stamps) <= 0):
        raise ValueError("invalid episode timestamps")
    if np.any((actions[:, GRIP] < 0) | (actions[:, GRIP] > 1)):
        raise ValueError("invalid gripper commands")
    if np.any(np.abs(np.degrees(actions[:, 19:])) > [30, 20]):
        raise ValueError("head outside replay envelope")
    deadlines = (stamps - stamps[0]) * 1e-9 / args.speed
    if np.any(np.diff(deadlines) > 2):
        raise ValueError("episode gap exceeds 2 s")
    return actions, deadlines


def produce(args, start, actions, deadlines, output, error):
    # The SDK torso iteration has no upper bound. Isolate the whole SDK in a
    # disposable process, not in the ROS publisher or a fork of the ROS runtime.
    try:
        for item in segments(args, start, actions, deadlines):
            output.put(item)
    except Exception:
        error.send(traceback.format_exc())


class Clock:
    def __init__(self):
        self.last = self.deadline = time.monotonic()

    def wait(self):
        self.deadline += DT
        # Never burst through overdue samples. Shift the entire motion instead.
        due = max(self.deadline, self.last + 0.8 * DT)
        time.sleep(max(0.0, due - time.monotonic()))
        now = time.monotonic()
        if now - self.last > 0.020:
            raise RuntimeError("publisher stalled for over 20 ms")
        if now - self.deadline >= DT:
            self.deadline = now
        self.last = now


def check_tracking(state, command, *, start=False):
    threshold = np.full(21, np.radians(5 if start else 10))
    threshold[16] = 0.01 if start else 0.02
    # Object contact can prevent closure; do not require a closed gripper to
    # reach the abstract command. Still require fresh feedback on both sides.
    threshold[GRIP] = 0.1 if start else 1
    if not np.isfinite([state, command]).all() or np.any(abs(state - command) > threshold):
        raise RuntimeError("invalid feedback or excessive following error")


def live_client(args):
    import rclpy  # noqa: PLC0415 - offline operation must not depend on ROS
    from replay_collected_hdf5 import ReplayClient  # noqa: PLC0415

    class Client(ReplayClient):
        def __init__(self):
            super().__init__(args)
            self.grip_time = np.full(2, -np.inf)

        def _left_gripper_callback(self, msg):
            super()._left_gripper_callback(msg)
            self.grip_time[0] = time.monotonic()

        def _right_gripper_callback(self, msg):
            super()._right_gripper_callback(msg)
            self.grip_time[1] = time.monotonic()

        def feedback(self, *, wait=False):
            until = time.monotonic() + (5 if wait else 0)
            while True:
                for _ in range(5):
                    rclpy.spin_once(self, timeout_sec=0.0)
                msg = self.joint_state
                if msg is not None:
                    stamp = msg.header.stamp
                    age = (self.get_clock().now().nanoseconds - stamp.sec * 10**9 - stamp.nanosec) * 1e-9
                    if -0.01 <= age <= 0.1 and time.monotonic() - self.grip_time.min() <= 0.5:
                        break
                if time.monotonic() >= until:
                    raise RuntimeError("missing/stale joint or gripper feedback")
                time.sleep(DT)
            if list(msg.name) != JOINT_NAMES or len(msg.position) != 19:
                raise RuntimeError("unexpected /tj/joint_states layout")
            for grip in (self.left_gripper_feedback, self.right_gripper_feedback):
                if not len(grip.data) or not 0 <= grip.data[0] <= 1:
                    raise RuntimeError("invalid gripper feedback")
            state = self.current_state21()
            if not np.isfinite(state).all():
                raise RuntimeError("non-finite feedback")
            return state

        def send(self, cmd):
            self.publish_action(cmd)
            actual = np.r_[
                self.last_arm_a,
                self.last_left_gripper,
                self.last_arm_b,
                self.last_right_gripper,
                self.last_lift,
                self.last_body,
                self.last_head,
            ]
            if not np.isfinite(actual).all() or np.max(abs(actual - cmd)) > 1e-9:
                raise RuntimeError("unexpected downstream clamping")
            return actual

    return Client()


def replay(args, actions, deadlines, node, log):
    start = actions[0].copy() if node is None else node.feedback(wait=True)
    check_tracking(start, actions[0], start=True)
    log["initial"] = start
    vel, acc = limits(args.arm_ini)
    ctx = mp.get_context("spawn")
    output = ctx.Queue(maxsize=4)
    error, sender = ctx.Pipe(duplex=False)
    worker = ctx.Process(target=produce, args=(args, start, actions, deadlines, output, sender), daemon=True)
    worker.start()
    timed = args.realtime or node is not None
    armed = False

    def check_worker():
        if error.poll():
            raise RuntimeError(error.recv())
        if worker.exitcode not in (None, 0):
            raise RuntimeError(f"planner process crashed: {worker.exitcode}")

    def receive(timeout):
        try:
            return output.get(timeout=timeout)
        except queue.Empty as exc:
            check_worker()
            raise RuntimeError("planner timeout or buffer underrun; motion aborted") from exc

    try:
        pending = deque(receive(10) for _ in range(min(3, len(actions))))
        check_worker()
        if node is not None:
            # Revalidate after the SDK startup and first-frame scan.
            def verify_start(*, wait=False):
                state = node.feedback(wait=wait)
                check_tracking(state, start, start=True)
                if np.max(abs(state - start) / (vel * DT)) > 1:
                    raise RuntimeError("start moved during initialization")

            for tick in range(50):
                verify_start(wait=tick == 0)
                node.send(start)
                time.sleep(DT)
            check_worker()
            armed = True  # Also request rollback on an ambiguous service timeout.
            if not node.set_input(3):
                raise RuntimeError("failed to select Custom input")
            verify_start()

        clock = Clock()
        origin = clock.last
        last, last_v = start, np.zeros(21)
        for i in range(len(actions)):
            check_worker()
            idx, path, metrics = pending.popleft() if pending else receive(0 if timed else 5)
            if idx != i:
                raise RuntimeError("out-of-order plan")
            # Validate the entire segment's synchronization point before its first tick.
            if not len(path) or not np.array_equal(path[-1][PASSTHROUGH], actions[i, PASSTHROUGH]):
                raise RuntimeError(f"head or gripper out of sync at frame {i}")
            for cmd in path:
                check_worker()
                v = (cmd - last) / DT
                if (
                    not np.isfinite(cmd).all()
                    or np.any(abs(v) > vel + 1e-8)
                    or np.any(abs(v - last_v) > acc * DT + 1e-8)
                ):
                    raise RuntimeError(f"motion bound violated at frame {i}")
                if node is not None:
                    state = node.feedback()
                    check_tracking(state, last)
                    stamp = node.joint_state.header.stamp
                if timed:
                    clock.wait()
                if node is not None:
                    last = node.send(cmd)
                    log["feedback"].append(state)
                    log["feedback_stamp_ns"].append(stamp.sec * 10**9 + stamp.nanosec)
                else:
                    last = cmd
                last_v = v
                log["sent"].append(last)
                log["t"].append(time.monotonic() - origin if timed else len(log["sent"]) * DT)
            log["end_index"].append(len(log["sent"]) - 1)
            log["metrics"].append(metrics)
            log["keyframes"].append(path[-1])
        if node is not None:
            for _ in range(50):
                clock.wait()
                state = node.feedback()
                check_tracking(state, last)
                node.send(last)
            if abs(state[16] - last[16]) > 0.005 or np.any(
                np.abs(np.delete(state - last, [7, 15, 16])) > np.radians(3)
            ):
                raise RuntimeError("final pose not settled")
    finally:
        try:
            if armed and not node.set_input(0):
                raise RuntimeError("FAILED to restore input 0; verify controller immediately")
        finally:
            if worker.is_alive():
                worker.terminate()
            worker.join(timeout=1)
            if worker.is_alive():
                worker.kill()
                worker.join(timeout=1)
            output.close()
            error.close()
            sender.close()


def main():
    args = parse_args()
    actions, deadlines = load_episode(args)
    log = {k: [] for k in ("sent", "t", "feedback", "feedback_stamp_ns", "end_index", "metrics", "keyframes")}
    log.update(execute=args.execute, source=actions, deadlines=deadlines, tick_s=DT, completed=False)
    node = None
    if args.execute:
        import rclpy  # noqa: PLC0415
        from rclpy.signals import SignalHandlerOptions  # noqa: PLC0415

        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        node = live_client(args)

        def stop(_signal, _frame):
            raise KeyboardInterrupt

        signal.signal(signal.SIGTERM, stop)
    try:
        replay(args, actions, deadlines, node, log)
        log["completed"] = True
    finally:
        if node is not None:
            node.destroy_node()
            rclpy.shutdown()
        if args.log:
            with args.log.open("xb") as f:
                np.savez_compressed(f, **log)
    metrics = np.asarray(log["metrics"])
    q = np.stack([arm_angles(x) for x in [log["initial"], *log["keyframes"]]])
    step = abs(np.diff(q, axis=0)).max(axis=(0, 2))
    print(
        f"{len(actions)} frames, {len(log['sent'])} ticks, nominal {len(log['sent']) * DT:.3f} s, "
        f"max arm step L/R {step[0]:.3f}/{step[1]:.3f} deg"
    )
    print(
        f"IK p95 {np.percentile(metrics[:, 0], 95):.2f} ms, max FK residual "
        f"{metrics[:, 1].max():.6f} mm / {metrics[:, 2].max():.6f} deg"
    )
    if (args.realtime or args.execute) and len(log["t"]) > 1:
        dt = np.diff(log["t"]) * 1000
        print(
            f"elapsed {log['t'][-1]:.3f} s, tick ms min/p99/max {dt.min():.2f}/"
            f"{np.percentile(dt, 99):.2f}/{dt.max():.2f}"
        )


if __name__ == "__main__":
    main()
