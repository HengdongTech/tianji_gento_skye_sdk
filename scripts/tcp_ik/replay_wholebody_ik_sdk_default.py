#!/usr/bin/env python3
"""Real-time whole-body IK using only the Gento SDK default calls.

Per frame, matching the SDK example ``example_kine_BasicKinematics_withGentoSkyeBody.py``:

1. ``skye_body_inverse_kinematics_with_ref`` from the two hand positions.
2. ``skye_body_forward_kinematics`` to get the two arm bases.
3. Transform each hand target into its arm base.
4. ``inverse_kinematics`` with ``ZSPType = 0`` and the previous frame as reference.

The SDK has no head kinematics. Head and gripper are copied from the recording.
Hand targets are world-frame flange poses from forward kinematics of the recorded
body and arm joints. The SDK body loop has no iteration cap, so body IK runs in a
worker process with a timeout.

``--dry-run`` solves at the playback rate without ROS.
"""

from __future__ import annotations

import argparse
import configparser
import multiprocessing as mp
import signal
import sys
import time
from pathlib import Path

import numpy as np

SDK_DIR = "/home/nvidia/Desktop/1.0.7.1/00040701/00040701"
ARM_INI = "/home/nvidia/Desktop/1.0.7.1/00040701/cfg_default/GentoSkye-V3.0_M6SC-696-V4.0.ini"
ARM_SLICES = (slice(0, 7), slice(8, 15))


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--episode-path", required=True)
    parser.add_argument("--sdk-dir", default=SDK_DIR)
    parser.add_argument("--arm-ini", default=ARM_INI)
    parser.add_argument("--sdk-k-body", type=float, nargs=3, default=[10.0, 10.0, 10.0],
                        help="SDK example uses 10")
    parser.add_argument("--sdk-timeout-ms", type=float, default=20.0)
    parser.add_argument("--start-tolerance-deg", type=float, default=5.0)
    parser.add_argument("--start-tolerance-lift-mm", type=float, default=20.0)
    parser.add_argument("--dry-run", action="store_true")
    parser.add_argument("--log", default="")
    parser.add_argument("--speed", type=float, default=1.0)
    parser.add_argument("--rate", type=float, default=0.0)
    parser.add_argument("--control-rate", type=float, default=200.0,
                        help="interpolated command publish rate in Hz")
    parser.add_argument("--start-index", type=int, default=0)
    parser.add_argument("--max-steps", type=int, default=0)
    parser.add_argument("--hold-seconds", type=float, default=1.0)
    parser.add_argument("--set-custom-input", action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument("--state-timeout", type=float, default=20.0)
    parser.add_argument("--max-angular-step", type=float, default=0.12)
    parser.add_argument("--max-lift-step", type=float, default=0.01)
    parser.add_argument("--max-gripper-step", type=float, default=0.2)
    return parser.parse_args()


def action_to_body(a: np.ndarray) -> np.ndarray:
    return np.stack([a[..., 16] * 1000.0, np.degrees(a[..., 18]), np.degrees(a[..., 17])], axis=-1)


def body_into_action(action: np.ndarray, body: np.ndarray) -> None:
    action[16] = body[0] / 1000.0
    action[18] = np.radians(body[1])
    action[17] = np.radians(body[2])


class SdkKin:
    def __init__(self, args: argparse.Namespace) -> None:
        sys.path.insert(0, args.sdk_dir)
        from PYTHON_SDK.GentoRobot import FX_InvKineSolverParams, GentoRobot

        self.Params = FX_InvKineSolverParams
        cfg = configparser.ConfigParser(interpolation=None)
        if not cfg.read(args.arm_ini, encoding="utf-8-sig"):
            raise FileNotFoundError(args.arm_ini)
        self.robot = GentoRobot()
        self.robot.kine_log_level(0)
        for arm in range(2):
            def row(section, keys):
                return [cfg.getfloat(f"R.A{arm}.{section}", k) for k in keys]

            dh = [row(s, ["Alpha", "A", "D", "Theta"]) for s in [*(f"L{j}.DH" for j in range(7)), "FLANGE"]]
            pnva = [row(f"L{j}.BASIC", ["LimitPos", "LimitNeg", "VelMax", "AccMax"]) for j in range(7)] + [[0] * 4]
            bd = [row("CTRL", [f"BD67{q}{j}" for j in range(3)]) for q in ("PP", "NP", "NN", "PN")]
            ret = self.robot.init_single_arm_manual(
                arm, cfg.getint(f"R.A{arm}.BASIC", "Type"), dh, pnva, bd,
                [0] * 3, [0] * 7, [[0] * 3] * 7, [[0] * 6] * 7)
            if ret != 0:
                raise RuntimeError(f"init_single_arm_manual({arm}) returned {ret}")

    def fk(self, arm: int, q_deg: np.ndarray) -> np.ndarray:
        T = self.robot.forward_kinematics(arm, [float(x) for x in q_deg])
        if isinstance(T, int):
            raise RuntimeError(f"FK failed arm {arm} code {T}")
        return np.asarray(T, dtype=np.float64)

    def bases(self, body: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        out = self.robot.skye_body_forward_kinematics([float(x) for x in body])
        if isinstance(out, int):
            raise RuntimeError(f"body FK failed {out}")
        return np.asarray(out[0]), np.asarray(out[1])

    def hands(self, body: np.ndarray, qL: np.ndarray, qR: np.ndarray) -> list[np.ndarray]:
        B = self.bases(body)
        return [B[0] @ self.fk(0, qL), B[1] @ self.fk(1, qR)]

    def arm_ik(self, arm: int, T_arm: np.ndarray, ref: np.ndarray) -> tuple[np.ndarray | None, int]:
        p = self.Params()
        p.m_Input_IK_TargetTCP[:] = [float(x) for x in T_arm.ravel()]
        p.m_Input_IK_RefJoint[:] = [float(x) for x in ref]
        p.m_Input_IK_ZSPType = 0
        out = self.robot.inverse_kinematics(arm, p)
        if isinstance(out, int):
            return None, int(out)
        return np.array(out.m_Output_RetJoint[:7], dtype=np.float64), 0


def _sdk_worker(args, conn) -> None:
    sys.path.insert(0, args.sdk_dir)
    from PYTHON_SDK.GentoRobot import GentoRobot

    robot = GentoRobot()
    robot.kine_log_level(0)
    while True:
        msg = conn.recv()
        if msg[0] == "cond":
            robot.set_skye_body_condition(*msg[1])
            conn.send(None)
        elif msg[0] == "ik":
            out = robot.skye_body_inverse_kinematics_with_ref(*msg[1])
            conn.send(None if isinstance(out, int) else list(out))
        else:
            return


class SdkBodyIK:
    def __init__(self, args: argparse.Namespace) -> None:
        self.args = args
        self.ctx = mp.get_context("fork")
        self.cond = None
        self.timeouts = 0
        self._start()

    def _start(self) -> None:
        self.conn, child = self.ctx.Pipe()
        self.proc = self.ctx.Process(target=_sdk_worker, args=(self.args, child), daemon=True)
        self.proc.start()
        if self.cond is not None:
            self.conn.send(("cond", self.cond))
            self.conn.recv()

    def set_condition(self, std_body, k_body, len_l, len_r) -> None:
        self.cond = ([float(x) for x in std_body], [float(x) for x in k_body], float(len_l), 1.0, float(len_r), 1.0)
        self.conn.send(("cond", self.cond))
        self.conn.recv()

    def solve(self, ref: np.ndarray, pos_l: np.ndarray, pos_r: np.ndarray) -> np.ndarray | None:
        self.conn.send(("ik", ([float(x) for x in ref], [float(x) for x in pos_l], [float(x) for x in pos_r])))
        if self.conn.poll(self.args.sdk_timeout_ms / 1000.0):
            out = self.conn.recv()
            return None if out is None else np.asarray(out, dtype=float)
        self.timeouts += 1
        self.proc.kill()
        self.proc.join()
        self._start()
        return None

    def close(self) -> None:
        try:
            self.conn.send(("quit",))
        except Exception:
            pass
        self.proc.kill()


def main() -> None:
    args = parse_args()
    from replay_collected_hdf5 import load_actions, playback_deadlines

    actions, timestamps, _ = load_actions(args.episode_path)
    stop = actions.shape[0] if args.max_steps <= 0 else min(actions.shape[0], args.start_index + args.max_steps)
    actions = actions[args.start_index:stop]
    deadlines = playback_deadlines(timestamps[args.start_index:stop], args.speed, args.rate)
    n = len(actions)
    rec_body = action_to_body(actions)
    rec_q = [np.degrees(actions[:, sl]) for sl in ARM_SLICES]

    body_ik = SdkBodyIK(args)
    kin = SdkKin(args)

    node = None
    if not args.dry_run:
        import rclpy
        from replay_collected_hdf5 import ReplayClient

        rclpy.init()
        node = ReplayClient(args)
        if not node.wait_for_joints():
            raise RuntimeError("timed out waiting for /tj/joint_states")
        current = node.current_state21()
        body = action_to_body(current)
        q_prev = [np.degrees(current[sl]) for sl in ARM_SLICES]
    else:
        body = rec_body[0].copy()
        q_prev = [rec_q[0][0].copy(), rec_q[1][0].copy()]

    body_dev = np.abs(body - rec_body[0])
    print(f"start body now {np.round(body, 2)} recorded {np.round(rec_body[0], 2)}")
    if node is not None and (body_dev[0] > args.start_tolerance_lift_mm or body_dev[1:].max() > args.start_tolerance_deg):
        raise SystemExit("robot body is not at the start pose; move it there first")

    targets0 = kin.hands(rec_body[0], rec_q[0][0], rec_q[1][0])
    B0 = kin.bases(body)
    for arm in range(2):
        T_arm = np.linalg.inv(B0[arm]) @ targets0[arm]
        q, code = kin.arm_ik(arm, T_arm, q_prev[arm])
        if q is None:
            raise SystemExit(f"arm {arm}: SDK IK failed at the first frame, code {code}")
        dev = float(np.abs(q - q_prev[arm]).max())
        print(f"arm {arm}: first-frame SDK IK is {dev:.2f} deg from the {'robot' if node else 'recording'}")
        if node is not None and dev > args.start_tolerance_deg:
            raise SystemExit("robot arms are not at the start pose; move it there first")
        q_prev[arm] = q

    shoulder = [B0[a][:3, 3] + 174.5 * B0[a][:3, 2] for a in range(2)]
    lens = [float(np.linalg.norm(targets0[a][:3, 3] - shoulder[a])) for a in range(2)]
    body_ik.set_condition(body, args.sdk_k_body, lens[0], lens[1])

    log_body = np.zeros((n, 3))
    log_q = np.zeros((n, 2, 7))
    log_ms = np.zeros(n)
    log_fail = np.zeros((n, 2), dtype=np.int32)
    log_pos = np.zeros(n)
    log_rot = np.zeros(n)

    halt = [False]

    def request_stop(_signum=None, _frame=None) -> None:
        halt[0] = True

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    engaged = False
    done = 0
    try:
        if node is not None:
            from replay_collected_hdf5 import wait_until

            hold_started = time.monotonic()
            hold_dt = 1.0 / args.control_rate
            while time.monotonic() - hold_started < max(args.hold_seconds, 0.0):
                if not wait_until(node, time.monotonic() + hold_dt, halt):
                    return
                node.publish_action(node.current_state21())
            if args.set_custom_input and not node.set_input(3):
                raise RuntimeError("failed to switch /tj/control/set_input to Custom")
            engaged = bool(args.set_custom_input)

        started = time.monotonic()
        last_cmd = node.current_state21() if node is not None else None
        prev_deadline = 0.0
        print(f"IK at keyframes, commands at {args.control_rate:.0f} Hz")
        for i in range(n):
            if halt[0]:
                break
            t0 = time.perf_counter()
            targets = kin.hands(rec_body[i], rec_q[0][i], rec_q[1][i])
            solved_body = body_ik.solve(body, targets[0][:3, 3], targets[1][:3, 3])
            if solved_body is not None:
                body = solved_body
            B = kin.bases(body)
            for arm in range(2):
                T_arm = np.linalg.inv(B[arm]) @ targets[arm]
                q, code = kin.arm_ik(arm, T_arm, q_prev[arm])
                if q is None:
                    log_fail[i, arm] = code if code != 0 else -1
                else:
                    q_prev[arm] = q
            log_ms[i] = (time.perf_counter() - t0) * 1e3
            cur = kin.hands(body, q_prev[0], q_prev[1])
            log_pos[i] = max(np.linalg.norm(cur[a][:3, 3] - targets[a][:3, 3]) for a in range(2))
            log_rot[i] = max(np.degrees(np.arccos(np.clip(
                (np.trace(cur[a][:3, :3].T @ targets[a][:3, :3]) - 1) / 2, -1, 1))) for a in range(2))
            log_body[i] = body
            log_q[i] = np.stack(q_prev)

            action = actions[i].copy()
            action[0:7] = np.radians(q_prev[0])
            action[8:15] = np.radians(q_prev[1])
            body_into_action(action, body)
            deadline = started + float(deadlines[i])
            if node is not None:
                from replay_interp_200hz import publish_keyframe

                if not publish_keyframe(node, wait_until, halt, last_cmd, action,
                                        started + prev_deadline, deadline, args.control_rate):
                    break
                last_cmd = action
                prev_deadline = float(deadlines[i])
            else:
                time.sleep(max(0.0, deadline - time.monotonic()))
            done = i + 1
            if i % 50 == 0:
                print(f"frame {i + 1}/{n}: IK {log_ms[i]:.2f} ms, body {np.round(body, 1)}, "
                      f"hand err {log_pos[i]:.2f} mm", flush=True)
    finally:
        if node is not None:
            if engaged:
                try:
                    node.set_input(0)
                except Exception:
                    node.get_logger().error("failed to switch /tj/control/set_input back to 0")
            node.destroy_node()
            import rclpy

            rclpy.shutdown()
        body_ik.close()

        suffix = f"_sdkdefault_{'dryrun' if args.dry_run else 'live'}.npz"
        log_path = Path(args.log) if args.log else Path(args.episode_path).with_name(Path(args.episode_path).stem + suffix)
        np.savez(log_path, body=log_body[:done], q=log_q[:done], ik_ms=log_ms[:done], fail=log_fail[:done],
                 pos_err=log_pos[:done], rot_err=log_rot[:done], recorded_body=rec_body[:done],
                 recorded_q=np.stack([rec_q[0][:done], rec_q[1][:done]], 1))
        if done:
            d = slice(0, done)
            step = np.abs(np.diff(log_q[d], axis=0)).max(axis=(0, 2)) if done > 1 else np.zeros(2)
            bdev = np.abs(log_body[d] - rec_body[d]).max(0)
            print(f"frames {done}/{n}; IK per frame mean {log_ms[d].mean():.2f} ms, max {log_ms[d].max():.2f} ms; "
                  f"SDK timeouts {body_ik.timeouts}")
            print(f"arm IK fail L {int((log_fail[d, 0] != 0).sum())} R {int((log_fail[d, 1] != 0).sum())}; "
                  f"hand error max {log_pos[d].max():.2f} mm / {log_rot[d].max():.2f} deg; "
                  f"arm max step L {step[0]:.2f} R {step[1]:.2f} deg")
            print(f"body max dev from recording {np.round(bdev, 1)}; "
                  f"body range lift {log_body[d, 0].min():.0f}..{log_body[d, 0].max():.0f} "
                  f"pitch {log_body[d, 1].min():.1f}..{log_body[d, 1].max():.1f} "
                  f"yaw {log_body[d, 2].min():.1f}..{log_body[d, 2].max():.1f}")
        print(f"log: {log_path}")


if __name__ == "__main__":
    main()
