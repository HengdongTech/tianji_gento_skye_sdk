#!/usr/bin/env python3
"""Replay a collected Gento episode by solving arm TCP IK on the robot computer in real time.

Each frame, the flange pose of each arm comes from forward kinematics of the recorded joints
(standing in for a TCP command), and the 7 joint angles are solved online with the Gento SDK
analytic IK. The elbow-plane angle is tracked from frame to frame: the solver first tries the
previous angle, then nearby angles, and keeps the legal solution with the smallest joint step.
Gripper, lift, waist and head are taken from the recording. Commands go out through
``replay_collected_hdf5.ReplayClient``, so the same per-message clamps and Custom input apply.

The SDK is initialised from the arm ini file only; it does not link to the controller.
``--dry-run`` solves at the playback rate without ROS and only writes the log.
"""

from __future__ import annotations

import argparse
import configparser
import signal
import sys
import time
from pathlib import Path

import numpy as np

SDK_DIR = "/home/nvidia/Desktop/1.0.7.1/00040701/00040701"
ARM_INI = "/home/nvidia/Desktop/1.0.7.1/00040701/cfg_default/GentoSkye-V3.0_M6SC-696-V4.0.ini"
SHOULDER = np.array([0.0, 0.0, 174.5])
WRIST_TO_FLANGE_MM = 95.0
PHI_OFFSETS_DEG = [0, -5, 5, -10, 10, -15, 15, -20, 20, -30, 30, -45, 45, -60, 60, -90, 90, -120, 120, -150, 150, 180]
PHI_OFFSETS_PREF_DEG = [0, -5, 5, -10, 10, -20, 20, -40, 40, -80, 80]
ARM_SLICES = (slice(0, 7), slice(8, 15))


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--episode-path", required=True, help="episode_*.hdf5 or raw_episode_*.hdf5")
    parser.add_argument("--sdk-dir", default=SDK_DIR)
    parser.add_argument("--arm-ini", default=ARM_INI)
    parser.add_argument("--j6-limit-deg", type=float, default=58.0, help="robot.ini on this robot uses 58")
    parser.add_argument("--margin-deg", type=float, default=1.5)
    parser.add_argument("--step-limit-deg", type=float, default=6.0, help="largest joint change per frame")
    parser.add_argument("--dev-weight", type=float, default=0.0,
                        help="pull toward the recorded joints; 0 uses only the TCP, as for UMI input")
    parser.add_argument("--start-tolerance-deg", type=float, default=5.0)
    parser.add_argument("--dry-run", action="store_true", help="solve in real time without ROS")
    parser.add_argument("--log", default="", help="npz log path; default next to the episode")
    parser.add_argument("--speed", type=float, default=1.0)
    parser.add_argument("--rate", type=float, default=0.0)
    parser.add_argument("--start-index", type=int, default=0)
    parser.add_argument("--max-steps", type=int, default=0)
    parser.add_argument("--hold-seconds", type=float, default=1.0)
    parser.add_argument("--set-custom-input", action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument("--state-timeout", type=float, default=20.0)
    parser.add_argument("--max-angular-step", type=float, default=0.12)
    parser.add_argument("--max-lift-step", type=float, default=0.01)
    parser.add_argument("--max-gripper-step", type=float, default=0.2)
    return parser.parse_args()


class ArmIK:
    """SDK kinematics for both arms with elbow-angle tracking."""

    def __init__(self, args: argparse.Namespace) -> None:
        sys.path.insert(0, args.sdk_dir)
        from PYTHON_SDK.GentoRobot import FX_InvKineSolverParams, GentoRobot

        self.Params = FX_InvKineSolverParams
        cfg = configparser.ConfigParser(interpolation=None)
        if not cfg.read(args.arm_ini, encoding="utf-8-sig"):
            raise FileNotFoundError(args.arm_ini)
        self.robot = GentoRobot()
        self.robot.kine_log_level(0)
        self.hi, self.lo = [], []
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
            hi = np.array([r[0] for r in pnva[:7]])
            lo = np.array([r[1] for r in pnva[:7]])
            hi[5], lo[5] = min(hi[5], args.j6_limit_deg), max(lo[5], -args.j6_limit_deg)
            self.hi.append(hi - args.margin_deg)
            self.lo.append(lo + args.margin_deg)
        self.margin = args.margin_deg
        self.step_limit = args.step_limit_deg
        self._params = self.Params()

    def fk(self, arm: int, q_deg: np.ndarray) -> np.ndarray:
        T = self.robot.forward_kinematics(arm, [float(x) for x in q_deg])
        if isinstance(T, int):
            raise RuntimeError(f"FK failed arm {arm} code {T}")
        return np.asarray(T, dtype=np.float64)

    def legal(self, arm: int, q: np.ndarray) -> bool:
        if np.any(q > self.hi[arm]) or np.any(q < self.lo[arm]):
            return False
        return abs(q[6]) + 1.025 * abs(q[5]) <= 110.5 - self.margin

    @staticmethod
    def basis(T: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        u = T[:3, 3] - WRIST_TO_FLANGE_MM * T[:3, 2] - SHOULDER
        u /= np.linalg.norm(u)
        v = np.array([0.0, 0.0, -1.0]) + u * u[2]
        if np.linalg.norm(v) < 1e-6:
            v = np.array([1.0, 0.0, 0.0]) - u * u[0]
        v /= np.linalg.norm(v)
        return v, np.cross(u, v)

    def solve(self, arm: int, T: np.ndarray, ref: np.ndarray, phi: float) -> np.ndarray | None:
        v, w = self.basis(T)
        d = np.cos(phi) * v + np.sin(phi) * w
        p = self._params
        p.m_Input_IK_TargetTCP[:] = [float(x) for x in T.ravel()]
        p.m_Input_IK_RefJoint[:] = [float(x) for x in ref]
        p.m_Input_IK_ZSPType = 1
        p.m_Input_IK_ZSPPara[:3] = [float(x) for x in d]
        if isinstance(self.robot.inverse_kinematics(arm, p), int):
            return None
        q = np.array(p.m_Output_RetJoint[:7], dtype=np.float64)
        if not self.legal(arm, q):
            return None
        Tq = self.fk(arm, q)
        rot = np.degrees(np.arccos(np.clip((np.trace(Tq[:3, :3].T @ T[:3, :3]) - 1) / 2, -1, 1)))
        if np.linalg.norm(Tq[:3, 3] - T[:3, 3]) > 1.0 or rot > 0.5:
            return None
        return q

    def start_phi(self, arm: int, T: np.ndarray, q_near: np.ndarray) -> tuple[float, np.ndarray]:
        best = (np.inf, 0.0, None)
        for phi in np.radians(np.arange(0, 360, 1)):
            q = self.solve(arm, T, q_near, phi)
            if q is not None and np.abs(q - q_near).max() < best[0]:
                best = (np.abs(q - q_near).max(), phi, q)
        if best[2] is None:
            raise RuntimeError(f"arm {arm}: no legal IK solution at the first frame")
        return best[1], best[2]

    def track(self, arm: int, T: np.ndarray, q_prev: np.ndarray, phi_prev: float,
              q_pref: np.ndarray | None = None, dev_weight: float = 0.0):
        """Return (q, phi, step_deg, calls); q is None when no legal solution exists.

        With ``q_pref`` and ``dev_weight`` > 0, candidates far from ``q_pref`` cost more."""
        best = None
        calls = 0
        for off in (PHI_OFFSETS_PREF_DEG if dev_weight > 0.0 else PHI_OFFSETS_DEG):
            phi = phi_prev + np.radians(off)
            q = self.solve(arm, T, q_prev, phi)
            calls += 1
            if q is None:
                continue
            step = float(np.abs(q - q_prev).max())
            cost = step + 0.02 * abs(off) + 1e3 * (step > self.step_limit)
            if dev_weight > 0.0:
                cost += dev_weight * float(np.abs(q - q_pref).max())
            if best is None or cost < best[0]:
                best = (cost, q, phi, step)
            if off == 0 and dev_weight == 0.0 and step <= self.step_limit * 0.5:
                break
        if best is None:
            return None, phi_prev, np.inf, calls
        return best[1], best[2], best[3], calls


def main() -> None:
    args = parse_args()
    from replay_collected_hdf5 import load_actions, playback_deadlines

    actions, timestamps, data_format = load_actions(args.episode_path)
    stop = actions.shape[0] if args.max_steps <= 0 else min(actions.shape[0], args.start_index + args.max_steps)
    actions = actions[args.start_index:stop]
    deadlines = playback_deadlines(timestamps[args.start_index:stop], args.speed, args.rate)
    n = len(actions)
    ik = ArmIK(args)
    rec = [np.degrees(actions[:, sl]) for sl in ARM_SLICES]

    node = None
    if not args.dry_run:
        import rclpy
        from replay_collected_hdf5 import ReplayClient

        rclpy.init()
        node = ReplayClient(args)
        if not node.wait_for_joints():
            raise RuntimeError("timed out waiting for /tj/joint_states")
        current = node.current_state21()
        start_near = [np.degrees(current[sl]) for sl in ARM_SLICES]
    else:
        start_near = [rec[0][0], rec[1][0]]

    q_prev, phi_prev = [], []
    for arm in range(2):
        phi, q = ik.start_phi(arm, ik.fk(arm, rec[arm][0]), start_near[arm])
        dev = float(np.abs(q - start_near[arm]).max())
        print(f"arm {arm}: first-frame IK is {dev:.2f} deg from the {'robot' if node else 'recording'}")
        if node is not None and dev > args.start_tolerance_deg:
            raise SystemExit("robot is not at the start pose; move it there first")
        q_prev.append(q)
        phi_prev.append(phi)

    log_q = np.zeros((n, 2, 7))
    log_ms = np.zeros(n)
    log_step = np.zeros((n, 2))
    log_calls = np.zeros((n, 2), dtype=np.int32)
    log_fail = np.zeros((n, 2), dtype=bool)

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
            while time.monotonic() - hold_started < max(args.hold_seconds, 0.0):
                if not wait_until(node, time.monotonic() + 0.02, halt):
                    return
                node.publish_action(node.current_state21())
            if args.set_custom_input and not node.set_input(3):
                raise RuntimeError("failed to switch /tj/control/set_input to Custom")
            engaged = bool(args.set_custom_input)

        started = time.monotonic()
        for i in range(n):
            if halt[0]:
                break
            t0 = time.perf_counter()
            for arm in range(2):
                T = ik.fk(arm, rec[arm][i])
                q, phi, step, calls = ik.track(arm, T, q_prev[arm], phi_prev[arm], rec[arm][i], args.dev_weight)
                log_calls[i, arm] = calls
                if q is None:
                    log_fail[i, arm] = True
                    q, step = q_prev[arm], 0.0
                q_prev[arm], phi_prev[arm] = q, phi
                log_q[i, arm] = q
                log_step[i, arm] = step
            log_ms[i] = (time.perf_counter() - t0) * 1e3

            action = actions[i].copy()
            action[0:7] = np.radians(q_prev[0])
            action[8:15] = np.radians(q_prev[1])
            deadline = started + float(deadlines[i])
            if node is not None:
                if not wait_until(node, deadline, halt):
                    break
                node.publish_action(action)
            else:
                time.sleep(max(0.0, deadline - time.monotonic()))
            done = i + 1
            if i % 50 == 0:
                print(f"frame {i + 1}/{n}: IK {log_ms[i]:.2f} ms, step L {log_step[i, 0]:.2f} R {log_step[i, 1]:.2f} deg",
                      flush=True)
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

        log_path = Path(args.log) if args.log else Path(args.episode_path).with_name(
            Path(args.episode_path).stem + ("_rt_dryrun.npz" if args.dry_run else "_rt_live.npz"))
        k = max(done, 1)
        np.savez(log_path, q=log_q[:done], ik_ms=log_ms[:done], step=log_step[:done], calls=log_calls[:done],
                 fail=log_fail[:done], recorded=np.stack([rec[0][:done], rec[1][:done]], axis=1))
        if done:
            dev = np.abs(log_q[:done] - np.stack([rec[0][:done], rec[1][:done]], axis=1)).max(axis=(0, 2))
            print(f"frames {done}/{n}; IK per frame mean {log_ms[:k].mean():.2f} ms, max {log_ms[:k].max():.2f} ms; "
                  f"max step L {log_step[:k, 0].max():.2f} R {log_step[:k, 1].max():.2f} deg; "
                  f"frames over {args.step_limit_deg} deg: {int((log_step[:k] > args.step_limit_deg).any(1).sum())}; "
                  f"failed arm-frames: {int(log_fail[:k].sum())}; max dev from recording L {dev[0]:.1f} R {dev[1]:.1f} deg")
        print(f"log: {log_path}")


if __name__ == "__main__":
    main()
