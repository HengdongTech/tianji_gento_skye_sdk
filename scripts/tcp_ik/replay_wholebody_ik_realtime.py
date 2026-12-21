#!/usr/bin/env python3
"""Replay a collected Gento episode by solving whole-body TCP IK on the robot computer in real time.

Each frame, the world-frame flange pose of each hand comes from forward kinematics of the
recorded body and arm joints, standing in for a TCP command. The body (lift, waist pitch,
waist yaw) is then solved online, low-pass filtered and rate limited, and both arms are solved
in the new arm-base frames with elbow-angle tracking (``replay_tcp_ik_realtime.ArmIK``).
Gripper and head come from the recording.

Body modes:

- ``sdk``: ``skye_body_inverse_kinematics_with_ref`` from the two hand positions. Its loop has
  no iteration cap, so it runs in a worker process with a per-call timeout.
- ``numeric``: a few damped least-squares steps over all 17 joints from the previous frame.
  Dry run only: with the per-frame iteration budget it falls behind the targets.
- ``recorded``: the recorded body, for comparison.

Body convention, checked against grasp heights in the A800 datasets:
SDK body = [lift_m * 1000, deg(action[18]), deg(action[17])].
``--dry-run`` solves at the playback rate without ROS and only writes the log.
"""

from __future__ import annotations

import argparse
import multiprocessing as mp
import signal
import sys
import time
from pathlib import Path

import numpy as np

from replay_tcp_ik_realtime import ARM_INI, ARM_SLICES, SDK_DIR, ArmIK

BODY_SCALE = np.array([10.0, 2.0, 2.0])


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--episode-path", required=True)
    parser.add_argument("--body-mode", choices=("sdk", "numeric", "recorded"), default="sdk")
    parser.add_argument("--sdk-dir", default=SDK_DIR)
    parser.add_argument("--arm-ini", default=ARM_INI)
    parser.add_argument("--j6-limit-deg", type=float, default=58.0)
    parser.add_argument("--margin-deg", type=float, default=1.5)
    parser.add_argument("--step-limit-deg", type=float, default=6.0)
    parser.add_argument("--dev-weight", type=float, default=0.0, help="arm pull toward recorded joints")
    parser.add_argument("--lift-mm", type=float, nargs=2, default=[430.0, 665.0])
    parser.add_argument("--pitch-deg", type=float, nargs=2, default=[-50.0, 0.0])
    parser.add_argument("--yaw-deg", type=float, nargs=2, default=[-24.0, 24.0])
    parser.add_argument("--body-step", type=float, nargs=3, default=[3.0, 1.5, 1.5],
                        help="max body change per frame: lift mm, pitch deg, yaw deg")
    parser.add_argument("--body-alpha", type=float, default=0.3, help="low-pass factor on the solved body")
    parser.add_argument("--sdk-k-body", type=float, nargs=3, default=[1.0, 1.0, 1.0])
    parser.add_argument("--sdk-timeout-ms", type=float, default=15.0)
    parser.add_argument("--numeric-iters", type=int, default=4)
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


class WholeBody:
    def __init__(self, args: argparse.Namespace) -> None:
        self.arms = ArmIK(args)
        self.robot = self.arms.robot
        self.lo = np.array([args.lift_mm[0], args.pitch_deg[0], args.yaw_deg[0]])
        self.hi = np.array([args.lift_mm[1], args.pitch_deg[1], args.yaw_deg[1]])

    def bases(self, body: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        out = self.robot.skye_body_forward_kinematics([float(x) for x in body])
        if isinstance(out, int):
            raise RuntimeError(f"body FK failed {out} body={body}")
        return np.asarray(out[0]), np.asarray(out[1])

    def hands(self, body: np.ndarray, qL: np.ndarray, qR: np.ndarray) -> list[np.ndarray]:
        B = self.bases(body)
        return [B[0] @ self.arms.fk(0, qL), B[1] @ self.arms.fk(1, qR)]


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
    """``skye_body_inverse_kinematics_with_ref`` in a worker process with a timeout."""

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


def pose_error(T: np.ndarray, Tc: np.ndarray, w_rot: float) -> np.ndarray:
    R = T[:3, :3] @ Tc[:3, :3].T
    angle = np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1))
    axis = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    rot = np.zeros(3) if angle < 1e-9 else axis / (2 * np.sin(angle)) * angle
    return np.concatenate([T[:3, 3] - Tc[:3, 3], w_rot * np.degrees(rot)])


def numeric_body(wb: WholeBody, targets, body, qL, qR, body0, iters: int) -> np.ndarray:
    """A few damped least-squares steps over 17 joints; returns the body part."""
    w_rot, damp, w_nom, w_lim, eps = 5.0, 1.0, 0.3, 0.5, 1e-3
    inner = wb.arms.margin + 3.0
    lo = np.concatenate([wb.lo, wb.arms.lo[0] + inner - wb.arms.margin, wb.arms.lo[1] + inner - wb.arms.margin])
    hi = np.concatenate([wb.hi, wb.arms.hi[0] - inner + wb.arms.margin, wb.arms.hi[1] - inner + wb.arms.margin])
    mid = (lo + hi) / 2
    x = np.concatenate([body, qL, qR])
    for _ in range(iters):
        B = wb.bases(x[:3])
        cur = [B[0] @ wb.arms.fk(0, x[3:10]), B[1] @ wb.arms.fk(1, x[10:17])]
        e = np.concatenate([pose_error(targets[a], cur[a], w_rot) for a in range(2)])
        if np.abs(e[[0, 1, 2, 6, 7, 8]]).max() < 0.05 and np.abs(e[[3, 4, 5, 9, 10, 11]]).max() / w_rot < 0.02:
            break
        J = np.zeros((12, 17))
        for j in range(17):
            xp = x.copy()
            xp[j] += eps
            if j < 3:
                cp = wb.hands(xp[:3], xp[3:10], xp[10:17])
            elif j < 10:
                cp = [B[0] @ wb.arms.fk(0, xp[3:10]), cur[1]]
            else:
                cp = [cur[0], B[1] @ wb.arms.fk(1, xp[10:17])]
            J[:, j] = np.concatenate([pose_error(cp[a], cur[a], w_rot) for a in range(2)]) / eps
        nom = np.zeros(17)
        nom[:3] = w_nom / BODY_SCALE
        near = np.minimum(hi - x, x - lo) < 15.0
        near[:3] = False
        lim = np.where(near, w_lim, 0.0)
        A = np.vstack([J, damp * np.eye(17), np.diag(nom), np.diag(lim)])
        b = np.concatenate([e, np.zeros(17), nom * (np.concatenate([body0, x[3:]]) - x), lim * (mid - x)])
        x = np.clip(x + np.linalg.lstsq(A, b, rcond=None)[0], lo, hi)
    return x[:3]


def main() -> None:
    args = parse_args()
    if args.body_mode == "numeric" and not args.dry_run:
        raise SystemExit("--body-mode numeric loses track of the targets online (episode 71 dry run: "
                         "108 failed frames); use it only with --dry-run")
    from replay_collected_hdf5 import load_actions, playback_deadlines

    actions, timestamps, _ = load_actions(args.episode_path)
    stop = actions.shape[0] if args.max_steps <= 0 else min(actions.shape[0], args.start_index + args.max_steps)
    actions = actions[args.start_index:stop]
    deadlines = playback_deadlines(timestamps[args.start_index:stop], args.speed, args.rate)
    n = len(actions)
    rec_body = action_to_body(actions)
    rec_q = [np.degrees(actions[:, sl]) for sl in ARM_SLICES]

    sdk_body = SdkBodyIK(args) if args.body_mode == "sdk" else None
    wb = WholeBody(args)
    step_lim = np.asarray(args.body_step)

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
        q_near = [np.degrees(current[sl]) for sl in ARM_SLICES]
    else:
        body = rec_body[0].copy()
        q_near = [rec_q[0][0].copy(), rec_q[1][0].copy()]

    body_dev = np.abs(body - rec_body[0])
    print(f"start body now {np.round(body, 2)} recorded {np.round(rec_body[0], 2)}")
    if node is not None and (body_dev[0] > args.start_tolerance_lift_mm or body_dev[1:].max() > args.start_tolerance_deg):
        raise SystemExit("robot body is not at the start pose; move it there first")
    body = np.clip(body, wb.lo, wb.hi)
    body0 = body.copy()

    targets0 = wb.hands(rec_body[0], rec_q[0][0], rec_q[1][0])
    B0 = wb.bases(body)
    q_prev, phi_prev = [], []
    for arm in range(2):
        T_arm = np.linalg.inv(B0[arm]) @ targets0[arm]
        phi, q = wb.arms.start_phi(arm, T_arm, q_near[arm])
        dev = float(np.abs(q - q_near[arm]).max())
        print(f"arm {arm}: first-frame IK is {dev:.2f} deg from the {'robot' if node else 'recording'}")
        if node is not None and dev > args.start_tolerance_deg:
            raise SystemExit("robot arms are not at the start pose; move it there first")
        q_prev.append(q)
        phi_prev.append(phi)

    if sdk_body is not None:
        shoulder = [B0[a][:3, 3] + 174.5 * B0[a][:3, 2] for a in range(2)]
        lens = [np.linalg.norm(targets0[a][:3, 3] - shoulder[a]) for a in range(2)]
        sdk_body.set_condition(body0, args.sdk_k_body, lens[0], lens[1])

    log = {k: np.zeros(s) for k, s in (("body", (n, 3)), ("q", (n, 2, 7)), ("ik_ms", n), ("body_ms", n),
                                       ("arm_step", (n, 2)), ("pos_err", n), ("rot_err", n))}
    log["fail"] = np.zeros(n, dtype=bool)
    log["held_body"] = np.zeros(n, dtype=bool)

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
            targets = wb.hands(rec_body[i], rec_q[0][i], rec_q[1][i])

            if args.body_mode == "recorded":
                raw = rec_body[i]
            elif args.body_mode == "sdk":
                raw = sdk_body.solve(body, targets[0][:3, 3], targets[1][:3, 3])
                raw = body if raw is None else raw
            else:
                raw = numeric_body(wb, targets, body, q_prev[0], q_prev[1], body0, args.numeric_iters)
            t_body = time.perf_counter()
            want = body + args.body_alpha * (np.clip(raw, wb.lo, wb.hi) - body) if args.body_mode != "recorded" else raw
            want = np.clip(body + np.clip(want - body, -step_lim, step_lim), wb.lo, wb.hi)

            solved = None
            for cand_body, held in ((want, False), (body, True)):
                B = wb.bases(cand_body)
                sol = []
                for arm in range(2):
                    T_arm = np.linalg.inv(B[arm]) @ targets[arm]
                    q, phi, step, _ = wb.arms.track(arm, T_arm, q_prev[arm], phi_prev[arm], rec_q[arm][i], args.dev_weight)
                    if q is None:
                        break
                    sol.append((q, phi, step))
                if len(sol) == 2:
                    solved = (cand_body, sol, held)
                    break
            if solved is None:
                log["fail"][i] = True
            else:
                body = solved[0]
                log["held_body"][i] = solved[2]
                for arm in range(2):
                    q_prev[arm], phi_prev[arm], log["arm_step"][i, arm] = solved[1][arm]
            t_end = time.perf_counter()

            cur = wb.hands(body, q_prev[0], q_prev[1])
            log["pos_err"][i] = max(np.linalg.norm(cur[a][:3, 3] - targets[a][:3, 3]) for a in range(2))
            log["rot_err"][i] = max(np.degrees(np.arccos(np.clip((np.trace(cur[a][:3, :3].T @ targets[a][:3, :3]) - 1) / 2,
                                                                  -1, 1))) for a in range(2))
            log["body"][i] = body
            log["q"][i] = np.stack(q_prev)
            log["body_ms"][i] = (t_body - t0) * 1e3
            log["ik_ms"][i] = (t_end - t0) * 1e3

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
                print(f"frame {i + 1}/{n}: IK {log['ik_ms'][i]:.2f} ms (body {log['body_ms'][i]:.2f}), "
                      f"body {np.round(body, 1)}, hand err {log['pos_err'][i]:.3f} mm", flush=True)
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
        if sdk_body is not None:
            sdk_body.close()

        suffix = f"_wbrt_{args.body_mode}_{'dryrun' if args.dry_run else 'live'}.npz"
        log_path = Path(args.log) if args.log else Path(args.episode_path).with_name(Path(args.episode_path).stem + suffix)
        np.savez(log_path, recorded_body=rec_body[:done], recorded_q=np.stack([rec_q[0][:done], rec_q[1][:done]], 1),
                 **{k: v[:done] for k, v in log.items()})
        if done:
            d = slice(0, done)
            bstep = np.abs(np.diff(log["body"][d], axis=0)).max(0) if done > 1 else np.zeros(3)
            bdev = np.abs(log["body"][d] - rec_body[d]).max(0)
            print(f"frames {done}/{n}; IK per frame mean {log['ik_ms'][d].mean():.2f} ms, max {log['ik_ms'][d].max():.2f} ms; "
                  f"failed frames {int(log['fail'][d].sum())}, body held {int(log['held_body'][d].sum())}"
                  + (f", SDK timeouts {sdk_body.timeouts}" if sdk_body else ""))
            print(f"hand error max {log['pos_err'][d].max():.3f} mm / {log['rot_err'][d].max():.3f} deg; "
                  f"arm max step L {log['arm_step'][d, 0].max():.2f} R {log['arm_step'][d, 1].max():.2f} deg, "
                  f"frames over {args.step_limit_deg}: {int((log['arm_step'][d] > args.step_limit_deg).any(1).sum())}")
            print(f"body max step {np.round(bstep, 2)} (mm, deg, deg); body max dev from recording {np.round(bdev, 1)}; "
                  f"body range lift {log['body'][d, 0].min():.0f}..{log['body'][d, 0].max():.0f} "
                  f"pitch {log['body'][d, 1].min():.1f}..{log['body'][d, 1].max():.1f} "
                  f"yaw {log['body'][d, 2].min():.1f}..{log['body'][d, 2].max():.1f}")
        print(f"log: {log_path}")


if __name__ == "__main__":
    main()
