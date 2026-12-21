"""Rebuild a recorded Gento episode through TCP inverse kinematics for real-robot replay.

For each arm: forward kinematics of the recorded joint commands gives the flange pose,
then every frame is solved with the SDK analytic IK over a full sweep of elbow-plane
directions, and a dynamic program picks one candidate per frame. The cost is the squared
largest joint step plus a weighted squared deviation from the recorded joints, so the
elbow stays near the recorded elbow. Gripper, lift, waist and head are copied unchanged.

Input is an npz with ``action`` [N, 21] (rad, gripper 0..1, lift m) and ``ts`` (s).
Outputs two ``openpi_gento_hdf5_v2`` files readable by vla_client/replay_collected_hdf5.py,
one with the IK joints and one with the original actions, plus a JSON check report.
"""

from __future__ import annotations

import argparse
import configparser
import json
import sys
import time
from pathlib import Path

import h5py
import numpy as np

REPO = Path(__file__).resolve().parents[2]
SDK_ROOT = REPO
SDK_INI = REPO / "控制器/00040701/cfg_default_040701/GentoSkye-V3.0_M6SC-696-V4.0_00040701.ini"

ARM_SLICES = (slice(0, 7), slice(8, 15))
SHOULDER = np.array([0.0, 0.0, 174.5])
WRIST_TO_FLANGE_MM = 95.0
PHI_DEG = np.arange(0, 360, 5)
STEP_LIMIT_DEG = 6.0


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("--input", required=True, help="npz with action [N,21] and ts [N]")
    parser.add_argument("--out-dir", required=True)
    parser.add_argument("--name", required=True, help="output file stem, e.g. ep71")
    parser.add_argument("--j6-limit-deg", type=float, default=58.0, help="robot.ini on the robot uses 58")
    parser.add_argument("--margin-deg", type=float, default=1.5)
    parser.add_argument("--dev-weight", type=float, default=0.05, help="weight on squared deviation from recording")
    parser.add_argument("--smooth-window", type=int, default=15, help="frames in the elbow-angle moving average")
    return parser.parse_args()


def make_robot():
    sys.path.insert(0, str(SDK_ROOT / "SDK/00040701"))
    from PYTHON_SDK.GentoRobot import FX_InvKineSolverParams, GentoRobot

    cfg = configparser.ConfigParser(interpolation=None)
    cfg.read(SDK_INI, encoding="utf-8-sig")
    robot = GentoRobot()
    robot.kine_log_level(0)
    limits = []
    for arm in range(2):
        def row(section, keys):
            return [cfg.getfloat(f"R.A{arm}.{section}", k) for k in keys]

        dh = [row(s, ["Alpha", "A", "D", "Theta"]) for s in [*(f"L{j}.DH" for j in range(7)), "FLANGE"]]
        pnva = [row(f"L{j}.BASIC", ["LimitPos", "LimitNeg", "VelMax", "AccMax"]) for j in range(7)] + [[0] * 4]
        bd = [row("CTRL", [f"BD67{q}{j}" for j in range(3)]) for q in ("PP", "NP", "NN", "PN")]
        robot.init_single_arm_manual(
            arm, cfg.getint(f"R.A{arm}.BASIC", "Type"), dh, pnva, bd, [0] * 3, [0] * 7, [[0] * 3] * 7, [[0] * 6] * 7
        )
        limits.append(np.array([r[:2] for r in pnva[:7]]))
    return robot, FX_InvKineSolverParams, limits


def fk(robot, arm: int, q_deg: np.ndarray) -> np.ndarray:
    T = robot.forward_kinematics(arm, list(map(float, q_deg)))
    if isinstance(T, int):
        raise RuntimeError(f"FK failed arm {arm} code {T} q={q_deg}")
    return np.asarray(T, dtype=np.float64).reshape(4, 4)


def rot_err_deg(Ra: np.ndarray, Rb: np.ndarray) -> float:
    c = (np.trace(Ra.T @ Rb) - 1.0) / 2.0
    return float(np.degrees(np.arccos(np.clip(c, -1.0, 1.0))))


def elbow_basis(T: np.ndarray):
    u = T[:3, 3] - WRIST_TO_FLANGE_MM * T[:3, 2] - SHOULDER
    u /= np.linalg.norm(u)
    v = np.array([0.0, 0.0, -1.0]) - u * (-u[2])
    if np.linalg.norm(v) < 1e-6:
        v = np.array([1.0, 0.0, 0.0]) - u * u[0]
    v /= np.linalg.norm(v)
    return v, np.cross(u, v)


def legal(q: np.ndarray, lim: np.ndarray, j6_limit: float, margin: float) -> bool:
    hi = lim[:, 0].copy()
    lo = lim[:, 1].copy()
    hi[5], lo[5] = min(hi[5], j6_limit), max(lo[5], -j6_limit)
    if np.any(q > hi - margin) or np.any(q < lo + margin):
        return False
    return abs(q[6]) + 1.025 * abs(q[5]) <= 110.5 - margin


def solve_at(robot, Params, arm, T, ref, phi, lim, j6_limit, margin):
    """IK with the elbow-plane direction at angle ``phi`` (rad); None unless legal and FK-consistent."""
    v, w = elbow_basis(T)
    d = np.cos(phi) * v + np.sin(phi) * w
    p = Params()
    p.m_Input_IK_TargetTCP[:] = list(T.ravel())
    p.m_Input_IK_RefJoint[:] = list(map(float, ref))
    p.m_Input_IK_ZSPType = 1
    p.m_Input_IK_ZSPPara[:3] = list(map(float, d))
    if isinstance(robot.inverse_kinematics(arm, p), int):
        return None
    q = np.array(p.m_Output_RetJoint[:7], dtype=np.float64)
    if not legal(q, lim, j6_limit, margin):
        return None
    Tq = fk(robot, arm, q)
    if np.linalg.norm(Tq[:3, 3] - T[:3, 3]) > 1.0 or rot_err_deg(Tq[:3, :3], T[:3, :3]) > 0.5:
        return None
    return q


def candidates(robot, Params, arm, T, ref, lim, j6_limit, margin):
    qs, phis = [], []
    for phi in np.radians(PHI_DEG):
        q = solve_at(robot, Params, arm, T, ref, phi, lim, j6_limit, margin)
        if q is not None:
            qs.append(q)
            phis.append(phi)
    return np.array(qs).reshape(-1, 7), np.array(phis)


def smooth_elbow(robot, Params, arm, targets, q, phi, lim, j6_limit, margin, window):
    """Re-solve at a moving-average elbow angle; keep the DP solution where that fails or jumps."""
    phi = np.unwrap(phi)
    pad = window // 2
    kernel = np.ones(window) / window
    phi_s = np.convolve(np.pad(phi, pad, mode="edge"), kernel, mode="valid")
    out = q.copy()
    kept = 0
    for t, T in enumerate(targets):
        ref = out[t - 1] if t else q[0]
        qs = solve_at(robot, Params, arm, T, ref, phi_s[t], lim, j6_limit, margin)
        if qs is None or np.abs(qs - q[t]).max() > 15.0:
            kept += 1
            continue
        out[t] = qs
    return out, kept


def dp(cands: list[np.ndarray], rec: np.ndarray, dev_weight: float) -> list[int]:
    n = len(cands)
    dev0 = np.abs(cands[0] - rec[0]).max(1)
    cost = dev_weight * dev0**2 + 1e4 * (dev0 > STEP_LIMIT_DEG)
    back = []
    for t in range(1, n):
        step = np.abs(cands[t][:, None, :] - cands[t - 1][None, :, :]).max(2)
        trans = step**2 + 1e4 * (step > STEP_LIMIT_DEG) + cost[None, :]
        arg = trans.argmin(1)
        dev = np.abs(cands[t] - rec[t]).max(1)
        cost = trans[np.arange(len(arg)), arg] + dev_weight * dev**2
        back.append(arg)
    idx = [int(cost.argmin())]
    for arg in reversed(back):
        idx.append(int(arg[idx[-1]]))
    idx.reverse()
    return idx


def write_hdf5(path: Path, actions: np.ndarray, ts_ns: np.ndarray, source: str) -> None:
    with h5py.File(path, "w") as f:
        f.attrs["data_format"] = "openpi_gento_hdf5_v2"
        f.attrs["source"] = source
        f.create_dataset("action", data=actions.astype(np.float32))
        f.create_dataset("timestamps/action_ns", data=ts_ns.astype(np.int64))


def main() -> None:
    args = parse_args()
    data = np.load(args.input)
    action = np.asarray(data["action"], dtype=np.float64)
    ts_ns = np.round((data["ts"] - data["ts"][0]) * 1e9).astype(np.int64)
    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    robot, Params, limits = make_robot()
    ik_action = action.copy()
    report = {"input": args.input, "frames": int(len(action)), "j6_limit_deg": args.j6_limit_deg,
              "margin_deg": args.margin_deg, "dev_weight": args.dev_weight, "arms": {}}

    for arm, sl in enumerate(ARM_SLICES):
        name = "A_left" if arm == 0 else "B_right"
        rec = np.degrees(action[:, sl])
        targets = [fk(robot, arm, q) for q in rec]
        rec_legal = np.array([legal(q, limits[arm], args.j6_limit_deg, args.margin_deg) for q in rec])
        t0 = time.perf_counter()
        cands, cand_phi, ref = [], [], rec[0]
        for T in targets:
            c, phi = candidates(robot, Params, arm, T, ref, limits[arm], args.j6_limit_deg, args.margin_deg)
            cands.append(c)
            cand_phi.append(phi)
            if len(c):
                ref = c[np.abs(c - ref).max(1).argmin()]
        empty = [t for t, c in enumerate(cands) if len(c) == 0]
        if empty:
            raise RuntimeError(f"arm {name}: no legal candidate at frames {empty[:20]}")
        idx = dp(cands, rec, args.dev_weight)
        q_dp = np.array([cands[t][i] for t, i in enumerate(idx)])
        phi_dp = np.array([cand_phi[t][i] for t, i in enumerate(idx)])
        q, kept = smooth_elbow(robot, Params, arm, targets, q_dp, phi_dp, limits[arm],
                               args.j6_limit_deg, args.margin_deg, args.smooth_window)
        elapsed = time.perf_counter() - t0

        pos_err, rot_err = [], []
        for qi, T in zip(q, targets):
            Tq = fk(robot, arm, qi)
            pos_err.append(np.linalg.norm(Tq[:3, 3] - T[:3, 3]))
            rot_err.append(rot_err_deg(Tq[:3, :3], T[:3, :3]))
        steps = np.abs(np.diff(q, axis=0)).max(1)
        rec_steps = np.abs(np.diff(rec, axis=0)).max(1)
        dev = np.abs(q - rec)

        def max_acc(x):
            return float(np.abs(np.diff(x, n=2, axis=0)).max())

        report["arms"][name] = {
            "smooth_frames_kept_dp": int(kept),
            "max_acc_deg_per_frame2": {"recorded": max_acc(rec), "dp": max_acc(q_dp), "final": max_acc(q)},
            "min_candidates": int(min(len(c) for c in cands)),
            "ik_ms_per_frame": round(1e3 * elapsed / len(rec), 2),
            "all_frames_legal": bool(all(legal(x, limits[arm], args.j6_limit_deg, args.margin_deg) for x in q)),
            "recorded_frames_violating_margin": int((~rec_legal).sum()),
            "max_pos_err_mm": float(max(pos_err)),
            "max_rot_err_deg": float(max(rot_err)),
            "max_step_deg": float(steps.max()),
            "max_step_frame": int(steps.argmax() + 1),
            "frames_step_over_6deg": int((steps > STEP_LIMIT_DEG).sum()),
            "recorded_max_step_deg": float(rec_steps.max()),
            "max_dev_from_recorded_deg_per_joint": [round(float(x), 2) for x in dev.max(0)],
            "mean_dev_from_recorded_deg": float(dev.mean()),
            "start_dev_deg": float(dev[0].max()),
        }
        ik_action[:, sl] = np.radians(q)

    ik_path = out_dir / f"episode_{args.name}_tcp_ik.hdf5"
    base_path = out_dir / f"episode_{args.name}_recorded.hdf5"
    write_hdf5(ik_path, ik_action, ts_ns, f"tcp_ik elbow-sweep dp from {args.input}")
    write_hdf5(base_path, action, ts_ns, f"recorded action from {args.input}")
    report["outputs"] = [str(ik_path), str(base_path)]
    report["duration_s"] = float(ts_ns[-1] / 1e9)
    report["start_action_rad"] = [round(float(x), 4) for x in ik_action[0]]
    (out_dir / f"episode_{args.name}_report.json").write_text(json.dumps(report, indent=2, ensure_ascii=False))
    print(json.dumps(report, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
