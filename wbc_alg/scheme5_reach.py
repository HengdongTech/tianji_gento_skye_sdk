"""Scheme 5 with an optional torso projection for arm reach."""
import sys
from pathlib import Path
from unittest.mock import patch

import numpy as np
from scipy.optimize import nnls

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts/tcp_ik'))
from replay_wholebody_ik_realtime import WholeBody, SdkBodyIK, parse_args

from robot import OFFSET
SCALE = np.array([10., 2., 2.])


def distances(kin, body, targets):
    return np.array([np.linalg.norm((np.linalg.inv(B) @ T)[:3, 3] - 95 * (np.linalg.inv(B) @ T)[:3, 2] - [0, 0, 174.5])
                     for B, T in zip(kin.bases(body), targets)])


def project(kin, want, targets, reach, lo, hi):
    x = np.clip(want, lo, hi)
    for _ in range(4):
        d = distances(kin, x, targets)
        J = np.array([(distances(kin, x + e, targets) - d) / .01 for e in np.eye(3) * .01]).T * SCALE
        z0 = (want - x) / SCALE
        G = np.vstack([np.c_[-J, np.eye(2) * .1], np.c_[np.eye(3), np.zeros((3, 2))], np.c_[-np.eye(3), np.zeros((3, 2))]])
        h = np.r_[d - reach + J @ z0, (lo - x) / SCALE - z0, z0 - (hi - x) / SCALE]
        if (h <= 0).all():
            y = np.zeros(5)
        else:
            E = np.vstack([G.T, h]); f = np.r_[np.zeros(5), 1.]
            u, _ = nnls(E, f); r = E @ u - f; y = -r[:5] / r[5]
        new = np.clip(x + SCALE * (z0 + y[:3]), lo, hi)
        if np.abs(new - x).max() < .01:
            return new
        x = new
    return x


def sdk_target(target):
    T = np.array(target, dtype=float, copy=True)
    T[:, :3, 3] = (T[:, :3, 3] - OFFSET) * 1000
    return T


class Scheme5:
    def __init__(self, q0, target0, reach=570.):
        argv = ['scheme5', '--dry-run', '--episode-path', 'unused', '--sdk-dir', str(ROOT / 'SDK/00040701'),
                '--arm-ini', str(ROOT / '控制器/00040701/cfg_default_040701/GentoSkye-V3.0_M6SC-696-V4.0.ini')]
        with patch.object(sys, 'argv', argv):
            self.args = parse_args()
        self.args.sdk_timeout_ms = 200.
        self.kin = WholeBody(self.args)
        self.body = np.clip(np.r_[q0[0] * 1000, np.degrees(q0[1:3])], self.kin.lo, self.kin.hi)
        T = sdk_target(target0); self.arms = []; self.phi = []; lens = []
        for i, B in enumerate(self.kin.bases(self.body)):
            phi, q = self.kin.arms.start_phi(i, np.linalg.inv(B) @ T[i], np.degrees(q0[3+7*i:10+7*i]))
            self.phi.append(phi); self.arms.append(q)
            lens.append(np.linalg.norm(T[i, :3, 3] - B[:3, 3] - 174.5 * B[:3, 2]))
        self.sdk = SdkBodyIK(self.args)
        self.sdk.set_condition(self.body, self.args.sdk_k_body, *lens)
        self.reach = reach
        self.q = self._q(); self.qd_prev = np.zeros(17); self.fail1 = 0

    @property
    def fail2(self):
        return self.sdk.timeouts

    def _q(self):
        return np.r_[self.body[0] / 1000, np.radians(self.body[1:]), np.radians(np.asarray(self.arms).ravel())]

    def step(self, target, target_prev, dt):
        T = sdk_target(target); old = self.q.copy(); kin = self.kin; b = self.body
        raw = self.sdk.solve(b, *T[:, :3, 3]); raw = b if raw is None else raw
        want = b + self.args.body_alpha * (np.clip(raw, kin.lo, kin.hi) - b)
        lim = np.asarray(self.args.body_step)
        if self.reach is not None:
            want = project(kin, want, T, self.reach, np.maximum(kin.lo, b-lim), np.minimum(kin.hi, b+lim))
        want = np.clip(b + np.clip(want-b, -lim, lim), kin.lo, kin.hi)
        for cand in (want, b):
            if max(distances(kin, cand, T)) > 602.2:
                continue
            results = []
            for i, B in enumerate(kin.bases(cand)):
                result = kin.arms.track(i, np.linalg.inv(B) @ T[i], self.arms[i], self.phi[i])
                if result[0] is None:
                    break
                results.append(result)
            if len(results) == 2:
                self.body = cand.copy(); self.arms = [r[0] for r in results]; self.phi = [r[1] for r in results]
                break
        else:
            self.fail1 += 1
        self.q = self._q(); self.qd_prev = (self.q - old) / dt
        return self.qd_prev.copy()

    def close(self):
        self.sdk.close()
