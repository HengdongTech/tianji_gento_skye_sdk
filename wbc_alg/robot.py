"""Shared robot model, kinematics, and scoring limits."""
from pathlib import Path

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

OFFSET = np.array([0.18048, 0., 0.36213])


def model():
    return mujoco.MjModel.from_xml_path(str(Path(__file__).resolve().parent / 'urdf' / 'Gento_Skye_wbc.urdf'))


def pose_error(cur, target):
    return np.r_[target[:3, 3] - cur[:3, 3], Rotation.from_matrix(target[:3, :3] @ cur[:3, :3].T).as_rotvec()]


class Robot:
    def __init__(self):
        self.model = model()
        self.data = mujoco.MjData(self.model)
        names = [f'waist_joint_{i}' for i in range(1, 4)] + [f'Joint{i}_{side}' for side in 'LR' for i in range(1, 8)]
        ids = [self.model.joint(name).id for name in names]
        self.qpos = self.model.jnt_qposadr[ids]
        self.dofs = self.model.jnt_dofadr[ids]
        self.tcp = [self.model.body(f'TCP_Link_{s}').id for s in 'LR']
        self.shoulder = [self.model.body(f'Link1_{s}').id for s in 'LR']
        self.wrist = [self.model.body(f'Link6_{s}').id for s in 'LR']
        self.lo = np.r_[.430, np.deg2rad([-60., -28.]), np.tile(np.deg2rad(np.array([-170., -98., -170., -145., -170., -60., -90.]) + 1.5), 2)]
        self.hi = np.r_[.665, np.deg2rad([0., 28.]), np.tile(np.deg2rad(np.array([170., 98., 170., 60., 170., 60., 90.]) - 1.5), 2)]
        self.acc = np.r_[1.5, np.deg2rad([400, 400]), np.deg2rad(np.tile([450, 450, 900, 900, 900, 900, 900], 2))]
        self.det_guard = 1e-16

    def kinematics(self, q):
        self.data.qpos[self.qpos] = q
        mujoco.mj_kinematics(self.model, self.data)
        mujoco.mj_comPos(self.model, self.data)
        poses = np.tile(np.eye(4), (2, 1, 1))
        J = np.empty((2, 6, 17))
        for i, body in enumerate(self.tcp):
            poses[i, :3, 3] = self.data.xpos[body]
            poses[i, :3, :3] = self.data.xmat[body].reshape(3, 3)
            jp = np.zeros((3, self.model.nv)); jr = np.zeros_like(jp)
            mujoco.mj_jacBody(self.model, self.data, jp, jr, body)
            J[i] = np.vstack((jp[:, self.dofs], jr[:, self.dofs]))
        return poses, J

    def manipulability(self, J):
        ms = np.zeros(2); grad = np.zeros(17)
        for arm in range(2):
            sl = slice(3 + 7 * arm, 10 + 7 * arm)
            A = J[arm, :, sl]; M = A @ A.T
            det = np.linalg.det(M)
            ms[arm] = np.sqrt(max(det, 0.0))
            if det <= self.det_guard:
                continue
            inv = np.linalg.inv(M)
            for j in range(7):
                deriv = np.zeros((6, 7))
                deriv[:3, j:] = np.cross(A[3:, j], A[:3, j:].T).T
                deriv[3:, j:] = np.cross(A[3:, j], A[3:, j:].T).T
                deriv[:3, :j] = np.cross(A[3:, :j].T, A[:3, j]).T
                grad[sl.start + j] = ms[arm] * np.trace(inv @ deriv @ A.T)
        return ms, grad

    def distances(self):
        """Shoulder-to-wrist distances in metres after kinematics()."""
        return np.array([np.linalg.norm(self.data.xpos[a] - self.data.xpos[b]) for a, b in zip(self.shoulder, self.wrist)])
