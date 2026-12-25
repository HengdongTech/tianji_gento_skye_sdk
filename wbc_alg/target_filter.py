import numpy as np
from scipy.spatial.transform import Rotation


class TargetFilter:
    def __init__(self, first_target, cutoff_hz=10.0):
        assert cutoff_hz > 0
        self.w = 2 * np.pi * cutoff_hz
        self.target = np.array(first_target, dtype=float, copy=True)
        self.v = np.zeros((2, 3))
        self.omega = np.zeros((2, 3))

    def step(self, target, dt):
        assert 0 < self.w * dt < 1
        p = self.target[:, :3, 3]
        R = self.target[:, :3, :3]
        damping = np.sqrt(2) * self.w
        self.v += dt * (self.w**2 * (target[:, :3, 3] - p) - damping * self.v)
        p += dt * self.v
        error = Rotation.from_matrix(target[:, :3, :3] @ R.transpose(0, 2, 1)).as_rotvec()
        self.omega += dt * (self.w**2 * error - damping * self.omega)
        self.target[:, :3, :3] = Rotation.from_rotvec(self.omega * dt).as_matrix() @ R
        return self.target.copy()
