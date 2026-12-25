import unittest
import numpy as np
from scipy.spatial.transform import Rotation
from target_filter import TargetFilter


class FilterTest(unittest.TestCase):
    def setUp(self):
        self.T = np.tile(np.eye(4), (2, 1, 1))
        self.dt = .001
        self.w = 2 * np.pi * 10

    def test_constant(self):
        f = TargetFilter(self.T)
        for _ in range(100):
            np.testing.assert_array_equal(f.step(self.T, self.dt), self.T)

    def test_ramp_and_rotation(self):
        self.dt = .0001
        f = TargetFilter(self.T)
        target = self.T.copy()
        for i in range(1, 20001):
            t = i * self.dt
            target[:, 0, 3] = t
            target[:, :3, :3] = Rotation.from_rotvec([0, 0, t]).as_matrix()
            out = f.step(target, self.dt)
        lag = np.sqrt(2) / self.w
        self.assertAlmostEqual((t - out[0, 0, 3]) / lag, 1, delta=.02)
        rot_lag = Rotation.from_matrix(target[0, :3, :3] @ out[0, :3, :3].T).as_rotvec()[2]
        self.assertAlmostEqual(rot_lag / lag, 1, delta=.02)
        np.testing.assert_allclose(out[:, :3, :3] @ out[:, :3, :3].transpose(0, 2, 1), np.tile(np.eye(3), (2, 1, 1)), atol=1e-12)

    def test_sine(self):
        f = TargetFilter(self.T)
        target = self.T.copy()
        values = []
        for i in range(1, 3001):
            target[:, 0, 3] = np.sin(self.w * i * self.dt)
            values.append(f.step(target, self.dt)[0, 0, 3])
        gain = (max(values[-1000:]) - min(values[-1000:])) / 2
        self.assertAlmostEqual(gain / (1 / np.sqrt(2)), 1, delta=.05)

    def test_causality(self):
        a, b = TargetFilter(self.T), TargetFilter(self.T)
        target = self.T.copy()
        for i in range(200):
            target[:, 0, 3] = np.sin(i * .1)
            other = target.copy()
            if i >= 100: other[:, 0, 3] += 5
            x, y = a.step(target, self.dt), b.step(other, self.dt)
            if i < 100: np.testing.assert_array_equal(x, y)


if __name__ == '__main__':
    unittest.main()
