"""Self-collision distances and joint-space distance gradients."""
from pathlib import Path
import mujoco as mj
import numpy as np
from make_collision import pairs


class SelfCollision:
    def __init__(self):
        root = Path(__file__).resolve().parent
        spec = mj.MjSpec.from_file(str(root / 'urdf/Gento_Skye_wbc.urdf'))
        with np.load(root / 'urdf/collision_hulls.npz') as data:
            for body, name in zip(data['bodies'], data['names']):
                spec.add_mesh(name=str(name), uservert=data[str(name)].astype(float).ravel().tolist())
                g = spec.body(str(body)).add_geom()
                g.name = str(name); g.type = mj.mjtGeom.mjGEOM_MESH; g.meshname = str(name)
                g.density = 0; g.contype = 0; g.conaffinity = 0
        self.model = spec.compile(); self.data = mj.MjData(self.model)
        names = [f'waist_joint_{i}' for i in range(1, 4)] + [f'Joint{i}_{s}' for s in 'LR' for i in range(1, 8)]
        ids = [self.model.joint(n).id for n in names]
        self.joints = np.asarray(ids)
        self.qpos = self.model.jnt_qposadr[ids]; self.dofs = self.model.jnt_dofadr[ids]
        self.slide = self.model.jnt_type[ids] == mj.mjtJoint.mjJNT_SLIDE
        self.ancestor = np.zeros((self.model.nbody, 17), dtype=bool)
        for body in range(self.model.nbody):
            b = body
            while b:
                self.ancestor[body] |= self.model.jnt_bodyid[ids] == b
                b = self.model.body_parentid[b]
        self.pairs = pairs()
        self.ga = np.array([self.model.geom(a).id for a, _, _ in self.pairs])
        self.gb = np.array([self.model.geom(b).id for _, b, _ in self.pairs])
        self.hand = np.array([c == 'hand-hand' for _, _, c in self.pairs])
        self.radius = self.model.geom_rbound[self.ga] + self.model.geom_rbound[self.gb]

    def query(self, q, distmax):
        """Pairs closer than distmax: index, distance, gradient."""
        m, data = self.model, self.data
        data.qpos[self.qpos] = q
        mj.mj_kinematics(m, data)
        delta = data.geom_xpos[self.ga] - data.geom_xpos[self.gb]
        reach = self.radius + distmax
        ids = np.flatnonzero(np.einsum('ij,ij->i', delta, delta) < reach * reach)
        d = np.empty(len(ids)); points = np.zeros((len(ids), 6)); buf = np.zeros(6)
        for k, (a, b) in enumerate(zip(self.ga[ids].tolist(), self.gb[ids].tolist())):
            d[k] = mj.mj_geomDistance(m, data, a, b, distmax, buf); points[k] = buf
        keep = d < distmax
        ids, d, points = ids[keep], d[keep], points[keep]
        grad = np.zeros((len(ids), 17))
        diff = points[:, 3:] - points[:, :3]; norm = np.linalg.norm(diff, axis=1)
        g = np.flatnonzero(norm > 1e-9)
        n = diff[g] / norm[g, None] * np.where(d[g] < 0, -1, 1)[:, None]
        axis, anchor = data.xaxis[self.joints], data.xanchor[self.joints]
        for geoms, p, sign in ((self.ga, points[:, :3], -1), (self.gb, points[:, 3:], 1)):
            # n . (axis x (p - anchor)) = axis . ((p - anchor) x n); a slide joint moves along its axis.
            r = p[g, None] - anchor
            x, y, z = r[..., 0], r[..., 1], r[..., 2]; nx, ny, nz = n.T[:, :, None]
            turn = axis[:, 0] * (y * nz - z * ny) + axis[:, 1] * (z * nx - x * nz) + axis[:, 2] * (x * ny - y * nx)
            v = np.where(self.slide, n @ axis.T, turn)
            grad[g] += sign * v * self.ancestor[m.geom_bodyid[geoms[ids[g]]]]
        return ids, d, grad

    def distances(self, q, pair_ids, distmax):
        """Distances for specified pairs, capped at distmax."""
        self.data.qpos[self.qpos] = q
        mj.mj_kinematics(self.model, self.data)
        ids = np.asarray(pair_ids, dtype=int)
        delta = self.data.geom_xpos[self.ga[ids]] - self.data.geom_xpos[self.gb[ids]]
        candidates = np.linalg.norm(delta, axis=1) - self.radius[ids] < distmax
        result = np.full(len(ids), distmax, dtype=float)
        for k in np.flatnonzero(candidates):
            i = ids[k]
            result[k] = mj.mj_geomDistance(self.model, self.data, self.ga[i], self.gb[i], distmax, None)
        return result

    def minimum(self, q):
        ids, d, _ = self.query(q, .3)
        return tuple(float(min(.3, np.min(d[self.hand[ids] == hand], initial=.3))) for hand in (False, True))
