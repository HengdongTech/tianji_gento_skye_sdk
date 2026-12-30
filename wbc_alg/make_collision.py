from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.spatial import ConvexHull

ROOT = Path(__file__).resolve().parents[1]


def parts():
    """Build V2 hulls in the parent frames used by the 17-axis solver."""
    model = mj.MjModel.from_xml_path(str(ROOT / 'Gento_Skye_v2_mj_sdk.urdf'))
    data = mj.MjData(model)
    mj.mj_forward(model, data)

    def verts(body, frame=None):
        g, = np.flatnonzero((model.geom_bodyid == model.body(body).id) &
                            (model.geom_contype != 0))
        k = model.geom_dataid[g]
        start = model.mesh_vertadr[k]
        vertices = model.mesh_vert[start:start + model.mesh_vertnum[k]]
        world = vertices @ data.geom_xmat[g].reshape(3, 3).T + data.geom_xpos[g]
        ref = data.body(frame or body)
        return (world - ref.xpos) @ ref.xmat.reshape(3, 3)

    base = verts('base_link')
    # Overlap at the joins. The front of the V2 column reaches x = +6 mm.
    out = [('base_link', 'chassis', base[base[:, 2] < .44]),
           ('base_link', 'column', base[(base[:, 2] > .4) & (base[:, 2] < 1.35)]),
           ('base_link', 'mast', base[base[:, 2] > 1.29])]
    for body, name in [('waist_Link_1_prismatic', 'carriage'), ('waist_Link_2', 'torso2'),
                       ('waist_Link_3', 'torso3'), ('head_Link_1', 'head1'), ('head_Link_2', 'head2')]:
        out.append((body, name, verts(body)))
    for side, prefix in [('L', 'left_arm'), ('R', 'right_arm')]:
        for i in range(1, 8):
            body = f'Link{i}_{side}'
            out.append((body, f'{side}{i}', verts(body)))
        wrist = 'Link7_' + side
        mount = np.vstack([verts(prefix + part, wrist) for part in ('_link8', '_wrist')])
        out.append((wrist, side + 'mount', mount))
        out.append((wrist, side + 'grip', verts(prefix + '_gripper_base', wrist)))
        # Convex hull of both endpoints covers all intermediate slide positions.
        fingers = [prefix + '_finger_1', prefix + '_finger_2']
        points = []
        for endpoint in (0, 1):
            for finger in fingers:
                j = model.joint(finger + '_joint')
                data.qpos[j.qposadr[0]] = j.range[endpoint]
            mj.mj_forward(model, data)
            points.extend(verts(f, wrist) for f in fingers)
        out.append((wrist, side + 'finger', np.vstack(points)))
    return [(body, name, v[ConvexHull(v).vertices]) for body, name, v in out]


def build(P,name='urdf'):
    spec=mj.MjSpec.from_file(str(ROOT / 'wbc_alg/urdf/Gento_Skye_wbc.urdf'))
    for b,n,v in P:
        spec.add_mesh(name=n,uservert=v.ravel().tolist()); g=spec.body(b).add_geom(); g.name=n; g.type=mj.mjtGeom.mjGEOM_MESH; g.meshname=n; g.density=0; g.contype=0; g.conaffinity=0
    return spec.compile()

HAND=('6','7','mount','grip','finger')
def pairs():
    P=[]
    body=['chassis','column','mast','carriage','torso2','torso3','head1','head2']
    for s in 'LR':
        for a in ('2','3','4','5','6','7','mount','grip','finger'):
            for b in body:
                if a=='2' and b in('torso3','head1','carriage','torso2'): continue
                P.append((s+a,b,'arm-body'))
        for a in ('7','mount','grip','finger'):
            for b in '1','2','3': P.append((s+a,s+b,'same arm'))
        for a in '56':
            for b in '12': P.append((s+a,s+b,'same arm'))
        for a in ('grip','finger','mount'): P.append((s+a,s+'4','same arm'))
    for a in ('2','3','4','5')+HAND:
        for b in ('2','3','4','5')+HAND: P.append(('L'+a,'R'+b,'hand-hand' if a in HAND and b in HAND else 'arm-arm'))
    for a in('torso3','head1','head2'):
        for b in('column','mast'): P.append((a,b,'torso-column'))
    return P

if __name__ == '__main__':
    P = parts()
    np.savez_compressed(Path(__file__).parent / 'urdf/collision_hulls.npz',
                        names=np.array([n for _, n, _ in P]),
                        bodies=np.array([b for b, _, _ in P]),
                        **{n: v.astype(np.float32) for _, n, v in P})
