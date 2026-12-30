"""Compare the corrected URDF and servo model with SDK FK on action data."""
import argparse
import itertools
import h5py
import mujoco as mj
import numpy as np

from apex_urdf import INI, URDF, SDK, SECTIONS
from live import config, sdk, pack
from model import build, NAMES
from run import pose
from solve import OUT


def check_wrist(m):
    assert m.ntendon == 4 and m.tendon_limited.all()
    d = mj.MjData(m)
    for side, a, b in itertools.product('LR', (-1, 1), (-1, 1)):
        for j7 in (48, 50):
            d.qpos[:] = 0
            d.joint('Joint6_'+side).qpos[0] = np.deg2rad(a*60)
            d.joint('Joint7_'+side).qpos[0] = np.deg2rad(b*j7)
            mj.mj_forward(m, d)
            outside = ((d.ten_length < m.tendon_range[:, 0]) |
                       (d.ten_length > m.tendon_range[:, 1]))
            assert outside.sum() == int(j7 > 49), (side, a, b, j7)


def check(path):
    raw = mj.MjModel.from_xml_path(str(URDF))
    model = build()
    assert model.nu == model.nq == 17 and raw.nq == 23
    check_wrist(model)
    for name, section in SECTIONS.items():
        scale = 0.001 if name == 'waist_joint_1' else np.pi/180
        bounds = np.array([SDK.getfloat(section, k) for k in ('LimitNeg','LimitPos')])*scale
        np.testing.assert_allclose(raw.joint(name).range, bounds)
        if name in NAMES:
            np.testing.assert_allclose(model.joint(name).range, bounds)
            np.testing.assert_allclose(model.actuator(name).ctrlrange, bounds)
    args = config(sdk, path)
    args.arm_ini = str(INI)
    kin = sdk.SdkKin(args)
    with h5py.File(path) as f:
        actions = f['action' if 'action' in f else 'actions/values'][:]
    body = sdk.action_to_body(actions)
    arms = np.degrees(np.stack([actions[:, :7], actions[:, 8:15]], axis=1))
    target = np.array([kin.hands(b, *q) for b, q in zip(body, arms)])
    for label, m in [('URDF', raw), ('MJCF', model)]:
        idx = [m.joint(n).qposadr[0] for n in NAMES]
        d = mj.MjData(m)
        actual = []
        for b, q in zip(body, arms):
            d.qpos[idx] = pack(b, q)
            mj.mj_kinematics(m, d)
            actual.append(pose(d))
        actual = np.array(actual)
        mm = np.linalg.norm(actual[:, :, :3]*1000 - [180.5, 0, 351.5]
                            - target[:, :, :3, 3], axis=-1)
        trace = (actual[:, :, 3:].reshape(-1, 2, 3, 3)*target[:, :, :3, :3]).sum((2, 3))
        deg = np.rad2deg(np.arccos(np.clip((trace-1)/2, -1, 1)))
        print(label, len(mm), 'peak mm L/R', mm.max(0), 'peak deg L/R', deg.max(0))
        assert mm.max() < .05 and deg.max() < .01


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('episode', nargs='?', default=OUT/'demo.h5')
    check(parser.parse_args().episode)
