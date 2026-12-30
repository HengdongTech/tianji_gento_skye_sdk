"""Offline model checks. Run with python sim/test_skye_v2.py."""
import hashlib
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

from apex_urdf import ROOT, SOURCE, URDF
from model import FULL, NAMES, PILOT


def vendor_kinematics():
    # Discard CAD geometry and virtual TCP inertia in memory only.
    robot = ET.parse(SOURCE).getroot()
    for link in robot.findall('link'):
        for child in list(link):
            if child.tag in ('visual', 'collision') or link.get('name').endswith('_tcp'):
                link.remove(child)
    ET.SubElement(ET.SubElement(robot, 'mujoco'), 'compiler',
                  fusestatic='false', balanceinertia='true')
    return mj.MjModel.from_xml_string(ET.tostring(robot, encoding='unicode'))


def samples(model, qs, vendor=False):
    names = NAMES
    bodies = ['TCP_Link_L', 'TCP_Link_R']
    if vendor:
        names = ['waist_Joint1_prismatic', 'waist_Joint2', 'waist_Joint3'] + [
            f'{side}_arm_joint{i}' for side in ('left', 'right') for i in range(1, 8)]
        bodies = ['left_arm_tcp', 'right_arm_tcp']
    ids = [model.joint(name).id for name in names]
    data = mj.MjData(model)
    jac = np.empty((6, model.nv))
    result = []
    for q in qs:
        data.qpos[model.jnt_qposadr[ids]] = q
        mj.mj_kinematics(model, data)
        mj.mj_comPos(model, data)
        for name in bodies:
            body = data.body(name)
            mj.mj_jacBody(model, data, jac[:3], jac[3:], body.id)
            result.append(np.r_[body.xpos, body.xmat, jac[:, model.jnt_dofadr[ids]].ravel()])
    return np.array(result)


def check():
    # Original *_1022_fixed.urdf extracted directly from the V2.0 696M6S RAR.
    vendor_sha256 = '9445a5b6e4e3932a33390e059796638dd8c4f3c3ccce2d763c0f5f8eaa161667'
    assert hashlib.sha256(SOURCE.read_bytes()).hexdigest() == vendor_sha256, (
        f'{SOURCE} differs from the V2.0 vendor archive')
    pilot = mj.MjModel.from_xml_path(str(PILOT))
    assert pilot.nq == pilot.nu == 17 and pilot.ntendon == 4
    assert [pilot.actuator(i).name for i in range(17)] == NAMES
    bounds = np.array([pilot.joint(n).range for n in NAMES])
    qs = np.random.default_rng(42).uniform(*bounds.T, (100, 17))
    expected = samples(vendor_kinematics(), qs, vendor=True)
    for path in [URDF, ROOT / 'wbc_alg/urdf/Gento_Skye_wbc.urdf', PILOT, FULL]:
        model = mj.MjModel.from_xml_path(str(path))
        result = samples(model, qs)
        np.testing.assert_allclose(result, expected, atol=1e-5, rtol=0)
        error = np.linalg.norm(result[:, :3] - expected[:, :3], axis=1)
        print(path.name, 'maximum TCP difference (mm)', 1000 * error.max())

    full = mj.MjModel.from_xml_path(str(FULL))
    assert full.nq == 23 and full.nu == 21 and full.neq == 2
    data = mj.MjData(full)
    for target in (0, .02, .04, 0):
        for side in ('left', 'right'):
            data.actuator(f'{side}_arm_finger_1_joint').ctrl[0] = target
        mj.mj_step(full, data, nstep=600)
        assert not data.warning.number.any() and data.ncon == 0
        for side in ('left', 'right'):
            for i in (1, 2):
                joint = data.joint(f'{side}_arm_finger_{i}_joint')
                np.testing.assert_allclose(joint.qpos, target, atol=1e-5)
    print('V2 kinematics, Jacobians and coupled grippers passed')


if __name__ == '__main__':
    check()
