"""Build the V2 interactive scene and the 17-axis replay models."""
import json
import math
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import xml.etree.ElementTree as ET

import mujoco as mj

from apex_urdf import ROOT, URDF

HERE = ROOT / 'sim'
OUT = HERE / 'out'
PILOT = HERE / 'apex_pilot.xml'
FULL = HERE / 'skye_v2.xml'
NAMES = ['waist_joint_1', 'waist_joint_2', 'waist_joint_3'] + [
    f'Joint{i}_{side}' for side in 'LR' for i in range(1, 8)]
KP = [160000, 30000, 12000] + [3500, 3500, 1800, 1800, 350, 350, 250] * 2


def read_delays(report):
    """Older 17-axis runs used the original misspelling of the lift joint."""
    delays = json.loads(report.read_text())['delay_ms']
    if 'waist_joint_1' not in delays:
        delays['waist_joint_1'] = delays['waist_jiont_1_prismatic']
    return delays


def add_contacts(root):
    # One convex hull over the entire chassis would fill the lift workspace.
    base = root.find(".//body[@name='base_link']")
    base.remove(base.find("geom[@mesh='underpan_Link'][@group='3']"))
    for name, pos, size in [('chassis', '.006 0 .21', '.339 .275 .171'),
                            ('column', '-.084 0 .945', '.091 .121 .565'),
                            ('rear', '-.25 0 .67', '.077 .121 .29')]:
        ET.SubElement(base, 'geom', name=name, type='box', pos=pos, size=size,
                      group='3', rgba='0 0 0 0', density='0')
    contact = ET.SubElement(root, 'contact')
    # The mating wrist parts and the slide overlap in the CAD convex hulls.
    for side in 'LR':
        ET.SubElement(contact, 'exclude', body1='Link5_' + side, body2='Link7_' + side)
    for body in ('waist_Link_1_prismatic', 'waist_Link_2', 'waist_Link_3'):
        ET.SubElement(contact, 'exclude', body1='base_link', body2=body)


def write_scene(source, path, *, interactive=False, visual=True):
    root = ET.fromstring(source)
    root.set('model', 'Skye_V2_full' if interactive else 'Skye_V2_replay')
    root.find('compiler').set('angle', 'radian')
    ET.SubElement(root, 'option', timestep='0.001', integrator='implicitfast')
    if visual:
        for mesh in root.find('asset').iter('mesh'):
            mesh.set('file', os.path.relpath(ROOT / mesh.get('file'), path.parent))
    else:
        root.remove(root.find('asset'))
    if not interactive:
        # Replay keeps the head and open grippers rigid with their actual masses.
        root.remove(root.find('equality'))
    for body in root.iter('body'):
        body.set('gravcomp', '1')
        for geom in body.findall('geom'):
            if not visual or (not interactive and geom.get('contype') != '0'):
                body.remove(geom)
            elif geom.get('contype') != '0':
                geom.set('group', '3')
                geom.set('rgba', '0 0 0 0')
        for joint in body.findall('joint'):
            if joint.get('name') in NAMES:
                joint.set('armature', '0.03')
            elif not interactive:
                body.remove(joint)
    if interactive:
        add_contacts(root)

    tendon = ET.SubElement(root, 'tendon')
    limit = math.radians(110.5)
    for side in 'LR':
        for suffix, factor in [('PP', '1.025'), ('NP', '-1.025')]:
            fixed = ET.SubElement(tendon, 'fixed', name=f'wrist_{side}_{suffix}',
                                  limited='true', range=f'{-limit} {limit}')
            ET.SubElement(fixed, 'joint', joint='Joint6_' + side, coef=factor)
            ET.SubElement(fixed, 'joint', joint='Joint7_' + side, coef='1')
    motors = ET.SubElement(root, 'actuator')
    gains = dict(zip(NAMES, KP))
    if interactive:
        gains.update(Head_J1_Joint=100, Head_J2_Joint=100,
                     left_arm_finger_1_joint=1000, right_arm_finger_1_joint=1000)
    for name, kp in gains.items():
        joint = root.find(f".//body/joint[@name='{name}']")
        ET.SubElement(motors, 'position', name=name, joint=name, kp=str(kp),
                      dampratio='1', ctrlrange=joint.get('range'))
    ET.indent(root)
    path.parent.mkdir(exist_ok=True, parents=True)
    ET.ElementTree(root).write(path, encoding='utf-8')
    return mj.MjModel.from_xml_path(str(path))


def build(all_scenes=False):
    model = mj.MjModel.from_xml_path(str(URDF))
    with TemporaryDirectory() as temp:
        xml = Path(temp) / 'skye.xml'
        mj.mj_saveLastXML(str(xml), model)
        root = ET.parse(xml).getroot()
    # Restore full precision after MuJoCo XML export.
    for joint in root.findall('.//body/joint'):
        bounds = model.joint(joint.get('name')).range
        joint.set('range', ' '.join(map(str, bounds)))
    source = ET.tostring(root)
    if all_scenes:
        write_scene(source, FULL, interactive=True)
        write_scene(source, PILOT, visual=False)
        # Historical regression drivers still read this local cache.
        cache = OUT / 'apex/skye.xml'
        cache.parent.mkdir(parents=True, exist_ok=True)
        cache.write_bytes(PILOT.read_bytes())
    return write_scene(source, OUT / 'skye.xml')


if __name__ == '__main__':
    print('Replay axes:', build(all_scenes=True).nq)
