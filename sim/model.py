import numpy as np
import xml.etree.ElementTree as ET
import mujoco as mj
from solve import HERE, OUT

ROOT = HERE.parent / 'Gento Skye urdf(gripper)'
def simplify(path):
    dest = OUT / 'base.stl'
    dtype = [('n', '<f4', 3), ('v', '<f4', (3, 3)), ('attr', '<u2')]
    faces = np.fromfile(path, dtype=dtype, offset=84)
    faces['v'] = np.round(faces['v'] * 333) / 333
    a, b, c = faces['v'].transpose(1, 0, 2)
    faces = faces[np.any(np.cross(b-a, c-a), axis=1)]
    with dest.open('wb') as f:
        f.write(bytes(80) + len(faces).to_bytes(4, 'little'))
        faces.tofile(f)
    return dest

NAMES = ['waist_jiont_1_prismatic', 'waist_joint_2', 'waist_joint_3'] + [
    f'Joint{i}_{side}' for side in 'LR' for i in range(1, 8)]


def build():
    robot = ET.parse(ROOT / 'Gento Skye urdf/urdf/Gento Skye urdf.urdf').getroot()
    opts = ET.SubElement(robot, 'mujoco')
    ET.SubElement(opts, 'compiler', discardvisual='false', fusestatic='false',
                  strippath='false', balanceinertia='true')
    for j in robot.findall('joint'):
        if j.get('name') not in NAMES:
            j.set('type', 'fixed')
        if j.get('name') == 'Joint1_L':
            j.find('limit').attrib.update(robot.find("joint[@name='Joint1_R']/limit").attrib)
    for link in robot.findall('link'):
        for c in link.findall('collision'):
            link.remove(c)
        if link.get("name").startswith("TCP_Link"):
            link.remove(link.find("visual"))
        for mesh in link.iter('mesh'):
            path = ROOT / mesh.get('filename').removeprefix('package://')
            if not path.exists():
                path = ROOT / "Gento Skye urdf/meshes" / path.name
            assert path.exists(), path
            if path.stem == "base_link":
                path = simplify(path)
            mesh.set('filename', str(path))
    model = mj.MjModel.from_xml_string(ET.tostring(robot, encoding='unicode'))
    xml = OUT / 'skye.xml'
    mj.mj_saveLastXML(str(xml), model)
    tree = ET.parse(xml)
    root = tree.getroot()
    ET.SubElement(root, "option", timestep="0.001", integrator="implicitfast")
    motors = ET.SubElement(root, "actuator")
    for body in root.iter("body"):
        body.set("gravcomp", "1")
    for i, name in enumerate(NAMES):
        joint = root.find(f".//joint[@name='{name}']")
        joint.set("armature", "0.03")
        kp = [160000, 30000, 12000] + [3500, 3500, 1800, 1800, 350, 350, 250]*2
        ET.SubElement(motors, "position", name=name, joint=name, kp=str(kp[i]),
                      dampratio="1", ctrlrange=joint.get("range"))
    ET.indent(tree)
    tree.write(xml)
    return mj.MjModel.from_xml_path(str(xml))


if __name__ == '__main__':
    print(build().nq)
