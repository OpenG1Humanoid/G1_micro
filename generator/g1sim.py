"""MuJoCo model of the G1 micro, made from Unitree's own g1_23dof_rev_1_0.xml:
   * every length scaled by S (body positions, inertial positions, meshes, contact spheres)
   * wrist roll joints removed (fixed), as on the micro
   * link masses replaced by the micro estimate (printed plastic + servos), inertias rescaled
   * actuators: position servos with micro-servo torque limits
Meshes are the original G1 STLs scaled in the XML, so the model looks exactly like the robot.
"""
import os, json, copy, shutil
import xml.etree.ElementTree as ET
import numpy as np
import g1

S = 0.35
ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
SRC = os.path.join(g1.G1, "g1_23dof_rev_1_0.xml")
SERVO_G = {"STS3032": 20.0, "SCS0009": 13.2}
LEG_TORQUE, ARM_TORQUE = 0.44, 0.225     # N m stall (4.5 / 2.3 kg cm)


def gb_range(joint_name):
    """micro joint range (rad) from g1build.RANGE, signs mirrored for the right side like the servos."""
    import math
    from g1build import RANGE
    n = joint_name.replace("_joint", ""); base = n.replace("left_", "").replace("right_", "")
    if base not in RANGE: return None
    lo, hi = RANGE[base]
    if n.startswith("right_") and base in ("hip_roll", "shoulder_roll"): lo, hi = -hi, -lo
    return math.radians(lo), math.radians(hi)


def scale_vec(s, k):
    return " ".join(f"{float(v) * k:.6g}" for v in s.split())


def main(link_mass_g):
    tree = ET.parse(SRC); root = tree.getroot()
    out_dir = os.path.join(ROOT, "sim"); shutil.rmtree(out_dir, ignore_errors=True)
    os.makedirs(os.path.join(out_dir, "meshes"))
    comp = root.find("compiler"); comp.set("meshdir", "meshes")
    used = set()
    for m in root.iter("mesh"):
        m.set("scale", f"{S} {S} {S}"); used.add(m.get("file"))
    for f in used:
        shutil.copy(os.path.join(g1.G1, "meshes", f), os.path.join(out_dir, "meshes", f))
    total_g1 = 0.0
    import numpy as np
    parent = {c: p for p in root.iter() for c in p}
    def qR(q):
        w, x, y, z = np.asarray(q, float) / np.linalg.norm(q)
        return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                         [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                         [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])
    Rw = {}
    def world_R(b):
        if b is None or b.tag != "body": return np.eye(3)
        if b not in Rw: Rw[b] = world_R(parent.get(b)) @ qR([float(t) for t in b.get("quat", "1 0 0 0").split()])
        return Rw[b]
    # the micro's stretches, as world-frame shifts of the moved bodies (m): wider pelvis, longer shoulder block, longer upper arm
    STRETCH = {}
    for side, sg in (("left", 1.0), ("right", -1.0)):
        STRETCH[f"{side}_hip_pitch_link"] = np.array([0, sg * g1.PELVIS_WIDEN, 0]) / 1000.0
        STRETCH[f"{side}_shoulder_roll_link"] = np.array([0, sg * g1.SHOULDER_WIDEN, 0]) / 1000.0
        STRETCH[f"{side}_elbow_link"] = np.array([0, 0, -g1.UPPERARM_LONGER]) / 1000.0
    for b in root.iter("body"):
        if b.get("pos"): b.set("pos", scale_vec(b.get("pos"), S))
        if b.get("name") in STRETCH:
            v = np.array([float(t) for t in b.get("pos").split()]) + world_R(parent.get(b)).T @ STRETCH[b.get("name")]
            b.set("pos", " ".join(f"{t:.6g}" for t in v))
        for g in b.findall("geom"):
            if g.get("size") and g.get("type") is None:
                g.set("size", scale_vec(g.get("size"), S))
            if g.get("pos"): g.set("pos", scale_vec(g.get("pos"), S))
        for st in b.findall("site"):
            if st.get("pos"): st.set("pos", scale_vec(st.get("pos"), S))
            if st.get("size"): st.set("size", scale_vec(st.get("size"), S))
        inn = b.find("inertial")
        if inn is not None:
            m_old = float(inn.get("mass")); total_g1 += m_old
            name = b.get("name")
            key = name if name in link_mass_g else name.replace("_link", "")
            m_new = link_mass_g.get(name, link_mass_g.get(key, None))
            if m_new is None: m_new = 1000 * m_old * 0.75 / 35.0
            m_new /= 1000.0
            inn.set("pos", scale_vec(inn.get("pos"), S)); inn.set("mass", f"{m_new:.4f}")
            if inn.get("diaginertia"):
                inn.set("diaginertia", scale_vec(inn.get("diaginertia"), (m_new / m_old) * S * S))
    # remove wrist roll joints (the hand is fixed to the forearm on the micro)
    for b in root.iter("body"):
        for j in list(b.findall("joint")):
            if "wrist" in j.get("name", ""):
                b.remove(j)
        for j in b.findall("joint"):
            if j.get("type") != "free":
                j.attrib.pop("actuatorfrcrange", None)
                j.set("damping", "0.03"); j.set("armature", "0.0015"); j.set("frictionloss", "0.01")
    act = root.find("actuator")
    if act is not None: root.remove(act)
    act = ET.SubElement(root, "actuator")
    for j in root.iter("joint"):
        n = j.get("name", "")
        if j.get("type") == "free" or not n: continue
        arm = any(t in n for t in ("shoulder", "elbow"))
        tq = ARM_TORQUE if arm and "shoulder_pitch" not in n else LEG_TORQUE
        lo, hi = [float(t) for t in j.get("range").split()]
        mr = gb_range(n)
        if mr is not None: lo, hi = max(lo, mr[0]), min(hi, mr[1])        # what the printed parts allow
        ET.SubElement(act, "position", name=n.replace("_joint", ""), joint=n, kp=f"{2.5 if arm else 6.0}",
                      forcerange=f"-{tq} {tq}", ctrlrange=f"{lo:.4f} {hi:.4f}")
    for s in root.iter("sensor"):
        root.remove(s); break
    # floor
    wb = root.find("worldbody")
    if not any(g.get("type") == "plane" for g in wb.findall("geom")):
        fl = ET.Element("geom", name="floor", type="plane", size="2 2 0.05", rgba="0.85 0.85 0.85 1")
        wb.insert(0, fl); wb.insert(0, ET.Element("light", pos="0 0 2", dir="0 0 -1"))
    ET.indent(tree)
    tree.write(os.path.join(out_dir, "g1_micro.xml"))
    return os.path.join(out_dir, "g1_micro.xml")


if __name__ == "__main__":
    lm = json.load(open(os.path.join(ROOT, "report", "link_mass_g.json")))
    print(main(lm))
