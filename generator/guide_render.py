"""Renders for the build guide: sub-assemblies with servos shown and lids pulled off."""
import os, numpy as np
from g1render import *
import design as d

G = os.path.join(ROOT, "renders", "guide"); os.makedirs(G, exist_ok=True)
BOXF = np.array([[0, 1, 3], [0, 3, 2], [4, 6, 7], [4, 7, 5], [0, 4, 5], [0, 5, 1], [2, 3, 7], [2, 7, 6], [0, 2, 6], [0, 6, 4], [1, 5, 7], [1, 7, 3]])
SERVO_C, LID_C = (45, 70, 150), (240, 150, 60)


def box_local(Sf, lo, hi, col):
    cs = np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])
    return (np.array([Sf.world(p) for p in cs]), BOXF, col)


def servo(Sf, off=0.0):
    d.use(getattr(Sf, "kind", "MG92B")); SV = d.SV; a, L, W = SV["A"], SV["L"], SV["W"]
    S2 = Sf.shifted(Sf.R[:, 1] * off) if off else Sf
    return [box_local(S2, (-a, -W / 2, SV["BOT"]), (L - a, W / 2, SV["TOP"]), SERVO_C),                      # case
            box_local(S2, (-a - 4.6, -W / 2, -14.0), (L - a + 4.6, W / 2, -11.5), SERVO_C),                   # ears
            box_local(S2, (-2.4, -2.4, SV["TOP"]), (2.4, 2.4, 0), (230, 230, 235))]                             # spline (white)


def servo_frames(l):
    return [s["S"] for s in gb.SERVOS.values() if s["host"] == l] + ([a["S"] for a in gb.ANK] if l == "left_knee_link" else [])


def group(links, lift=14.0, servos_out=0.0, shift=None):
    ms = []
    for l in links:
        Sfs = servo_frames(l); o = np.zeros(3) if shift is None else np.asarray(shift.get(l, (0, 0, 0)), float)
        for k, (V, F) in pieces(l).items():
            off = o.copy()
            if k.startswith("lid"):
                i = int(k[3:]) - 1
                if i < len(Sfs): off = off + Sfs[i].R[:, 1] * lift
            ms.append((V + off, F, LID_C if k.startswith("lid") else colour(l, k)))
        for Sf in Sfs:
            for V, F, c in servo(Sf, servos_out): ms.append((V + o, F, c))
    return ms


if __name__ == "__main__":
    leg = ["left_hip_pitch_link", "left_hip_roll_link", "left_hip_yaw_link", "left_knee_link", "left_ankle_pitch_link", "left_ankle_roll_link"]
    arm = ["left_shoulder_pitch_link", "left_shoulder_roll_link", "left_shoulder_yaw_link", "left_elbow"]
    # 1. leg: servos in place, lids off
    ms = group(leg, lift=16) + [m for m in rods({}) if m[0][:, 1].mean() > 0]
    row([shot(ms, (120, 420, 60), "left leg, outside: lids (orange) off, servos (blue) in their pockets", W=620, H=980, sc=2.6),
         shot(ms, (-420, 160, 60), "left leg, back: the two calf servos drive the push rods", W=620, H=980, sc=2.6)],
        os.path.join(G, "leg.png"))
    # 2. arm
    ms = group(arm, lift=14)
    row([shot(ms, (260, 380, 80), "left arm: shoulder pitch + roll servos in the shoulder block,"
                                  " yaw + elbow servos in the upper arm", W=900, H=760, sc=3.6)], os.path.join(G, "arm.png"))
    # 3. pelvis: hip pitch x2 + waist
    ms = group(["pelvis"], lift=16)
    row([shot(ms, (300, 320, 160), "pelvis: two hip pitch servos and the waist servo, lids off", W=760, H=640, sc=4.2),
         shot(ms, (-320, -200, 120), "pelvis from behind", W=560, H=640, sc=4.2)], os.path.join(G, "pelvis.png"))
    # 4. exploded robot: sub-assemblies pulled apart
    sh = {}
    for l in LINKS:
        if l == "head": sh[l] = (0, 0, 55)
        elif l == "torso": sh[l] = (0, 0, 25)
        elif "shoulder" in l or "elbow" in l: sh[l] = (0, 45 if l.startswith("left") else -45, 25)
        elif l == "pelvis": sh[l] = (0, 0, 0)
        else: sh[l] = (0, 30 if l.startswith("left") else -30, -40)
    ms = []
    for l in LINKS:
        for k, (V, F) in pieces(l).items():
            ms.append((V + np.array(sh[l]), F, colour(l, k)))
    row([shot(ms, (600, 0, 0), "sub-assemblies: head, torso, two arms, pelvis, two legs", W=640, H=1080, sc=1.75),
         shot(ms, (380, 420, 150), "", W=640, H=1080, sc=1.75)], os.path.join(G, "exploded.png"))
    print("ok")
