"""Can a part printed from the first version be kept? Puts the OLD part (moved with the stretches) into the NEW
robot and sweeps every joint next to it through its range: real servos (datasheet size) in the neighbouring part
must not touch it, and the neighbouring new parts must not run into it.
usage: keep_check.py OLD_CACHE_DIR OLD_PELVIS_WIDEN OLD_SHOULDER_WIDEN OLD_UPPERARM_LONGER"""
import os, sys, json, numpy as np
from scipy.ndimage import map_coordinates
import g1build as gb, servo_fit_check as C
from g1assemble import fk, apply, JOINTS, CACHE, ROOT

import g1
OLD = sys.argv[1] if len(sys.argv) > 1 else "/tmp/prev_build/g1_cache"
PW, SW, UA = (float(a) for a in sys.argv[2:5]) if len(sys.argv) > 4 else (5.0, 27.0, 13.0)
dp, ds, du = g1.PELVIS_WIDEN - PW, g1.SHOULDER_WIDEN - SW, g1.UPPERARM_LONGER - UA
LEG = ["left_hip_pitch_link", "left_hip_roll_link", "left_hip_yaw_link", "left_knee_link", "left_ankle_pitch_link", "left_ankle_roll_link"]
SHIFT = {**{l: (0, dp, 0) for l in LEG}, "left_shoulder_roll_link": (0, ds, 0), "left_elbow": (0, ds, -du)}
CANDIDATES = ["left_hip_roll_link", "left_ankle_roll_link", "left_ankle_pitch_link", "left_shoulder_roll_link", "left_elbow", "torso", "head"]
EXTRA = {"torso": [("left_shoulder_pitch", "left_shoulder_roll_link"), ("left_shoulder_pitch", "left_shoulder_yaw_link")]}


def load(dirn, l, shift):
    z = np.load(os.path.join(dirn, l + "_sdf.npz")); vol = z["vol"].astype(np.float32); lo = z["lo"] + shift; h = float(z["h"])
    m = np.load(os.path.join(dirn, l + ".npz")); V = np.concatenate([m[k] for k in m.files if k.endswith("_V")]) + shift
    return (vol, lo, h), V


def samp(s, P):
    vol, lo, h = s; return map_coordinates(vol, ((P - lo) / h).T, order=1, mode="constant", cval=8.0)


def servos_in(link):
    out = [(s["S"], s["kind"]) for s in gb.SERVOS.values() if s["host"] == link]
    return out + ([(a["S"], "MG92B") for a in gb.ANK] if link == "left_knee_link" else [])


def check(l, dirn, shift):
    me, Vme = load(dirn, l, shift); worst_servo, worst_part = (9.0, ""), (9.0, "")
    jobs = []
    for j, (par, chi, pt, ax, lim) in JOINTS.items():
        if j.startswith("right") or l not in (par, chi): continue
        jb = gb.jbase(j)
        if jb not in gb.RANGE: continue
        jobs.append((j, chi if par == l else par))
    jobs += EXTRA.get(l, [])
    for j, other in jobs:
        lo, hi = gb.RANGE[gb.jbase(j)]
        sv = [np.concatenate([P[::2] for P in C.real_servo(kind).values()]) @ Sf.R.T + Sf.o for Sf, kind in servos_in(other)]
        osdf, Vo = load(CACHE, other, np.zeros(3))
        for a in np.unique(np.concatenate([np.arange(lo, hi, 5.0), [hi]])):
            T = fk({j: a}); M = np.linalg.inv(T[l]) @ T[other]; Mi = np.linalg.inv(M)
            for P in sv:
                v = samp(me, apply(M, P)).min()
                if v < worst_servo[0]: worst_servo = (float(v), f"servo in {other} at {j} {a:.0f}")
            v = min(samp(me, apply(M, Vo[::2])).min(), samp(osdf, apply(Mi, Vme[::2])).min())
            if v < worst_part[0]: worst_part = (float(v), f"{other} at {j} {a:.0f}")
    return worst_servo, worst_part


if __name__ == "__main__":
    out = {}
    for l in CANDIDATES:
        sh = np.array(SHIFT.get(l, (0, 0, 0)), float)
        (so, wo), (po, wpo) = check(l, OLD, sh)
        (sn, wn), (pn, wpn) = check(l, CACHE, np.zeros(3))
        keep = so >= 0.0 and po >= min(-0.4, pn - 0.05)
        out[l] = dict(old_vs_servos=round(so, 2), old_vs_servos_where=wo, old_vs_parts=round(po, 2), old_vs_parts_where=wpo,
                      new_vs_servos=round(sn, 2), new_vs_parts=round(pn, 2), keep=keep)
        print(f"{l:26s} printed part: servos {so:6.2f} mm ({wo}), parts {po:6.2f} mm ({wpo}) | new part: servos {sn:6.2f}, parts {pn:6.2f} -> {'KEEP' if keep else 'REPRINT'}", flush=True)
    tag = "first_print" if PW == 0 else "second_set"
    json.dump(out, open(os.path.join(ROOT, "report", f"keep_check_{tag}.json"), "w"), indent=1)
