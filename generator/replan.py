"""Re-place the servos after the holders were resized to the real MG92B / MG90S (datasheet) sizes.
The deeper cases (MG92B 35 mm, MG90S 32.5 mm to the spline top) clash where two servos share a part:
  * shoulder block (pitch + roll)  -> shoulder block stretched 3.5 mm more (SHOULDER_WIDEN 27 -> 30.5)
  * upper arm (yaw + elbow)        -> upper arm 2 mm longer (UPPERARM_LONGER 13 -> 15)
  * pelvis (hip pitch x2 + waist)  -> the two hip pitch servos sit back to back across the middle and are now
                                      too long for the gap: pelvis 4 mm wider per side (PELVIS_WIDEN 5 -> 9);
                                      servos then spun about their own axis where needed (horn position kept)
  * ankle servos (in the calf) move out with the legs: ankle_frames.json
Writes placements.json."""
import os, sys, json, numpy as np
OLD = dict(SH=27.0, UA=13.0, PW=5.0)     # first print
NEW = dict(SH=float(os.environ.get("G1M_SHOULDER_WIDEN", "30.5")), UA=float(os.environ.get("G1M_UPPERARM_LONGER", "15.0")),
           PW=float(os.environ.get("G1M_PELVIS_WIDEN", "9.0")))
os.environ["G1M_SHOULDER_WIDEN"] = str(NEW["SH"]); os.environ["G1M_UPPERARM_LONGER"] = str(NEW["UA"])
os.environ["G1M_PELVIS_WIDEN"] = str(NEW["PW"])
import g1, place as P, design as d
from fit import vox_link
S = P.S
res = json.load(open(P.OUT)); pw = res.pop("_pelvis_widen", 5.0)
FIRST = pw == OLD["PW"]          # first-print placements: carry the parts that moved with the stretches
if FIRST:
    for k in P.LEG:
        for f in ("o", "axis_pt"): res[k][f][1] += NEW["PW"] - OLD["PW"]
AF = os.path.join(os.path.dirname(os.path.abspath(__file__)), "ankle_frames.json")
af = json.load(open(AF))
if af[0].get("pelvis_widen", OLD["PW"]) != NEW["PW"]:
    for a in af: a["o"][1] += NEW["PW"] - a.get("pelvis_widen", OLD["PW"]); a["pelvis_widen"] = NEW["PW"]
    json.dump(af, open(AF, "w"), indent=1)
if FIRST:
    for k in ("left_shoulder_roll", "left_shoulder_yaw", "left_elbow"):
        for f in ("o", "axis_pt"): res[k][f][1] += NEW["SH"] - OLD["SH"]
    for f in ("o", "axis_pt"): res["left_elbow"][f][2] -= NEW["UA"] - OLD["UA"]
J = {k: v for k, v in g1.micro_joints().items() if not k.startswith("right") and "ankle" not in k}
for k in res:   # the joint axes must still be the G1 axes after the stretches
    err = np.abs(np.array(res[k]["axis_pt"]) - J[k][2] * S).max()
    assert err < 0.05 or np.linalg.norm(np.cross(np.array(res[k]["axis_pt"]) - J[k][2] * S, J[k][3])) < 0.05, (k, err)
vox = {}
def vx(n):
    if n not in vox: vox[n] = vox_link(n, S)
SLIDE = {}
for it in range(10):
    bad = P.conflicts(res, J)
    print("clashes:", bad, flush=True)
    if not bad: break
    k = min((k for k, _ in bad), key=P.MOVE_FIRST.index)
    par, chi, p, a, lim = J[k]; host = res[k]["host"]; other = res[k]["other"]; vx(host); vx(other)
    T = P.obstacles_for(k, res, J)
    o, z = np.array(res[k]["o"]), np.array(res[k]["z"]); zn = z / np.linalg.norm(z)
    t0 = float(np.dot(o - p * S, zn))
    keep = dict(z=z, t=t0, ts=[t0 + s for s in SLIDE.get(k, [0.0])])
    r = P.place(host, other, p * S, a, vox, obst=T, halfspace=P.halfspace_for(k), keep=keep, kind=d.kind_of(k))
    if r is None:
        print("NO ROOM for", k, "on its own: run pelvis_pair.py (spins the pelvis servos together), then this again"); break
    slide = float(np.dot(np.array(r["o"]) - o, zn))
    r.update(host=host, other=other, axis_pt=(p * S).tolist(), axis=a.tolist(), lim=lim,
             moved=f"spun about its own axis, slid {slide:+.1f} mm along it")
    res[k] = r
    print(f"  {k}: {r['moved']}; case out of G1 part {r['case_out']}%, horn out of {other} {r['horn_out']}%", flush=True)
res["_pelvis_widen"] = NEW["PW"]
json.dump(res, open(P.OUT, "w"), indent=1)
