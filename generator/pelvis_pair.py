"""Joint search for the two pelvis servos (left/right hip pitch twins + waist yaw), spinning each about its
own axis only (horns stay where they are): no servo-servo overlap in either direction, best fit in the G1 pelvis."""
import os, json, numpy as np
import g1, place as P, design as d
from fit import vox_link, frame
from scipy.spatial import cKDTree
S = P.S
res = json.load(open(P.OUT)); pw = res.pop("_pelvis_widen")
J = {k: v for k, v in g1.micro_joints().items() if not k.startswith("right") and "ankle" not in k}
vp = vox_link("pelvis", S); vh = vox_link("left_hip_pitch_link", S)
MIR = np.array([1, -1, 1.0])

def cands(k, other_vox, step=5):
    par, chi, p, a, lim = J[k]; r = res[k]; o = np.array(r["o"]); z = np.array(r["z"]); zn = z / np.linalg.norm(z)
    t = float(np.dot(o - p * S, zn)); sgn = 1 if np.dot(z, a) > 0 else -1
    C = P.pts_case(d.kind_of(k)); Hn = P.pts_horn(); out = []
    for th in np.radians(np.arange(0, 360, step)):
        x, y, zz = frame(a * sgn, th); R = np.stack([x, y, zz], 1); oo = p * S + zz * t
        Cw = C @ R.T + oo; Hw = Hn @ R.T + oo
        c_out = 1 - P.inside(vp[0], vp[1], Cw).mean(); h_out = 1 - P.inside(other_vox[0], other_vox[1], Hw).mean()
        h_in = P.inside(vp[0], vp[1], Hw).mean()
        rr = dict(o=oo.tolist(), x=x.tolist(), z=zz.tolist(), case_out=round(100 * c_out, 1), horn_out=round(100 * h_out, 1),
                  horn_in_host=round(100 * h_in, 1))
        out.append((c_out + 1.5 * h_out + 0.5 * h_in, rr))
    return out

def hits(rA, kA, rB, kB):
    """case+walls of B against bare case (+CL) of A, and the other way round"""
    def cw(r, k):
        z = np.array(r["z"]); x = np.array(r["x"]); R = np.stack([x, np.cross(z, x), z], 1)
        return P.pts_case(d.kind_of(k)) @ R.T + np.array(r["o"])
    n = 0
    for (ra, ka, rb, kb) in ((rA, kA, rB, kB), (rB, kB, rA, kA)):
        T = cKDTree(P.envelope(ra, P.CL, d.kind_of(ka)))
        n += int((T.query(cw(rb, kb), k=1, distance_upper_bound=0.5)[0] < 0.5).sum())
    return n

def mirror(r):
    return dict(o=(np.array(r["o"]) * MIR).tolist(), x=(np.array(r["x"]) * MIR).tolist(), z=(np.array(r["z"]) * MIR).tolist())

# the hip roll servo (in the hip pitch link) swings round the hip pitch axis: the hip pitch case must stay clear
par, chi, p, a, lim = J["left_hip_pitch"]
lo_, hi_ = P.RANGE["hip_pitch"]
ring = cKDTree(P.swept(P.envelope(res["left_hip_roll"], P.WALL + 0.6, "MG92B"), p * S, a, (lo_, hi_)))
hp = []
for c, r in cands("left_hip_pitch", vh):
    z = np.array(r["z"]); x = np.array(r["x"]); R = np.stack([x, np.cross(z, x), z], 1)
    W = P.pts_case("MG92B") @ R.T + np.array(r["o"])
    if (W[:, 1] < -0.8).any(): continue
    if (ring.query(W, k=1, distance_upper_bound=0.5)[0] < 0.5).any(): continue
    hp.append((c, r))
wy = cands("waist_yaw", vox_link("torso", S))
print(len(hp), "hip pitch spins clear of the twin and the hip roll; trying", len(wy), "waist yaw spins", flush=True)
best = None
for c1, r1 in sorted(hp, key=lambda t: t[0])[:24]:
    rm = mirror(r1)
    for c2, r2 in sorted(wy, key=lambda t: t[0]):
        if best is not None and c1 + c2 >= best[0]: break
        if hits(r1, "left_hip_pitch", r2, "waist_yaw") or hits(rm, "left_hip_pitch", r2, "waist_yaw"): continue
        best = (c1 + c2, r1, r2)
if best is None: raise SystemExit("no pair of spins fits")
for k, r in (("left_hip_pitch", best[1]), ("waist_yaw", best[2])):
    r.update({f: res[k][f] for f in ("host", "other", "axis_pt", "axis", "lim")}, moved="spun about its own axis (horn position kept)")
    res[k] = r; print(k, "case out of G1", r["case_out"], "% horn out", r["horn_out"], "%")
print("remaining clashes:", P.conflicts(res, J))
res["_pelvis_widen"] = pw
json.dump(res, open(P.OUT, "w"), indent=1)
