"""Servo placement inside the scaled G1 links.
For every joint the servo axis is the G1 joint axis. The case (+1.2 mm wall) should sit in the
host link and the horn (spline end) inside the driven link, so the horn couples straight into
the G1 part on the other side of the joint. Writes placements.json."""
import json, os, numpy as np
import g1, design as d
from fit import vox_link, frame, WALL, H

S = 0.35
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "placements.json")


def pts_case(kind="MG92B"):
    d.use(kind)
    xs = np.arange(d.X0 - WALL, d.X1 + WALL + 1e-6, 1.0)
    ys = np.arange(-d.HW - WALL, d.HW + WALL + 1e-6, 1.0)
    zs = np.arange(d.FLOOR, d.SV["TOP"] + WALL + 1e-6, 1.0)
    X, Y, Z = np.meshgrid(xs, ys, zs, indexing="ij"); P = np.stack([X.ravel(), Y.ravel(), Z.ravel()], 1)
    # mounting ears (+ wall), so a servo's ears are checked against its neighbours too
    SV = d.SV; ex = np.arange(-SV["A"] - 4.7 - WALL, SV["L"] - SV["A"] + 4.7 + WALL + 1e-6, 1.0)
    ez = np.arange(SV["EAR"][0] - WALL, SV["EAR"][1] + WALL + 1e-6, 1.0)
    X, Y, Z = np.meshgrid(ex, ys, ez, indexing="ij")
    return np.unique(np.concatenate([P, np.stack([X.ravel(), Y.ravel(), Z.ravel()], 1)]), axis=0)


def pts_horn():
    r = np.arange(0, 8.01, 1.0); a = np.radians(np.arange(0, 360, 20)); z = np.arange(-0.8, 2.61, 0.85)
    R, A, Z = np.meshgrid(r, a, z, indexing="ij")
    return np.stack([(R * np.cos(A)).ravel(), (R * np.sin(A)).ravel(), Z.ravel()], 1)


def inside(occ, lo, W):
    idx = np.round((W - lo) / H).astype(int)
    ok = np.all((idx >= 0) & (idx < np.array(occ.shape)), axis=1)
    r = np.zeros(len(W), bool); r[ok] = occ[idx[ok, 0], idx[ok, 1], idx[ok, 2]]
    return r


def place(host, other, p, a, vox, obst=None, halfspace=None, keep=None, margin=0.5, kind="MG92B"):
    """obst: cKDTree of points other servos occupy (already padded); halfspace: (n, d) keeps the case where
    case @ n >= d; keep: dict(z, t) to only spin the servo about its own axis (horn stays where it is)."""
    C, Hn = pts_case(kind), pts_horn()
    oh, lh = vox[host]; oo, lo_ = vox[other]
    best = None
    sgns = (1, -1) if keep is None else (1 if np.dot(keep["z"], a) > 0 else -1,)
    for sgn in sgns:
        for th in np.radians(np.arange(0, 360, 5)):
            x, y, z = frame(a * sgn, th); R = np.stack([x, y, z], 1)
            Cl, Hl = C @ R.T, Hn @ R.T
            ts = np.arange(-35, 35.1, 1.0) if keep is None else keep.get("ts", [keep["t"]])
            for t in ts:
                o = p + z * t
                if halfspace is not None and ((Cl + o) @ halfspace[0] < halfspace[1]).any(): continue
                if obst is not None and (obst.query(Cl + o, k=1, distance_upper_bound=margin)[0] < margin).any(): continue
                c_out = 1 - inside(oh, lh, Cl + o).mean()
                h_out = 1 - inside(oo, lo_, Hl + o).mean()
                h_inhost = inside(oh, lh, Hl + o).mean()
                cost = c_out + 1.5 * h_out + 0.5 * h_inhost
                if best is None or cost < best[0]:
                    best = (cost, dict(o=o.tolist(), x=x.tolist(), z=z.tolist(), case_out=round(100 * c_out, 1),
                                       horn_out=round(100 * h_out, 1), horn_in_host=round(100 * h_inhost, 1)))
    return None if best is None else best[1]


# ------------------------------------------------------------------ servo-against-servo checks
from scipy.spatial import cKDTree
CL = 0.3


def envelope(r, pad, kind="MG92B"):
    """Points filling a placed servo's case + ear band, grown by pad (mm), world coords."""
    d.use(kind); SV = d.SV; A, L, W = SV["A"], SV["L"], SV["W"]
    boxes = [((-A - pad, -W / 2 - pad, SV["BOT"] - pad), (L - A + pad, W / 2 + pad, SV["TOP"] + pad)),
             ((-A - 4.7 - pad, -W / 2 - pad, SV["EAR"][0] - pad), (L - A + 4.7 + pad, W / 2 + pad, SV["EAR"][1] + pad))]
    P = np.concatenate([np.stack(np.meshgrid(*[np.arange(lo[i], hi[i] + 1e-6, 0.5) for i in range(3)], indexing="ij"), -1).reshape(-1, 3)
                        for lo, hi in boxes])
    z = np.array(r["z"], float); x = np.array(r["x"], float); y = np.cross(z, x)
    return P @ np.stack([x, y, z], 1).T + np.array(r["o"], float)


def rot_about(P, pt, ax, deg):
    a = np.radians(deg); k = ax / np.linalg.norm(ax)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]]); R = np.eye(3) + np.sin(a) * K + (1 - np.cos(a)) * K @ K
    return (P - pt) @ R.T + pt


def swept(P, pt, ax, lim):
    out = np.concatenate([rot_about(P, pt, ax, t) for t in np.arange(lim[0], lim[1] + 1e-6, 2.0)])
    return np.unique(np.round(out / 0.5).astype(np.int32), axis=0) * 0.5


RANGE = {"hip_pitch": (-130, 90), "hip_roll": (-25, 90), "hip_yaw": (-90, 90), "knee": (-5, 140), "waist_yaw": (-90, 90),
         "shoulder_pitch": (-175, 120), "shoulder_roll": (-20, 120), "shoulder_yaw": (-120, 120), "elbow": (-50, 120)}


def obstacles_for(k, res, J):
    """Everything servo k must stay clear of: servos in its own part (pocket walls can be shared, so their
    case + 0.3 mm), and servos in the parts either side of a joint of its host, swept through that joint's
    range (their case + their wall + gap + 0.6 mm)."""
    host = res[k]["host"]; pts = []
    for k2, r2 in res.items():
        if k2 == k: continue
        if r2["host"] == host:
            pts.append(envelope(r2, CL, d.kind_of(k2))); continue
        for j, (par, chi, p, a, lim) in J.items():
            if {par, chi} == {host, r2["host"]}:
                lo_, hi_ = RANGE[j.replace("left_", "")]
                rng = (lo_, hi_) if r2["host"] == chi else (-hi_, -lo_)     # motion of the other part relative to this one
                pts.append(swept(envelope(r2, WALL + 0.6, d.kind_of(k2)), p * S, a, rng))
    return cKDTree(np.concatenate(pts)) if pts else None


def conflicts(res, J):
    out = []
    keys = list(res)
    for i, k in enumerate(keys):
        T = obstacles_for(k, res, J)
        if T is None: continue
        C = pts_case(d.kind_of(k)); z = np.array(res[k]["z"]); x = np.array(res[k]["x"]); R = np.stack([x, np.cross(z, x), z], 1)
        n = int((T.query(C @ R.T + np.array(res[k]["o"]), k=1, distance_upper_bound=0.5)[0] < 0.5).sum())
        if n: out.append((k, n))
    return out


HOST = {"left_hip_pitch": "pelvis", "waist_yaw": "pelvis", "left_hip_roll": "left_hip_pitch_link",
        "left_hip_yaw": "left_hip_yaw_link", "left_knee": "left_hip_yaw_link",
        "left_shoulder_pitch": "left_shoulder_pitch_link", "left_shoulder_roll": "left_shoulder_pitch_link",
        "left_shoulder_yaw": "left_shoulder_yaw_link", "left_elbow": "left_shoulder_yaw_link"}
# (the shoulder block and upper arm are stretched in g1.py so both servos of each fit)
LEG = {"left_hip_pitch", "left_hip_roll", "left_hip_yaw", "left_knee"}
# servos whose part has to be reprinted anyway are moved first when two servos clash
MOVE_FIRST = ["left_hip_pitch", "waist_yaw", "left_shoulder_roll", "left_shoulder_pitch", "left_elbow", "left_shoulder_yaw",
              "left_hip_roll", "left_hip_yaw", "left_knee"]


def halfspace_for(k):
    # its mirror twin sits across y = 0: the two pocket floors back to back, sharing one wall
    return (np.array([0, 1.0, 0]), -0.8) if k == "left_hip_pitch" else None


if __name__ == "__main__":
    import sys
    J = {k: v for k, v in g1.micro_joints().items() if not k.startswith("right") and "ankle" not in k}
    vox = {}
    def vx(n):
        if n not in vox: vox[n] = vox_link(n, S)
        return vox[n]
    if os.path.exists(OUT) and "--fresh" not in sys.argv:
        res = json.load(open(OUT))
        old_w = res.pop("_pelvis_widen", 0.0)
        dw = g1.PELVIS_WIDEN - old_w
        for k in LEG:       # the legs moved out with the wider pelvis: carry their servos with them
            for f in ("o", "axis_pt"): res[k][f][1] += dw
    else:
        res = {}
        for k, (par, chi, p, a, lim) in J.items():
            host = HOST[k]; other = chi if host == par else par
            vx(host); vx(other)
            r = place(host, other, p * S, a, vox, halfspace=halfspace_for(k))
            r.update(host=host, other=other, axis_pt=(p * S).tolist(), axis=a.tolist(), lim=lim); res[k] = r
    for it in range(6):
        bad = conflicts(res, J)
        print("clashes:", bad, flush=True)
        if not bad: break
        k = min((k for k, _ in bad), key=MOVE_FIRST.index)
        par, chi, p, a, lim = J[k]; host = res[k]["host"]; other = res[k]["other"]; vx(host); vx(other)
        T = obstacles_for(k, res, J)
        o, z = np.array(res[k]["o"]), np.array(res[k]["z"])
        keep = dict(z=z, t=float(np.dot(o - p * S, z / np.linalg.norm(z))))
        r = place(host, other, p * S, a, vox, obst=T, halfspace=halfspace_for(k), keep=keep, kind=d.kind_of(k))
        how = "spun about its own axis (horn unchanged)"
        if r is None:
            r = place(host, other, p * S, a, vox, obst=T, halfspace=halfspace_for(k), kind=d.kind_of(k)); how = "moved (horn position changed)"
        if r is None:
            print("NO ROOM for", k); break
        r.update(host=host, other=other, axis_pt=(p * S).tolist(), axis=a.tolist(), lim=lim, moved=how)
        res[k] = r
        print(f"  {k}: {how}; case out of G1 part {r['case_out']}%, horn out of {other} {r['horn_out']}%", flush=True)
    res["_pelvis_widen"] = g1.PELVIS_WIDEN
    json.dump(res, open(OUT, "w"), indent=1)
