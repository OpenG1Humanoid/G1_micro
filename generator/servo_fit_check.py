"""Check every servo holder against the real servos (TowerPro datasheet sizes), on the built parts.

Real servo model, servo frame (origin at the spline top, +z out of the spline, x along the case, spline 6.1 mm
from the cable end):
  case    23.0 x 12.2 (MG92B) / 12.4 (MG90S), from the bottom (-35.0 / -32.5) up to its flat top at -6.5
  tower   round gear tower r 6.1 round the spline, up to -4.0;  spline r 2.4 up to 0
  ears    tip to tip 32.1, 2.5 thick, underside 14.0-14.7 below the spline top (both readings of datasheet F)
  cable   leaves the case end at the spline end, 3-7 mm above the bottom, 3.2 mm wide bundle
For each holder: how far any of that pokes into the plastic (must be none), the play around it, and whether the
cable slot reaches open air. Then every servo against the neighbouring parts while each joint next to its part
moves through its range. Writes report/servo_fit.json."""
import os, json, numpy as np
from scipy.ndimage import map_coordinates
import g1build as gb, design as d
from g1assemble import fk, apply, JOINTS, ROOT, CACHE, MIR

REAL = {"MG92B": dict(L=23.0, W=12.2, A=6.1, BOT=-35.0), "MG90S": dict(L=23.0, W=12.4, A=6.1, BOT=-32.5)}
TOP_CASE, TOWER_R, TOWER_TOP, SPLINE_R = -6.5, 6.1, -4.0, 2.4
_sdf = {}


def sdf(link, P):
    src = link.replace("right_", "left_")
    if src not in _sdf:
        z = np.load(os.path.join(CACHE, src + "_sdf.npz")); _sdf[src] = (z["vol"].astype(np.float32), z["lo"], float(z["h"]))
    vol, lo, h = _sdf[src]
    if link.startswith("right_"): P = P * MIR
    return map_coordinates(vol, ((P - lo) / h).T, order=1, mode="constant", cval=8.0)


def grid(lo, hi, st=0.35):
    g = [np.arange(lo[i], hi[i] + 1e-6, st) for i in range(3)]
    return np.stack(np.meshgrid(*g, indexing="ij"), -1).reshape(-1, 3)


def cylinder(r, z0, z1, st=0.35):
    P = grid((-r, -r, z0), (r, r, z1), st); return P[np.hypot(P[:, 0], P[:, 1]) <= r]


def real_servo(kind):
    s = REAL[kind]; A, L, W, B = s["A"], s["L"], s["W"], s["BOT"]; e = (32.1 - L) / 2
    return {"case": grid((-A, -W / 2, B), (L - A, W / 2, TOP_CASE)),
            "tower": cylinder(TOWER_R, TOP_CASE, TOWER_TOP), "spline": cylinder(SPLINE_R, TOWER_TOP, 0.0),
            "ears": np.concatenate([grid((-A - e, -W / 2, -14.7), (-A, W / 2, -11.5)), grid((L - A, -W / 2, -14.7), (L - A + e, W / 2, -11.5))]),
            "cable": grid((-A - 4.0, -1.6, B + 3.0), (-A, 1.6, B + 7.0))}       # lead, first 4 mm out of the case


def holders():
    out = [(k, s["S"], s["host"], s["kind"]) for k, s in gb.SERVOS.items() if k.startswith("left_") or k == "waist_yaw"]
    return out + [(f"ankle_{n}", a["S"], "left_knee_link", "MG92B") for n, a in zip(("outer", "inner"), gb.ANK)]


def fit(k, Sf, host, kind):
    parts = real_servo(kind); res = {}
    for name, P in parts.items():
        v = sdf(host, P @ Sf.R.T + Sf.o)
        res[name] = round(float(max(0.0, -v.min())), 2)        # deepest point inside plastic (mm)
    # play: grow the case until it touches (each side)
    s = REAL[kind]; A, L, W, B = s["A"], s["L"], s["W"], s["BOT"]
    play = {}
    for side, (lo, hi) in dict(below=((-A + 1, -W / 2 + 1, B - 3), (L - A - 1, W / 2 - 1, B)),
                               cable_end=((-A - 3, -W / 2 + 1, B + 1), (-A, W / 2 - 1, -15)),
                               far_end=((L - A, -W / 2 + 1, B + 1), (L - A + 3, W / 2 - 1, -15)),
                               body_side=((-A + 1, -W / 2 - 3, B + 1), (L - A - 1, -W / 2, -15)),
                               lid_side=((-A + 1, W / 2, B + 1), (L - A - 1, W / 2 + 3, -15))).items():
        P = grid(lo, hi, 0.1 if side == "below" else 0.25)
        loc = P @ Sf.R.T + Sf.o; v = sdf(host, loc)
        hit = v < 0
        if not hit.any(): play[side] = ">3"; continue
        dist = {"below": B - P[hit, 2], "cable_end": -A - P[hit, 0], "far_end": P[hit, 0] - (L - A),
                "body_side": -W / 2 - P[hit, 1], "lid_side": P[hit, 1] - W / 2}[side]
        play[side] = round(float(dist.min()), 2)
    # cable slot reaches open air: walk out from the case end at the cable height, along the slot's route
    route = gb.SERVOS[k]["cable"] if k in gb.SERVOS else "end"
    d.use(kind); y_wall = d.HW + 1.2
    if route == "end":
        start = np.array((-A, 0, B + 5)); v = np.array((-1.0, 0, 0)); first = 2.0
        lat = [np.array((0, 3.8, 0)), np.array((0, -3.8, 0)), np.array((0, 0, 6.5)), np.array((0, 0, -7.0))]
    elif route == "up":
        start = np.array((d.X0 - 7.5, 0, B + 5)); v = np.array((0, 0, 1.0)); first = 0.0
        lat = [np.array((0, 3.8, 0)), np.array((0, -3.8, 0)), np.array((-4.0, 0, 0))]
    else:
        start = np.array((-A - 2.5, 0, B + 5)); v = np.array((0, 1.0 if route == "+y" else -1.0, 0)); first = y_wall + 0.5
        lat = [np.array((3.6, 0, 0)), np.array((-3.6, 0, 0)), np.array((0, 0, 6.5)), np.array((0, 0, -7.0))]
    exit_at = None
    for t in np.arange(first, 40, 0.5):
        q = start + v * t
        here = sdf(host, (q[None]) @ Sf.R.T + Sf.o)[0]
        if here > 0.2 and (sdf(host, np.array([q + l for l in lat]) @ Sf.R.T + Sf.o) > 0.2).any():
            exit_at = round(float(t), 1); break
    if exit_at is not None:       # open all the way from the case end
        ray = np.array([start + v * t for t in np.arange(0, exit_at + 0.01, 0.25)])
        if route == "up": ray = np.concatenate([np.array([(x, 0, B + 5) for x in np.arange(-A, d.X0 - 7.49, -0.25)]), ray])
        elif route != "end": ray = np.concatenate([np.array([(x, 0, B + 5) for x in np.arange(-A, -A - 2.51, -0.25)]), ray])
        if (sdf(host, ray @ Sf.R.T + Sf.o) < 0).any(): exit_at = None
    return dict(servo=k, type=kind, part=host, poke_into_plastic_mm=res, play_mm=play, cable_route=route, cable_reaches_air_mm=exit_at)


def neighbours(k, Sf, host, kind, step=10.0):
    """Real servo (case, tower, ears) against every part across the joints next to its part, through their range."""
    parts = real_servo(kind); P = np.concatenate([parts["case"][::3], parts["ears"][::2], parts["tower"][::2]]) @ Sf.R.T + Sf.o
    worst = (9.0, None)
    for j, (par, chi, pt, ax, lim) in JOINTS.items():
        if j.startswith("right") or host not in (par, chi): continue
        jb = gb.jbase(j)
        if jb not in gb.RANGE: continue
        lo, hi = gb.RANGE[jb]
        for a in np.unique(np.concatenate([np.arange(lo, hi, step), [hi]])):
            T = fk({j: a}); W = apply(T[host], P)
            for other in (par, chi):
                if other == host: continue
                Tl = np.linalg.inv(T[other]); v = sdf(other, apply(Tl, W)).min()
                if v < worst[0]: worst = (float(v), f"{other} at {j} {a:.0f} deg")
    return round(worst[0], 2), worst[1]


if __name__ == "__main__":
    rows = []
    for k, Sf, host, kind in holders():
        r = fit(k, Sf, host, kind)
        r["closest_neighbour_mm"], r["closest_where"] = neighbours(k, Sf, host, kind)
        ok = all(v == 0 for v in r["poke_into_plastic_mm"].values()) and r["cable_reaches_air_mm"] is not None and r["closest_neighbour_mm"] > 0
        r["ok"] = ok; rows.append(r)
        print(f'{k:22s} {kind} {host:26s} {"OK " if ok else "BAD"} poke {r["poke_into_plastic_mm"]} play {r["play_mm"]} '
              f'cable->air {r["cable_reaches_air_mm"]} mm  nearest moving part {r["closest_neighbour_mm"]} mm ({r["closest_where"]})', flush=True)
    os.makedirs(os.path.join(ROOT, "report"), exist_ok=True)
    json.dump(rows, open(os.path.join(ROOT, "report", "servo_fit.json"), "w"), indent=1)
