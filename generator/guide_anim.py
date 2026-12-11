"""Web build guide renders (transparent PNG/WebP):
  hero.webp           whole robot, with the 2D position of every servo joint for click targets
  anim_<joint>.webp   8 x 6 sprite sheet: servo in, lid on, screws in, horn + driven part on
  part_<part>.webp    each G1 part with its servos in place, lids pulled off, and marker positions
  g1micro-data.js     all positions, captions and step timings for the page
"""
import os, sys, json, numpy as np
from PIL import Image
from g1assemble import *
import g1build as gb
import design as d
from mesh import render, look
from g1render import rods

OUT = sys.argv[1] if len(sys.argv) > 1 else os.path.join(ROOT, "renders", "web")
os.makedirs(OUT, exist_ok=True)
KEY = (255, 0, 255)
BOXF = np.array([[0, 1, 3], [0, 3, 2], [4, 6, 7], [4, 7, 5], [0, 4, 5], [0, 5, 1], [2, 3, 7], [2, 7, 6], [0, 2, 6], [0, 6, 4], [1, 5, 7], [1, 7, 3]])
C_BODY, C_LID, C_SERVO, C_SCREW, C_HORN, C_DRIVEN, C_SPLINE = (236, 236, 232), (240, 150, 60), (45, 70, 150), (200, 50, 25), (250, 250, 250), (196, 204, 216), (230, 230, 235)


# ------------------------------------------------------------------ geometry helpers
def box(Sf, lo, hi, col):
    cs = np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])
    return (np.array([Sf.world(p) for p in cs]), BOXF, col)


def prism(o, ax, r, z0, z1, col, n=14):
    """Cylinder of radius r along unit axis ax from o + z0*ax to o + z1*ax."""
    ax = np.asarray(ax, float); ax /= np.linalg.norm(ax)
    x = np.cross(ax, [0.31, 0.53, 0.79]); x /= np.linalg.norm(x); y = np.cross(ax, x)
    t = np.linspace(0, 2 * np.pi, n, endpoint=False)
    ring = np.cos(t)[:, None] * x + np.sin(t)[:, None] * y
    V = np.concatenate([o + z0 * ax + r * ring, o + z1 * ax + r * ring, [o + z0 * ax, o + z1 * ax]])
    F = []
    for i in range(n):
        j = (i + 1) % n
        F += [[i, j, n + j], [i, n + j, n + i], [2 * n, j, i], [2 * n + 1, n + i, n + j]]
    return (V, np.array(F), col)


def servo_ms(Sf):
    d.use(getattr(Sf, "kind", "MG92B")); SV = d.SV; a, L, W = SV["A"], SV["L"], SV["W"]
    return [box(Sf, (-a, -W / 2, SV["BOT"]), (L - a, W / 2, SV["TOP"]), C_SERVO),
            box(Sf, (-a - 4.6, -W / 2, -14.0), (L - a + 4.6, W / 2, -11.5), C_SERVO),
            prism(Sf.o, Sf.R[:, 2], 2.4, SV["TOP"], 0.0, C_SPLINE)]


def horn_ms(Sf, crank=False):
    h = d.HORN; reach = 6.5
    ms = [prism(Sf.o, Sf.R[:, 2], h["hub_r"], h["z0"], h["z1"] + 1.2, C_HORN)]
    arms = [((0, -h["w_out"] / 2), (reach * (2.2 if crank else 1), h["w_out"] / 2))] if crank else \
        [((-reach, -h["w_out"] / 2), (reach, h["w_out"] / 2)), ((-h["w_out"] / 2, -reach), (h["w_out"] / 2, reach))]
    for (x0, y0), (x1, y1) in arms:
        ms.append(box(Sf, (x0, y0, h["z0"]), (x1, y1, h["z1"]), C_HORN))
    return ms


def screws_ms(Sf):
    ms = []
    for p in gb.lid_screws(getattr(Sf, "kind", "MG92B")):
        o = Sf.world(p); n = Sf.R[:, 1]
        ms += [prism(o, n, 0.95, -5.0, 3.0, C_SCREW, 10), prism(o, n, 1.9, 3.0, 4.6, C_SCREW, 14)]
    return ms


def moved(ms, v):
    return [(V + v, F, c) for V, F, c in ms]


def servo_frames(l):
    return [s["S"] for s in gb.SERVOS.values() if s["host"] == l] + ([a["S"] for a in gb.ANK] if l == "left_knee_link" else [])


def host_ms(l, skip_lids=(), lid_off=None):
    """Host link pieces; lids in skip_lids left out, or moved by lid_off[i] (vector)."""
    ms = []
    for k, (V, F) in pieces(l).items():
        if k.startswith("lid"):
            i = int(k[3:]) - 1
            if i in skip_lids: continue
            off = lid_off.get(i, 0) if lid_off else 0
            ms.append((V + off, F, C_LID if lid_off and i in lid_off else C_BODY))
        else:
            ms.append((V, F, C_BODY if l != "head" else (52, 52, 56)))
    return ms


def lid_piece(l, i):
    V, F = pieces(l)[f"lid{i + 1}"]
    return (V, F, C_LID)


# ------------------------------------------------------------------ camera + transparent render
def fit_camera(ms_all, vdir, W, H, margin=0.08, max_scale=None):
    vdir = np.asarray(vdir, float); vdir /= np.linalg.norm(vdir)
    P = np.concatenate([m[0] for m in ms_all])
    c0 = P.mean(0); eye = c0 + vdir * 1000
    r, u, f, _ = look(eye, c0)
    x, y = P @ r, P @ u
    sc = min(W * (1 - 2 * margin) / (x.max() - x.min()), H * (1 - 2 * margin) / (y.max() - y.min()))
    if max_scale: sc = min(sc, max_scale)
    cx, cy = (x.max() + x.min()) / 2, (y.max() + y.min()) / 2
    tgt = c0 + r * (cx - c0 @ r) + u * (cy - c0 @ u)
    return dict(eye=tgt + vdir * 1000, target=tgt, scale=sc, W=W, H=H)


def project(cam, p):
    r, u, f, e = look(cam["eye"], cam["target"])
    dp = np.asarray(p, float) - e
    return (dp @ r) * cam["scale"] + cam["W"] / 2, cam["H"] / 2 - (dp @ u) * cam["scale"]


def shoot(ms, cam, ss=2):
    """Transparent render by difference matting: once on black, once on white."""
    ims = []
    for bg in ((0, 0, 0), (1, 1, 1)):
        render(ms, "/tmp/_g.png", eye=cam["eye"], target=cam["target"], scale=cam["scale"] * ss, W=cam["W"] * ss, H=cam["H"] * ss, bg=bg)
        ims.append(np.asarray(Image.open("/tmp/_g.png").convert("RGB")).astype(np.float32))
    kb, kw = ims
    alpha = np.clip(1.0 - (kw - kb).mean(-1) / 255.0, 0, 1)
    pre = np.clip(kb, 0, 255)                       # = alpha * colour
    rgba = np.dstack([pre, alpha * 255]).astype(np.uint8)
    return Image.fromarray(rgba, "RGBa").resize((cam["W"], cam["H"]), Image.LANCZOS).convert("RGBA")


def ease(t):
    t = min(max(t, 0.0), 1.0); return t * t * (3 - 2 * t)


# ------------------------------------------------------------------ per-joint assembly animations
NF, COLS, ROWS = 48, 8, 6
PH = dict(servo=(3, 15), lid=(15, 24), screws=(24, 32), horn=(33, 44))
OFF = dict(servo=42.0, lid=28.0, screws=18.0, horn=30.0)
JOINTS = {   # id: (servo keys, title, driven part shown?)
    "hip_pitch": (["left_hip_pitch"], "Hip pitch", True),
    "hip_roll": (["left_hip_roll"], "Hip roll", True),
    "hip_yaw": (["left_hip_yaw"], "Hip yaw", True),
    "knee": (["left_knee"], "Knee", True),
    "ankle": (["ankle_outer", "ankle_inner"], "Ankle (two crank servos)", False),
    "waist": (["waist_yaw"], "Waist", False),
    "shoulder_pitch": (["left_shoulder_pitch"], "Shoulder pitch", False),
    "shoulder_roll": (["left_shoulder_roll"], "Shoulder roll", True),
    "shoulder_yaw": (["left_shoulder_yaw"], "Shoulder yaw", True),
    "elbow": (["left_elbow"], "Elbow", True),
}
SERVO_TYPE = {"hip_pitch": "MG92B", "hip_roll": "MG92B", "hip_yaw": "MG92B", "knee": "MG92B", "ankle": "2 × MG92B",
              "waist": "MG92B", "shoulder_pitch": "MG92B", "shoulder_roll": "MG90S", "shoulder_yaw": "MG90S", "elbow": "MG90S"}
NICE = {"pelvis": "pelvis", "torso": "torso", "left_hip_pitch_link": "hip pitch link", "left_hip_roll_link": "hip roll link",
        "left_hip_yaw_link": "thigh", "left_knee_link": "calf", "left_shoulder_pitch_link": "shoulder block",
        "left_shoulder_roll_link": "shoulder roll link", "left_shoulder_yaw_link": "upper arm", "left_elbow": "forearm",
        "left_ankle_roll_link": "foot", "left_ankle_pitch_link": "ankle cross", "head": "head"}


def joint_items(jid):
    keys = JOINTS[jid][0]
    if jid == "ankle":
        return [dict(S=a["S"], host="left_knee_link", other=None, lid=i) for i, a in enumerate(gb.ANK)]
    out = []
    for k in keys:
        s = gb.SERVOS[k]; host = s["host"]
        lid = [i for i, Sf in enumerate(servo_frames(host)) if Sf is s["S"]][0]
        out.append(dict(S=s["S"], host=host, other=s["other"], lid=lid))
    return out


def anim_scene(jid, f):
    items = joint_items(jid); show_driven = JOINTS[jid][2]; host = items[0]["host"]
    lids = {it["lid"] for it in items}
    ms = [(V, F, (C_BODY + (150,)) if c == C_BODY else c) for V, F, c in host_ms(host, skip_lids=lids)]   # see-through host
    for it in items:
        Sf = it["S"]; n, a = Sf.R[:, 1], Sf.R[:, 2]
        def off(ph): t = ease((f - PH[ph][0]) / (PH[ph][1] - PH[ph][0])); return (1 - t) * OFF[ph]
        ms += moved(servo_ms(Sf), n * off("servo"))
        if f >= PH["lid"][0] - 1:
            ms.append(moved([lid_piece(host, it["lid"])], n * off("lid"))[0])
        if f >= PH["screws"][0] - 1:
            ms += moved(screws_ms(Sf), n * off("screws"))
        hv = a * off("horn")
        if f >= PH["horn"][0] - 1:
            ms += moved(horn_ms(Sf, crank=(jid == "ankle")), hv)
            if show_driven and it["other"]:
                ms += [(V + hv, F, C_DRIVEN) for V, F in pieces(it["other"]).values()]
    return ms


def anim_extent(jid):
    """Geometry at the start and end of each move, for framing."""
    items = joint_items(jid); host = items[0]["host"]; ms = host_ms(host)
    for it in items:
        Sf = it["S"]; n, a = Sf.R[:, 1], Sf.R[:, 2]
        ms += moved(servo_ms(Sf), n * OFF["servo"]) + moved([lid_piece(host, it["lid"])], n * OFF["lid"])
        if JOINTS[jid][2] and it["other"]:
            for V, F in pieces(it["other"]).values():
                ms += [(V, F, C_DRIVEN), (V + a * OFF["horn"], F, C_DRIVEN)]
        ms += moved(horn_ms(Sf), a * OFF["horn"])
    return ms


def clip_near(ms, c, r=80.0):
    out = []
    for V, F, col in ms:
        keep = np.linalg.norm(V - c, axis=1) < r
        if keep.any(): out.append((V[keep], F[:0], col))
    return out


def anim_view(jid):
    it = joint_items(jid)[0]; n, a = it["S"].R[:, 1], it["S"].R[:, 2]
    x = it["S"].R[:, 0]
    v = 0.8 * n + 0.55 * a + 0.75 * x + np.array([0.15, 0.1, 0.3])   # oblique, so moves along n and a both show
    if jid == "ankle": v = np.array([-1.0, 0.25, 0.3])          # from behind the calf, where the lids are
    return v


def make_anim(jid, W=480, H=400):
    its = joint_items(jid)
    c = np.mean([it["S"].world(((d.SV["L"] / 2 - d.SV["A"]), 0, (d.SV["BOT"] + d.SV["TOP"]) / 2)) for it in its], 0)
    cam = fit_camera(clip_near(anim_extent(jid), c, 85.0 if jid == "ankle" else 70.0), anim_view(jid), W, H, margin=0.04, max_scale=6.5)
    sheet = Image.new("RGBA", (W * COLS, H * ROWS), (0, 0, 0, 0))
    for f in range(NF):
        im = shoot(anim_scene(jid, f), cam)
        sheet.paste(im, ((f % COLS) * W, (f // COLS) * H))
    p = os.path.join(OUT, f"anim_{jid}.webp"); sheet.save(p, "WEBP", quality=82, method=6)
    return dict(id=jid, title=JOINTS[jid][1], servo=SERVO_TYPE[jid], sheet=f"anim_{jid}.webp", w=W, h=H, cols=COLS, rows=ROWS, frames=NF)


# ------------------------------------------------------------------ hero image with joint targets
HERO_Q = {"left_shoulder_roll": 20, "right_shoulder_roll": -20, "left_elbow": 75, "right_elbow": 75}


def joint_of(key):
    k = key.replace("left_", "").replace("right_", "")
    return {"waist_yaw": "waist"}.get(k, k)


def make_hero(W=900, H=1260):
    T = fk(HERO_Q); ms = scene(HERO_Q) + rods(HERO_Q)
    ms = [(V, F, (52, 52, 56) if c == DARK else c) for V, F, c in ms]
    cam = fit_camera(ms, (520, 250, 140), W, H, margin=0.03)
    shoot(ms, cam).save(os.path.join(OUT, "hero.webp"), "WEBP", quality=88, method=6)
    pts = []
    for k, s in gb.SERVOS.items():
        side = "left" if k.startswith("left") else ("right" if k.startswith("right") else "centre")
        Sf = s["S"]; p = apply(T[s["host"]], Sf.world(((d.SV["L"] / 2 - d.SV["A"]), 0, (d.SV["BOT"] + d.SV["TOP"]) / 2))[None])[0]
        x, y = project(cam, p); pts.append(dict(joint=joint_of(k), side=side, x=round(100 * x / W, 2), y=round(100 * y / H, 2)))
    for side, mir in (("left", 1), ("right", -1)):
        c = np.mean([a["S"].world(((d.SV["L"] / 2 - d.SV["A"]), 0, (d.SV["BOT"] + d.SV["TOP"]) / 2)) for a in gb.ANK], 0)
        p = apply(T[f"{side}_knee_link"], (c * (MIR if mir < 0 else 1))[None])[0]
        x, y = project(cam, p); pts.append(dict(joint="ankle", side=side, x=round(100 * x / W, 2), y=round(100 * y / H, 2)))
    return dict(img="hero.webp", w=W, h=H, points=pts)


# ------------------------------------------------------------------ each part, servos in place, lids off
PARTS = ["pelvis", "torso", "left_hip_pitch_link", "left_hip_roll_link", "left_hip_yaw_link", "left_knee_link",
         "left_ankle_roll_link", "left_shoulder_pitch_link", "left_shoulder_roll_link", "left_shoulder_yaw_link", "left_elbow", "head"]


def servo_label(key):
    return {"ankle_outer": "outer ankle crank", "ankle_inner": "inner ankle crank"}.get(key, joint_of(key).replace("_", " "))


def make_part(l, W=520, H=440):
    ms, marks = [], []
    hosted = [(k, s["S"]) for k, s in gb.SERVOS.items() if s["host"] == l]
    if l == "left_knee_link": hosted += [("ankle_outer", gb.ANK[0]["S"]), ("ankle_inner", gb.ANK[1]["S"])]
    lid_of = {i: Sf for i, Sf in enumerate(servo_frames(l))}
    if l == "torso":
        V, F = pieces("torso")["back"]; ms.append((V, F, C_BODY))          # cover off
    else:
        ms += host_ms(l, lid_off={i: Sf.R[:, 1] * 16 for i, Sf in lid_of.items()})
    for k, Sf in hosted: ms += servo_ms(Sf)
    if l == "left_ankle_roll_link":
        ms += [(V, F, (60, 60, 66)) for V, F in pieces("left_ankle_pitch_link").values()]
    if l == "torso":
        TT = gb.TORSO; cols = dict(pca=(40, 90, 200), promini=(20, 140, 120), imu=(150, 60, 170), pca_plugs=(30, 30, 30), battery=(220, 180, 40), ubec=(200, 60, 50))
        from sdf import Frame
        Wf = Frame()
        for k, m in TT["mounts"].items():
            (sy, sz), (cy, cz) = m["size"], m["centre"]; x = m["face"] + m["dir"] * 1.5
            ms.append(box(Wf, (x - 1.5, cy - sy / 2, cz - sz / 2), (x + 1.5, cy + sy / 2, cz + sz / 2), cols[k]))
        for k, (c, dd) in TT["keep"].items():
            ms.append(box(Wf, np.array(c) - np.array(dd) / 2, np.array(c) + np.array(dd) / 2, cols[k]))
    vdir = {"pelvis": (300, 320, 200), "torso": (420, 200, 120), "head": (500, 250, 200)}.get(l)
    if vdir is None:
        Sf0 = hosted[0][1] if hosted else None
        vdir = (Sf0.R[:, 1] + 0.5 * Sf0.R[:, 2] + np.array([0.3, 0.1, 0.35])) if Sf0 is not None else np.array([400, 300, 150])
    cam = fit_camera(ms, vdir, W, H, margin=0.07, max_scale=7.0)
    shoot(ms, cam).save(os.path.join(OUT, f"part_{l.replace('left_', '')}.webp"), "WEBP", quality=86, method=6)
    for k, Sf in hosted:
        c = Sf.world(((d.SV["L"] / 2 - d.SV["A"]), 0, (d.SV["BOT"] + d.SV["TOP"]) / 2))
        x, y = project(cam, c); marks.append(dict(kind="servo", label=servo_label(k), joint="ankle" if k.startswith("ankle") else joint_of(k),
                                                 x=round(100 * x / W, 2), y=round(100 * y / H, 2)))
    for k, s in gb.SERVOS.items():
        if s["other"] == l:
            x, y = project(cam, s["axis_pt"])
            marks.append(dict(kind="socket", label=f"horn socket: {servo_label(k)}", joint=joint_of(k), x=round(100 * x / W, 2), y=round(100 * y / H, 2)))
    if l == "left_ankle_roll_link":
        for a, lab in zip(gb.ANK, ("heel stud: outer rod (86 mm)", "heel stud: inner rod (41 mm)")):
            x, y = project(cam, gb.heel_stud(a)); marks.append(dict(kind="socket", label=lab, joint="ankle", x=round(100 * x / W, 2), y=round(100 * y / H, 2)))
    if l == "torso":
        for k, lab in (("pca", "PCA9685 servo driver"), ("battery", "2S 300 mAh LiPo"), ("ubec", "6 V UBEC")):
            c = TT["mounts"][k]["centre"] if k in TT["mounts"] else None
            p = (np.array([TT["mounts"][k]["face"] + 2, *c]) if c else np.array(TT["keep"][k][0]))
            x, y = project(cam, p); marks.append(dict(kind="board", label=lab, x=round(100 * x / W, 2), y=round(100 * y / H, 2)))
    for _ in range(30):
        for i in range(len(marks)):
            for j in range(i + 1, len(marks)):
                dx = marks[j]["x"] - marks[i]["x"]; dy = (marks[j]["y"] - marks[i]["y"]) * H / W
                dd = (dx * dx + dy * dy) ** 0.5
                if dd < 6.0:
                    ux, uy = (dx / dd, dy / dd) if dd > 1e-6 else (1.0, 0.0); push = (6.0 - dd) / 2
                    marks[i]["x"] -= ux * push; marks[j]["x"] += ux * push; marks[i]["y"] -= uy * push * W / H; marks[j]["y"] += uy * push * W / H
    for m in marks: m["x"], m["y"] = round(min(max(m["x"], 3), 97), 2), round(min(max(m["y"], 3), 97), 2)
    return dict(id=l.replace("left_", ""), name=NICE[l], img=f"part_{l.replace('left_', '')}.webp", w=W, h=H,
                mirrored=l.startswith("left_"), marks=marks)


if __name__ == "__main__":
    which = sys.argv[2:] or ["hero", "parts", "anims"]
    data = {}
    if "hero" in which: data["hero"] = make_hero(); print("hero")
    if "parts" in which: data["parts"] = [make_part(l) for l in PARTS]; print("parts")
    if "anims" in which:
        data["anims"] = {}
        for j in JOINTS: data["anims"][j] = make_anim(j); print("anim", j, flush=True)
    data["steps"] = [dict(f0=0, f1=PH["servo"][1], text="Servo drops into its pocket; the lead leaves through the slot at the spline end"),
                     dict(f0=PH["lid"][0], f1=PH["lid"][1], text="Lid goes on"),
                     dict(f0=PH["screws"][0], f1=PH["screws"][1], text="2 × M2 × 8 screws through the lid"),
                     dict(f0=PH["horn"][0], f1=NF - 1, text="Horn and the driven part push onto the spline at zero")]
    jp = os.path.join(OUT, "data.json")
    old = json.load(open(jp)) if os.path.exists(jp) else {}
    old.update(data); json.dump(old, open(jp, "w"), indent=1)
    print("done")
