"""Write g1micro-data.js for the web guide from renders/web/data.json plus joint notes."""
import json, sys, os
SRC = sys.argv[1]; DST = sys.argv[2]
d = json.load(open(os.path.join(SRC, "data.json")))
TORSO_STEPS = ["Servo drops into its pocket, spline end first; the lead goes out through the slot at the spline end", "Lid goes on", "2 × M2 × 8 screws through the lid",
               "Horn screws into the socket on the torso; the torso pushes onto the spline at zero"]
info = {
    "waist": dict(title="Waist", servo="MG92B", host="pelvis", lid="pelvis lid2", driven="torso", range="−90 … 90°",
                  steps=TORSO_STEPS, note="The waist servo stands upright out of the top of the pelvis, case running across the body. Its horn goes into the socket under the torso: centre the servo, then push the horn on at the spline tooth that lines up with the socket."),
    "hip_pitch": dict(title="Hip pitch", servo="MG92B", host="pelvis", lid="pelvis lid1 (left) / lid3 (right)", driven="hip pitch link", range="−130 … 90°",
                      note="Both hip pitch servos live in the pelvis, spline facing out towards the leg. The two MG92B cases sit back to back across the middle, so the pelvis is the G1 pelvis widened by 9 mm each side. Centre the servo, then push the horn on at the tooth that lines up with the socket."),
    "hip_roll": dict(title="Hip roll", servo="MG92B", host="hip pitch link", lid="lid1", driven="hip roll link (top socket)", range="−25 … 90° (left)"),
    "hip_yaw": dict(title="Hip yaw", servo="MG92B", host="thigh", lid="thigh lid1", driven="hip roll link (bottom socket)", range="−90 … 90°",
                    note="The hip roll link has two horn sockets: hip roll from above, hip yaw from below."),
    "knee": dict(title="Knee", servo="MG92B", host="thigh", lid="thigh lid2", driven="calf", range="−5 … 140°",
                 note="Walk with the knee fairly straight: a 20° single-leg bend is close to an MG92B's stall torque."),
    "ankle": dict(title="Ankle", servo="MG92B", pair=True, host="calf", lid="calf lid1 (outer) + lid2 (inner)", driven="foot, via push rods",
                  range="pitch −45 … 30°, roll ±15°",
                  steps=["Both crank servos drop into the calf, leads out of the slots at the spline end", "Lids go on", "2 × M2 × 8 screws per lid",
                         "Single-arm crank horns onto the splines; then the 86 mm (outer) and 41 mm (inner) rods to the heel studs"],
                  note="Both cranks the same way pitch the foot; opposite ways roll it."),
    "shoulder_pitch": dict(title="Shoulder pitch", servo="MG92B", host="shoulder block", lid="lid1", driven="torso (side socket)", range="−175 … 120°",
                           steps=TORSO_STEPS, note="The whole arm hangs from this servo: its horn goes into the socket on the side of the torso."),
    "shoulder_roll": dict(title="Shoulder roll", servo="MG90S", host="shoulder block", lid="lid2", driven="shoulder roll link (top socket)", range="−20 … 120° (left)",
                          note="The shoulder block is the G1 block stretched 30.5 mm outwards so the pitch and roll servos each get their own pocket."),
    "shoulder_yaw": dict(title="Shoulder yaw", servo="MG90S", host="upper arm", lid="lid1", driven="shoulder roll link (bottom socket)", range="−120 … 120°",
                         note="The upper arm is the G1 upper arm made 15 mm longer so the yaw and elbow servos each get their own pocket."),
    "elbow": dict(title="Elbow", servo="MG90S", host="upper arm", lid="lid2", driven="forearm + hand", range="−50 … 120° (fully folded the forearm would pinch the shoulder yaw lead)",
                  note="The G1's elbow zero is a 90° bend, so the centred servo has the forearm pointing forward."),
}
partNotes = {
    "torso": "Cover removed. Blue: PCA9685 upright on the back wall; black: its servo plugs; yellow: 2S 300 mAh LiPo; red: 6 V UBEC; green and purple: Pro Mini and IMU on the cover.",
    "ankle_roll_link": "The foot has no servo. The dark ankle cross pins to the calf and the foot with 2 × M2 × 12; the push rods clip onto the two heel studs.",
    "head": "No servos. Glue the dome onto the top of the torso, then the two brows.",
}
# left/right on the one-off parts that carry a pair
for p in d["parts"]:
    seen = {}
    for m in p["marks"]:
        seen.setdefault(m["label"], []).append(m)
    for lab, ms in seen.items():
        if len(ms) == 2:
            ms[0]["label"] += " (left)"; ms[1]["label"] += " (right)"
# push hero markers that sit on top of each other apart
h = d["hero"]; pts = h["points"]; asp = h["h"] / h["w"]
for _ in range(40):
    for i in range(len(pts)):
        for j in range(i + 1, len(pts)):
            dx = pts[j]["x"] - pts[i]["x"]; dy = (pts[j]["y"] - pts[i]["y"]) * asp
            dd = (dx * dx + dy * dy) ** 0.5
            if dd < 4.2:
                ux, uy = (dx / dd, dy / dd) if dd > 1e-6 else (1.0, 0.0); push = (4.2 - dd) / 2
                pts[i]["x"] -= ux * push; pts[j]["x"] += ux * push; pts[i]["y"] -= uy * push / asp; pts[j]["y"] += uy * push / asp
for q in pts: q["x"], q["y"] = round(q["x"], 2), round(q["y"], 2)
out = dict(hero=d["hero"], parts=d["parts"], anims=d["anims"], steps=d["steps"], info=info, partNotes=partNotes)
open(DST, "w").write("window.G1M = " + json.dumps(out, ensure_ascii=False) + ";\n")
print("wrote", DST, os.path.getsize(DST))
