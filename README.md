# G1 micro: the G1 parts, shrunk and edited for micro servos

These are **the Unitree G1 parts scaled to 0.35** (about 45 cm tall) with your **OpenG1 dome head** on top. Each part is edited only where a micro servo has to go in. No shapes are invented.

- **Source parts:** the official G1 meshes `g1_23dof_rev_1_0` from `unitree_ros`. They are the same shapes your OpenG1 links are cut from, but without the large-actuator cut-outs.
- **Head:** your `head/` frame and panels from the OpenG1 repo, as one solid dome. The torso top is cut out so it sits on it; glue it on. Your two brows are separate small parts (`head_brow_left/right`), as in your design.
- **Kinematics:** taken straight from the G1 URDF and scaled. Joint names, zero pose and signs are G1's, so G1 / G1_tele poses map one-to-one. The elbow's 0 is the G1 elbow's 0, which is a 90° bend.

![vs G1](renders/01_g1_micro_vs_g1.png)

## What was changed on the G1 parts (and nothing else)
1. **Servo pocket.** Each servo sits in a pocket inside the G1 part that holds it ("host"). Where the servo is bigger than the part at this scale, the part gets a **bulge just big enough to cover it**: a 1.2 mm wall around the case, blended into the G1 surface.
2. **Horn socket.** The servo's output axis is the G1 joint axis. The part on the other side of the joint gets a socket shaped like the cross horn (arms snipped to 13 mm tip-to-tip). It also gets a hole for the centre screw and two pilot holes for small horn screws. Where the G1 part had no material at the horn, a small boss is added.
3. **Clearance at the joints.** The G1 display meshes overlap each other at some joints (shoulder, knee), so they can't be printed as-is. Each driven part is trimmed where its neighbour sweeps past it through the joint range, near the joint only. The dome head has the torso top cut out so it sits on it.
4. **A lid over every servo.** The G1 shell is cut along the servo's middle plane. The lid comes off, the servo drops in, and the lid goes back on with 2 × M2 screws.
5. **Ankles work like the real G1's.** The G1 ankle is too small for servos, and the G1 doesn't put motors there either.
   - Two servos sit in the **calf** (upper and lower), each with a horn crank.
   - **Push rods** run down behind the calf to two studs on the **heel**: 86 mm outer, 41 mm inner, studs 8 mm behind the ankle axis.
   - The G1 ankle cross is **passive** on two M2 pins.
   - Both cranks turning the same way gives **pitch**; turning opposite ways gives **roll**.
6. **The torso is hollow and comes apart.** The G1 torso is now a 2 mm skin that follows the G1 outside exactly, with a front cover that comes off. Inside is the electronics bay (see below). The G1's Unitree chest logo is left off (at this scale it turned into a smudge); the cover carries raised **G1 MICRO** lettering in its place.
7. **Three G1 parts are stretched so two servos fit.** At 0.35 two servos can't share some G1 parts, because their joint axes cross inside the part. Those parts are split across the crossing and the two halves moved apart, so each half keeps the G1 shape with a straight band between:
   - **Pelvis:** 9 mm wider each side (the two hip pitch servos sit back to back across the middle). The legs sit 9 mm further out.
   - **Shoulder block:** 30.5 mm longer outwards (shoulder pitch + roll servos). The arms sit 30.5 mm further out.
   - **Upper arm:** 15 mm longer (shoulder yaw + elbow servos).
8. **Servos are kept clear of the neighbouring parts.** Every part is trimmed where a servo housed in the next part sits or swings past, through that joint's range.

![lids](renders/03_lids.png)
![ankle](renders/04_ankle.png)

## Where the servos are
| Joint (G1 name) | Servo lives in | Drives (horn socket in) | Range used (°) |
|---|---|---|---|
| hip_pitch | pelvis | hip_pitch_link | −130 … 90 |
| hip_roll | hip_pitch_link | hip_roll_link | −25 … 90 (left) |
| hip_yaw | hip_yaw_link (thigh) | hip_roll_link | −90 … 90 |
| knee | hip_yaw_link (thigh) | knee_link (calf) | −5 … 140 |
| ankle pitch + roll | 2 crank servos in knee_link (calf) | foot via push rods | −45 … 30 / ±15 |
| waist_yaw | pelvis | torso | −90 … 90 |
| shoulder_pitch | shoulder_pitch_link | torso | −175 … 120 |
| shoulder_roll | shoulder_pitch_link | shoulder_roll_link | −20 … 120 (left) |
| shoulder_yaw | shoulder_yaw_link | shoulder_roll_link | −120 … 120 |
| elbow | shoulder_yaw_link | elbow (forearm + hand) | −50 … 120 |

That's 21 servos. There are no wrist joints: the G1 wrist roll link and rubber hand are fused to the forearm.

**Where the bulges are.** These are the places the servo didn't fit inside the G1 part at 0.35:
- the stretched shoulder block (two servos)
- the stretched upper arm (two servos)
- the knee side of the thigh
- the calf (the two ankle servos sit only about 40 % inside the G1 calf)
- the waist, where the servo stands up out of the pelvis into the gap below the torso

Everything else is the plain G1 surface.

## Servos
**Every pocket is sized for its own servo, from the TowerPro datasheets** (`SERVO_TYPES` in `generator/design.py`):

| | MG92B pockets (15) | MG90S pockets (6) |
|---|---|---|
| Servo: bottom to spline top | 35.0 mm | 32.5 mm |
| Servo case | 23.0 × 12.2 mm | 23.0 × 12.4 mm |
| Pocket depth below the spline top | 35.4 mm | 32.9 mm |
| Pocket length × width | 23.6 × 12.6 mm | 23.6 × 12.8 mm |
| Ear slot (below the spline top) | 9.3 – 16.2 mm, 33.6 mm long | same |

Both types share the same top end (round gear tower, spline, ears); the MG92B's alloy middle case is 2.5 mm taller. The servo sits on the pocket floor, so the spline comes out at the joint axis.

![servo pockets](renders/06_servo_pockets.png)

**Cable slots are at the spline end**, where these servos' leads come out, from the pocket floor up 10 mm, running out through the part to open air. The waist servo's slot runs along the floor past the case end and then up beside it to the top of the pelvis, next to the torso's cable holes.

**Print the two fit-test pockets first** (`STL/print/fit_test/servo_pocket_MG92B_*` and `_MG90S_*`): they are cut exactly like the robot's pockets. If your servo drops in, the lid closes and the lead lies in the slot, every pocket of that type will fit.

**With the PCA9685 + Pro Mini electronics (below) the servos must be PWM servos:**
- **MG92B (about 3.5 kg·cm at 6 V):** all leg joints including the 4 ankle cranks, waist, and shoulder pitch (15 servos).
- **MG90S (about 2.2 kg·cm at 6 V):** shoulder roll, shoulder yaw and elbow (6 servos).

The Feetech bus servos (STS3032 4.5 kg·cm legs, SCS0009 arms) are stronger and report their position, which helps with getting up. But they talk on a serial bus, so a PCA9685 can't drive them. To use them instead, drop the PCA9685 and drive the bus from the Pro Mini's serial port through a small half-duplex adapter. Measure your servo against `SERVO_TYPES` in `generator/design.py` first.

**Estimated mass is ~850 g**: ~410 g PLA, ~375 g servos, ~65 g electronics (`parts.md`). Hip-to-knee is 118 mm.

| Single-leg knee bend | Knee torque | Share of MG92B stall | Share of STS3032 stall |
|---|---|---|---|
| 10° | ~1.6 kg·cm | ~45 % | 35 % |
| 20° | ~3.2 kg·cm | ~90 % | ~70 % |

**Walk with the knees fairly straight.** Bent-knee walking will overheat the knee servos, and with MG92Bs even a 20° single-leg bend is near stall. (The figures use the ~850 g STS estimate; MG92B/MG90S are ~90 g lighter in total, which helps a little.) I don't know of a stronger servo in the same 23 × 12 size.

## Electronics bay (torso)
The 45 cm G1 torso is only about 52 mm wide inside at mid-depth, because the G1's side recesses for the upper arms pinch it. A 62.5 mm PCA9685 can't lie across it, so it **stands upright on the back wall**. Positions come from a free-space search of the built torso (`generator/torso_bay.py`, `report/torso_bay.json`), and every part below has 0 % overlap with the plastic.

![torso bay](renders/05_torso_bay.png)

| Part | Where | Held by |
|---|---|---|
| Adafruit PCA9685 (62.5 × 25.4 mm) | back wall, upright, components facing forward | pad with a locating lip, foam tape |
| Servo plugs | beside the PCA9685 on its +y (left) edge | **right-angle headers** (straight headers + plugs need ~27 mm depth and nothing else fits) |
| 2S 300 mAh LiPo (~45 × 30 × 11) | in front of the PCA9685, lying across | foam wedge between it and the cover |
| 6 V ≥ 5 A UBEC (~26 × 16 × 8) | in front of the battery | foam tape |
| Arduino Pro Mini 5 V/16 MHz (33 × 18 mm) | inside of the front cover | pad with a locating lip, foam tape |
| MPU-6050 (GY-521, 21 × 16 mm) | inside of the front cover, under the Pro Mini | pad with a locating lip, foam tape |

- **The cover** is the G1 chest below the shoulders, split at 12 mm in front of the torso centre. It comes off forward with **4 × M2 × 8** into bosses at the side walls.
- **Cable holes:** one 10 mm hole each side of the waist socket for each leg's six leads, and one 9 mm hole in each side behind the shoulder for that arm's four leads. Both pass a servo plug (7.8 × 4.2 mm).
- **What else fits in the space left:** a 2S 200 mAh instead of the 300 mAh. A 2S 450 mAh and a second PCA9685 do not fit.

**Channels:** 21 servos, 16 PCA9685 channels.
- PCA9685 0–11: legs (hip pitch, roll, yaw, knee, two ankle cranks per side)
- PCA9685 12: waist. 13–14: shoulder pitch. 15: spare.
- Pro Mini D3–D8 (Arduino `Servo` library): shoulder roll, shoulder yaw and elbow, both sides.
- I²C on the Pro Mini's A4/A5 pads: PCA9685 (0x40) and MPU-6050 (0x68) on the same bus.

**Power:**
- 2S LiPo → switch → UBEC 6 V → PCA9685 V+ terminal and the + rail of the six Pro Mini servos.
- 2S LiPo → Pro Mini RAW.
- Pro Mini VCC (5 V) → PCA9685 VCC and MPU-6050 VCC. All grounds common.
- Expect minutes of running per charge, not hours. For long posing sessions, feed a 7.4 V bench supply into the battery lead.

**Assembly order:**
1. Solder right-angle headers to the PCA9685.
2. Wire everything, with servo leads through the cable holes.
3. Tape the PCA9685 onto its pad, sliding it down into the lip.
4. Tape the Pro Mini and IMU into the cover.
5. Fit the UBEC and battery.
6. Screw on the cover.

Program the Pro Mini through its FTDI header with the cover off.

## Hardware
- 21 micro servos and their cross horns (arms snipped to 13 mm tip-to-tip)
- 42 × M2 × 8 (lids)
- 42 × M1.6/M2 × 4 self-tappers (horns into the sockets)
- 21 horn centre screws (they come with the servos)
- 4 × M2 rod: two 86 mm, two 41 mm
- 8 × M2 ball links
- 4 × M2 ball studs or M2 × 10 screws (heel)
- 4 × M2 × 12 (ankle cross pins)
- Torso: 4 × M2 × 8 (front cover), double-sided foam tape, a small switch on the battery lead

## Assembling a joint
1. Put the servo in its pocket, lead into the slot at the spline end, and fit the lid (2 × M2 screws).
2. Screw the trimmed cross horn into the socket in the driven G1 part.
3. Centre the servo, then push that part onto the spline at the joint's zero angle, on whichever spline tooth lines the horn up with its socket (trim the last few degrees in software).
4. Fit the horn centre screw through the access hole in the driven part.
5. For an ankle: fit single-arm horns as cranks pointing sideways (outer servo outward, inner servo inward), run the rods with ball links to the heel studs, and pin the cross with the two M2 pins.

## Printing and moulding
- **Printing:** files in `STL/print/` are laid on their largest flat face (usually the lid split face). The outside is the curved G1 surface, so some parts need supports. **Print `STL/print/fit_test` before anything else.**
- **Moulding:** I dropped the strict "every shell straight-pull" rule from the previous version, because you asked for the exact G1 shape. Every body and lid has one flat split face, which makes silicone moulding practical. But the curved G1 outsides need two-part (sometimes three-part) silicone moulds, and I haven't checked them for undercuts. Glue faces are the flat lid faces.

## Files
```
STL/print/        every piece, flat face down: <link>_<body|lidN>.stl, left and right;
                  the torso is torso_back + torso_cover
STL/assembly/     every piece in robot coordinates (zero pose, mm)
g1_micro_assembly.scad   whole robot in OpenSCAD: one slider per G1 joint, show/hide lids
sim/g1_micro.xml  MuJoCo: Unitree's own G1 23-DoF model scaled to 0.35, wrists fixed,
                  micro masses, position actuators with servo torque limits
parts.md          pieces, volumes, estimated mass
report/           mesh checks, pose checks, link masses
renders/
generator/        g1.py (G1 meshes + URDF), place.py (servo placement), g1build.py (edits),
                  g1check.py, g1export.py, g1sim.py, g1render.py, torso_bay.py (what fits in the torso)
```

## Regenerating
```
git clone https://github.com/unitreerobotics/unitree_ros      # G1 meshes + URDF (only robots/g1_description is needed)
export G1_DESCRIPTION=.../unitree_ros/robots/g1_description
export OPENG1_STL=.../humanoid/STL                              # your repo, for the dome head
cd generator
g++ -O3 -o voxelize voxelize.cpp; g++ -O3 -o dist dist.cpp; g++ -O3 -o decimate decimate.cpp; g++ -O3 -o raster raster.cpp
python place.py       # servo placement in the scaled G1 parts (placements.json is included)
python replan.py; python pelvis_pair.py; python replan.py   # only after changing servo sizes: re-place clashing servos
python g1build.py     # edits every left/centre part (~25 min) -> g1_cache/
python g1export.py    # STLs, SCAD, parts.md, masses, sim, fit test
python g1check.py; python servo_fit_check.py; python torso_bay.py; python g1render.py
```
The scale is `S` in `g1build.py` / `place.py`. Servo dimensions, horn and clearances are in `design.py`.

## Checks run
- All pieces are watertight and in one piece (`report/mesh_check.json`).
- **Servo fit** (`report/servo_fit.json`, `generator/servo_fit_check.py`): every pocket in the built parts against the datasheet servo (case, round gear tower, spline, ears, the first 4 mm of lead).
  - Nothing touches the plastic.
  - There is 0.2–0.5 mm of play all round.
  - Every cable slot reaches open air, 2–15 mm from the case end.
- **Servo clearance:** no servo overlaps another servo, in its own part or the parts either side of its joints. No servo touches a neighbouring part anywhere in the joint ranges (closest 0.6 mm; checked case, gear tower and ears).
- **Printed parts you keep** (`report/keep_check_*.json`, `generator/keep_check.py`): the old parts placed in the new robot, every joint next to them moved through its range.
- **Pose checks** (`report/pose_check.json`, G1 joint angles): every part against every other part. All 10 working poses are clear:
  - zero pose, arms down, squat, T-pose, arms up, arms forward, walking sway, a step, a waist + hip turn, and push-up arms
- **Torso bay** (`report/torso_bay.json`): every board and loose part above checked against the built torso, 0 % overlap.
- **Limits to know:**
  - **Arms straight down** now clear the hips without shoulder roll (the arms sit further out).
  - **Arms straight up:** this needs about 50° of shoulder roll to clear your wide dome head.
  - **Elbow:** −50 … 120°. Folded further, the forearm pinches the shoulder yaw servo's lead. With the forearms from the first print, stop at −45°.

## Not yet verified
- **Printed so far:** the first version, which has been printed and partly assembled. This version sizes every pocket to the real servos and moves the cable slots to the spline end. `REPRINT.md` lists what to reprint and what to keep.
- **The sim model has not been loaded in MuJoCo here.** It is Unitree's model with lengths, masses and actuators changed. It models the ankle as direct pitch/roll joints, the same way Unitree's own model treats the real G1's rod ankle.
- **Servo sizes are datasheet sizes, not measured here.** Datasheets for these servos disagree by a few tenths of a millimetre, so the pockets take the largest value plus clearance. The fit-test pockets are there to confirm this on your servos before printing the robot.
- **Electronics:** board and battery sizes are datasheet sizes. Your UBEC and battery may differ; change `TORSO` in `generator/g1build.py` and rerun `torso_bay.py`. The wiring has not been routed in CAD, and the bay is tight.
