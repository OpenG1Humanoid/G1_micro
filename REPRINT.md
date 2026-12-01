# G1 micro — reprint set (pelvis, hips, thighs, arms, chest lettering)

Replaces the earlier pelvis-only set. Print these 27 files; keep everything else you have printed.

## Must reprint (the servos physically don't fit or collide in the printed parts)
| Part | Files | Why |
|---|---|---|
| Pelvis | pelvis_body, pelvis_lid1, lid2, lid3 | The two hip pitch servos overlapped by ~7 mm. Now 5 mm wider each side. |
| Hip pitch links (L+R) | *_hip_pitch_link_body, *_lid1 | In the printed ones the hip roll servo touches the hip pitch servo (no wall between). The hip roll servo now sits turned in its pocket. |
| Thighs (L+R) | *_hip_yaw_link_body, *_lid2 (knee lid) | The upper ankle servo in the calf runs 3.5 mm into the printed thigh at every knee angle. |
| Shoulder blocks (L+R) | *_shoulder_pitch_link_body, *_lid1, *_lid2 | Pitch and roll servos overlapped. Block stretched 27 mm outwards. |
| Shoulder roll links (L+R) | *_shoulder_roll_link_body | Moved out with the stretch; the printed ones rub the new roll servo by ~1.2 mm. |
| Upper arms (L+R) | *_shoulder_yaw_link_body, *_lid1, *_lid2 | Yaw and elbow servos overlapped. Upper arm 13 mm longer. |

## Your request
| torso_cover | The shrunken Unitree logo replaced with raised "G1 MICRO" lettering. The printed back fits the new cover. |

## Keep (checked against the new parts through every joint range)
Torso back, head and brows, hip roll links, calves and calf lids, ankle crosses, feet, thigh lid1, forearms.
- Printed forearms: fine, but stop the elbow at -45 deg (they touch the new upper arm only when folded tighter than that).

## Servos
Same servos, same pockets. The hip roll, shoulder pitch, shoulder roll, shoulder yaw and elbow servos sit turned
in their new pockets compared with before; just follow the pocket and lid. All horns are where they were.

## Checks on the full robot
- No servo overlaps another servo or any neighbouring part, anywhere in the joint ranges.
- All 10 working poses clear, plus arms straight down (now clear without shoulder roll).
- All 45 pieces watertight, single shells. Electronics bay still fits everything.
