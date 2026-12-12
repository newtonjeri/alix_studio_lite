# A wrist-camera look that sees the commode's front (10 Dec 2026)

The plan: the right wrist's D435 reads where the commode stands, and that reading is fed back to the UGV so it can
correct both of its errors (where it chose to stand, and how far it missed that). For this the camera must see the
commode's front section whole. Inspection pose 4, as S2's INSPECT runs it, does not (see
`../2026-12-10_pose4_tip_check/`).

Tool: `tools/front_look.py`, offline (robot model and commode model, no robot, no camera). Settings, easy to edit:
`Resources/Calibration/front_look.json` (the looks, the left arm, the camera mount correction, the glove, the commode
offsets to cover). Run with the system Python (it needs OpenCV and trimesh):

    PYTHONPATH=src /usr/bin/python3 tools/front_look.py check                       # every look in the settings
    PYTHONPATH=src /usr/bin/python3 tools/front_look.py check --frame <check record> # a lab frame, its own arm states
    PYTHONPATH=src /usr/bin/python3 tools/front_look.py search --look inspection_pose_4

## Results

A look passes when both halves of the commode's front edge (the robot's left and right of the middle) are seen by both
of the D435's imagers, for every commode place within ±20 mm in x and y and ±2°, and the right arm stays 50 mm or more
clear of the commode.

| Look | Front edge seen (worst case) | Arm clear | Camera off 3° or 20 mm (worst) | Collision check |
|---|---|---|---|---|
| inspection_pose_4, pole 50 (INSPECT as run) | 0 % (right half under the glove) | 90 mm | not run | clear |
| **front_look: inspection_pose_4, pole 200, J6 +20° (60 to 80)** | **100 %** | **238 mm** | **89 %** | **clear** |
| inspection_pose_4, pole 150, J6 +20° | 100 % | 190 mm | 78 % | clear |
| inspection_pose_4, J4 −20°, J6 +30° | 100 % | 146 mm | not run | clear |
| inspection_pose_1, pole 150 (unchanged) | 100 % | 312 mm | 52 % | clear |

- The pole alone does not help: pose 4 at any pole from 50 to 250 mm sees 0 % of the right half. Turning J6 is what
  takes the glove out of the view.
- Pose 1 sees the whole front as it stands (confirmed on the real 13 Nov frame below), but the front lies near the
  image's top-left corner, so a 3° camera error loses up to half of it.
- The proposed look is pose 4 at pole 200, which the lab already uses for Open the lid's first look, with one joint
  changed.
- Collision check: Lite's own check (both arms, the project's measured room, the commode with its lid closed), on the
  move from pose 4 to each look (`collision_check_candidates.py`).
- No look here sees the bowl's front face (the surface facing the robot). Every camera here is above the commode,
  past its front tip. The front edge seen from above gives x and y; the turn comes from the edge's shape.

## Checked against the lab

The model was checked against two lab frames from 13 Nov (`real_frame_*.png`: the model's front edge drawn on the
real depth, green seen, red hidden):

- Pose 4, pole 50 (INSPECT): the model's camera equals the recorded camera, and the depth on the commode is 1.8 mm
  apart (median). The left half is seen and the right half is lost under the glove and its stereo shadow, as in the
  real frame.
- Pose 1, pole 150 (Close the lid's end check): the whole front edge is seen, and the model's edge lies on the real
  edge.

## Checked in Isaac Sim

As an independent check, Isaac Sim rendered the three looks. It used ALIX's `isaac_camera_server.py` of 2 Nov, the same
URDF, the commode at its scene place and ten places within ±20 mm and ±2°. The edge was judged on Isaac's depth with
the tool's rule (`isaac_check.py`, `isaac/`). Isaac's camera was where Lite's model puts it, to 0.0 mm. Isaac renders
the colour camera, 69° wide, against the depth camera's 87°, and has no stereo shadow. So it checks framing and line of
sight.

| Look | Left half seen | Right half seen |
|---|---|---|
| inspection_pose_4, pole 50 | 70 to 100 % | 0 to 48 % (under the hand) |
| front_look | 74 to 96 % | 100 % at every place |
| inspection_pose_1 | 22 to 100 % | 68 to 100 % |

- front_look: the whole front arc is in view and clear of the hand at every place (`isaac/isaac_front_look.png`). The
  left-half shortfall is the far end of the left side, outside the colour camera's narrower frame (3 of 27 points at
  the scene place). The depth camera covers it, so the reading should use the native depth image, not depth aligned
  to the colour camera.
- inspection_pose_1: the arc runs along the image's left edge and is cut at several places. Its framing is marginal,
  as the mount test above showed.

## At the UGV team's nudge limit (10 Dec)

The UGV team's feedback limits a nudge to 30 mm and 3 deg, so the 3 x 3 x 3 grid was run again at that size
(`nudge_range.py`, output in `nudge_range.txt` and `nudge_range.json`).

| Look | +-20 mm, +-2 deg | +-30 mm, +-3 deg |
|---|---|---|
| front_look | passes, outline 100 %, 238 mm clear | passes, outline 96 % at worst (+30, +30, +3 deg), 232 mm clear |
| inspection_pose_1 | passes, outline 100 % | fails, outline 59 % at worst (-30, +30, +3 deg) |
| inspection_pose_4 | fails (no front) | fails (no front) |

## Not covered yet

- The camera mount is the URDF's. When it is corrected, enter the correction in the settings file and run `check`
  again.
- Only the lid-closed state was checked. The settings file's `phase` selects another.
- The move into the look was checked from pose 4 only, not from wherever the sequence will be at that moment.
- The reading itself (commode place from the frame, against a reference) and the feedback to the UGV are not built.
