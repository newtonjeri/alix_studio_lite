# Pose 4: can the wrist camera read the commode's front tip? (10 Dec 2026)

A quick check of lab frames, done before anything is built. The question was whether the commode's front tip, seen
from inspection pose 4 and put into base_link through the arm's model, could give an offset to set beside the UGV's.

Frames: the INSPECT frames from 13 Nov (pose 4, pole about 200, lid closed, then lid open) and two from 15 Nov.
`results.txt` holds the output of all four scripts. Run them from `Resources/Logs`.

| Script | What it reads | 13 Nov result |
|---|---|---|
| `tip.py` | the nearest lid-top points (smallest x) | minimum 443 mm, 0.1st percentile 456, 1st percentile 468: a raw extreme moves 12 mm with the cut |
| `outline.py` | the nearest x in each 20 mm band of y | +y half of the front arc is clean; -y half is cut by the camera arm's own glove; apex near y +20 to +30 at that edge, about 30 px above the image's bottom |
| `side.py` | the lid's +y side, x 0.58 to 0.86 m | straight to 1.8 mm rms over 280 mm, at y about 190 mm |
| `floor.py` | the floor plane in base_link (should be z 0, flat) | 13 Nov +6 to 8 mm, 0.6 to 0.9 deg; 15 Nov +20 mm, about 3 deg |

What this means:

- The tip gives x. Near the apex the front is flat in y (x changes 5 mm over 40 mm of y), so the apex cannot give y.
  The tip gives no turn (yaw) at all.
- Absolute values carry the camera mount's error. One degree of tilt moves a point at the tip's range (about 0.39 m)
  by about 7 mm. A same-pose reference, or a hand-eye calibration, is needed before a value is used.
- The glove and the bottom of the image limit the range. A commode 20 to 30 mm toward the robot, or toward its right,
  puts the apex out of view.
