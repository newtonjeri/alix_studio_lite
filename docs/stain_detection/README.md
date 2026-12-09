# Stain detection (FIND STAINS)

Lite runs ALIX's stain model on the wrist camera's view and places each stain's
box in 3D: four corners in `base_link`, measured with the depth camera. The
results are saved in one fixed format that another process can read. The code is
ALIX's (`alix_perception_core`, copied into `vendor/`). Lite gives it the camera
frame and the arm's pose, as ALIX's perception node does on the robot. The same
frame gives the same file in both (`tests/test_alix_stain_equivalence.py`).

## Use it

1. Move the right arm to an inspection pose: S2, LID / SEAT panel, MOVE RIGHT ARM.
   The right arm must be linked, because its pose places the camera. Without the
   arm's reading, Lite refuses, as the node does.
2. Press FIND STAINS. Nothing moves.

The page shows each stain with its decision (to clean, permanent mark, waste, a
person looks, discarded), its region, and its four corners in millimetres with
how each was placed. It also draws the boxes on the picture.

## The files

| Where | What |
|---|---|
| `Resources/Logs/<YYYY-MM-DD>/stains/<HHMMSS_mmm>/detections.json` | one file per press |
| same folder: `colour.png`, `depth.png` | the frame (RGB) and the depth aligned to it (16-bit, millimetres, 0 = no data) |
| `Resources/Logs/stains_latest.json` | a copy of the newest, always at this path |

The format is `alix.stain_detections` version 1.0. Its description and JSON
Schema are in
`vendor/alix/core/python/alix_perception_core/src/alix_perception_core/schemas/`
(`STAIN_DETECTIONS.md`, `stain_detections.schema.json`). That page is the one to
give whoever writes the process that reads these files.

Files are written to a temporary name and renamed, so a reader never sees half
of one. Corner order is top-left, top-right, bottom-right, bottom-left of the
model's box.

## How far to trust a corner

Each corner says how it was placed:

- `measured`: its own pixel's depth, on the stain's own surface.
- `surface`: on a plane fitted to the depth inside the box. Used when the depth
  jumps before reaching the corner (the bowl's opening, the floor, the rim's lip).
- `centre_depth` and `fallback`: estimates.

Measured on 240 Isaac renders with D435-like depth (ALIX report
`Resource/reports/2026-12-09_stain_corners`):

- On the lid, seat, top and hinge, corners are 0.8 mm off at the median and
  3.0 mm at the 90th percentile.
- Inside the bowl, `measured` corners are 1.2 mm off at the median and 4.9 mm at
  the 90th percentile.
- Inside the bowl, `surface` corners are 21 mm off at the median and 67 mm at the
  90th percentile.

How often the model finds real stains has never been measured: every real frame
on record shows a clean commode. Positions in `base_link` are only as good as the
camera's mount in Lite's robot model. The 4 Nov hand-eye calibration was not
accepted, so the design mount is used.

## A new stain model

In ALIX, with a Python that has ultralytics:

```bash
python3 tools/perception/add_stain_model.py ~/Downloads/best.pt --name v11 --use
```

The tool:
- writes `config/models_v11.yaml` (the current status model kept, every class
  given a kind, unknown names listed as REVIEW);
- checks it loads;
- sets `models_manifest: "v11"` in ALIX's `perception.yaml`, the one switch the
  robot's launch and Lite both read.

Then, in Lite:

```bash
python3 tools/vendor_from_alix.py --only 'core/python/alix_perception_core/*' \
    --only 'ros/perception/alix_perception/config/perception.yaml'
```

This copies the new weights and manifest; the vendoring tool copies the weights
of whichever manifest perception.yaml names. Restart Lite. Only YOLO `.pt`
weights can be added: ALIX's onnx runtime has no output decoding yet.
