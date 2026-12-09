# Stain detections file (`alix.stain_detections`, version 1.0)

One file per wrist-camera frame analysed for stains. It lists what the stain
model found and, for each detection, the four corners of its box in 3D. ALIX's
perception node and ALIX Studio Lite write it with the same code
(`alix_perception_core/stain_detections.py`), so a reader handles both alike.

The JSON Schema `stain_detections.schema.json` (draft 2020-12, beside this file)
is the definition; this page explains it.

## Where the files are

| Writer | Each frame | Newest frame, always the same path |
|---|---|---|
| ALIX Studio Lite (FIND STAINS) | `Resources/Logs/<YYYY-MM-DD>/stains/<HHMMSS_mmm>/detections.json` | `Resources/Logs/stains_latest.json` |
| ALIX perception node (`stain_detection` requests) | `<capture_dir>/detections/<YYYYMMDD_HHMMSS_mmm>/detections.json` | `<capture_dir>/detections/latest.json` |

ALIX's node also returns the file's path in `AnalyzeScene.Response.detections_file_path`.

Beside each `detections.json`: `colour.png` (8-bit RGB, the frame as the camera
gave it) and `depth.png` (16-bit grey, millimetres, aligned to the colour image;
0 = no data). The file's `files` names them, relative to the file. In the
`latest` copy they are relative to the copy, and `files.document` names the
original.

Every file is written to a temporary name and renamed, so a reader never sees
a half-written file. To follow new detections, watch the `latest` path and read
it when it changes. `detection_id` tells one frame from the next.

## Conventions

- Lengths in metres, pixels in the colour image's pixels.
- Times: `stamp_utc` (ISO 8601, UTC) and `stamp_unix_s` (seconds since 1970).
- Every 3D value is in `frame_id`. That is `base_link` (the robot's base, which
  does not move with the pole) whenever the camera's pose was known. Otherwise it
  is the camera's optical frame, and the file says so.
- `transforms` gives 4 x 4 row-major matrices, `frame_id` <- the named frame, at
  the moment of capture: `camera` (the colour optical frame: +x right, +y down,
  +z forward) and, when known, `alix_ref_frame` (it rides the pole; to express a
  point in it, multiply by the inverse).

## A detection

| Field | Meaning |
|---|---|
| `decision` | `clean` a stain to clean; `leave` a permanent mark (recorded, never cleaned); `clear` waste to pick up; `escalate` a person looks; `rejected` found and discarded (`rejected_reason` says why). |
| `kind`, `label`, `confidence` | what the model's class means (stain, permanent, waste, escalate), its class name, its score 0-1 |
| `region`, `region_source` | the fixture region it is on (`bowl_inside`, `toplid`, ...) and how that was decided (`mesh` or `bands`), empty when none |
| `corners` | the box's four corners `[x, y, z]` in `frame_id`, in `corner_order` |
| `corner_sources` | per corner, how it was placed (below) |
| `corners_px` | the same corners in the colour image `[u, v]` |
| `center`, `center_source`, `range_m` | the box centre's measured point (`measured`, or `fallback`/`invalid` when no depth was read there) and its range |
| `surface` | the surface the corners lie on: `normal` (unit, in `frame_id`, toward the camera), `rms_m` (how far its depth points lie from it), `points`; `null` when none could be fitted |
| `size_m` | the box's width and height at the centre's range (the older estimate the 15 mm size gate uses) |

`corner_order` is always `["top_left", "top_right", "bottom_right", "bottom_left"]`:
the model's box as the model saw it. The wrist camera is rolled, so the model
runs on the image turned upright (`camera.derotated`, `camera.image_roll_deg`).
The box's corners are therefore not axis-aligned in `corners_px`: they are the
model's own box mapped back, not a larger bound around it.

### How a corner is placed (`corner_sources`)

- `measured`: the corner pixel's own measured depth. Used when the depth runs on
  from the box centre to the corner without a jump, so the corner pixel shows
  the stain's own surface. This holds on a curved bowl wall too.
- `surface`: the depth jumps or has a gap on the way to the corner (the corner
  fell into the bowl's opening, onto the floor, or past the rim's lip). The
  corner goes where its camera ray meets a plane fitted to the measured depth
  inside the box, anchored at the box centre's measured point.
- `centre_depth`: neither was possible (too little depth inside the box, or the
  ray meets the plane nearly edge-on). The corner is at the centre's measured
  range, square to the camera.
- `fallback`: nothing was measured. The corner is at a constant range (0.9 m),
  so treat its position as a guess.

Measured on 240 Isaac renders whose stains are known, with D435-like depth
(ALIX `Resource/reports/2026-12-09_stain_corners`):

- On the lid, the seat, the top and the hinge (540 corners), corners are 0.8 mm
  off at the median and 3.0 mm at the 90th percentile.
- On the bowl's inside, `measured` corners are 1.2 mm off at the median and
  4.9 mm at the 90th percentile.
- On the bowl's inside, `surface` corners are 21 mm off at the median and 67 mm
  at the 90th percentile. There a box straddles the rim's lip, and one plane
  cannot follow the curve.

Treat a `measured` corner as a measurement. Treat a `surface` corner as one on a
flat part, but only as an estimate inside the bowl. `centre_depth` and
`fallback` corners are estimates.

## Reading it

```python
import json

doc = json.load(open("Resources/Logs/stains_latest.json"))
assert doc["format"] == "alix.stain_detections" and doc["format_version"].startswith("1.")
for d in doc["detections"]:
    if d["decision"] == "clean" and all(s in ("measured", "surface") for s in d["corner_sources"]):
        print(d["label"], d["region"], d["corners"], "in", doc["frame_id"])
```

With Python and ALIX's core, `alix_perception_core.stain_detections.load(path)`
checks the format and version, and `validate(doc)` lists every way a document
breaks the schema (it needs the `jsonschema` package).

## Versions

`format_version` is `MAJOR.MINOR`. A minor version only adds fields, so a reader
of 1.0 reads every 1.x. A new major version is a different format.

- 1.0 (2026-12-09): first version.
