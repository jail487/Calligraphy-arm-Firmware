# Closing the simulation-to-paper gap

## Current evidence (2026-11-22)

User supplied two brush photographs (variable depth and zero depth) and a
simulation plot of s0. Photos are viewed in chat, not yet available as local
files with verified fiducial coordinates. No millimetre-level photograph
measurements or image similarity scores have been claimed.

The visible differences include large initial footprints, different stroke
widths/tapers, and different apparent terminal-hook shapes. Camera perspective,
paper curl and different paper placement can also change apparent shape.
These observations do not identify a single cause.

Latest comparable legacy-speed runs: variable-depth log
`rl_20261122T100616_320373Z.csv`; zero-depth log
`rl_20261122T101055_505477Z.csv`. Source geometry is the same s0 CSV, while
arc-length timing and 3D path lengths differ. See
`outputs/sim_to_real_audit/audit.json` and `source_vs_encoder.png`.

Encoder/FK agreement is not independent Cartesian calibration: the same
geometry is used in IK and FK, and brush compliance is absent. The variable
depth run also contains 1.17 seconds of non-writing travel with target Z below
the nominal paper baseline (-33 mm), principally during the final lift from
small nonzero final depths. This is an extra contact process not represented
by the supplied within-stroke CSV. It is a hypothesis for ink accumulation,
not proof of cause. The zero-depth run still has visible broad marks.

An older local BBSMG project exists in the sibling GraduationProject folder,
but its static single-point brush model is not confirmed as the generator of
the new RL files. Do not substitute it for the latest simulator or assume the
CSV point is an ink-centre coordinate.

## Measurement pipeline implemented

`Software/ros2_ws/ink_photo_analysis.py` is entirely offline. It uses NumPy
and Pillow already present; no new dependency is installed. It accepts:

- original photograph;
- a calibration JSON containing >=4 paired `image_points_px` and
  `paper_points_mm`, `paper_size_mm`, `canvas_center_on_paper_mm`, and optional
  `source_canvas_center_mm` (default 34.56);
- the original RL CSV;
- optionally a clean target binary mask already registered to the same paper
  coordinates and pixels/mm. White means target ink. A screenshot containing
  plot axes, coloured waypoint traces and a depth graph is not such a mask.

Coordinates in paper space start at top-left, X right, Y down. Reference
canvas placement must be measured, not adjusted until the ink visually matches.
Known grid intersections can be used only after grid spacing is measured.
Paper should be held flat. Four-point homography fit is exact and does not
constitute independent accuracy validation; extra fiducials/check points are
needed to assess accuracy and lens/curl residuals.

The output directory includes rectified RGB photo, ink mask, per-waypoint
cross-section width/normal-offset observations, and a JSON report. The mask
must be checked for shadows, grids and stains. Endpoint, sharp-corner,
multiple-ink-run and clipped observations are excluded from simple correction
fits. Normal-offset sign follows the local left normal (-dy,dx). Offsets
are relative to the CSV path, not necessarily deviations from desired ink
centre. No motion or automatic coordinate correction is generated.

Usage (one command line):

```
python Software/ros2_ws/ink_photo_analysis.py --photo PHOTO.jpg --calibration PAPER.json --csv SOURCE.csv --output outputs/ink_measurement
```

## Experiments before further full-character tuning

1. Separate rigid geometry from the brush. A firmly held fine rigid pen can
   draw a measured grid/short lines at constant height. Recalibrate the tool
   length and contact height first. Assess registered positions, scale, skew,
   directional reversal and closure. If rigid geometry fails, fit geometry or
   measured spatial correction, then cross-validate on points not used to fit.
2. With the brush restored, establish light contact at several paper positions
   and fit/verify the paper plane. A visually broad zero-depth mark is not
   proof of overpressure, but it makes rechecking contact essential.
3. Measure short straight strokes in both directions, at several depths and
   fixed speed, using matched baseline and variable-depth paper layouts. Repeat
   depth assignments at different positions so depth and location are not
   confounded. Standardize ink loading; record brush reset/preconditioning.
4. Use those observations to fit width-vs-depth and displacement/lag-vs-depth,
   direction and recent motion. Validate first on held-out lines and corners.
   R/M dot data are helpful for static footprints but cannot alone determine
   directional dragging or corner hysteresis.
5. Calibrate initial/lift contact duration and tangent continuation separately.
   Do not arbitrarily add leading/tailing paths to a trained policy before
   measuring their effects. Compare against a registered clean target ink mask,
   then optimize geometry/width/taper under workspace and height constraints.

First correction candidates should be bounded, interpretable and fitted to
data: paper-plane correction, width-to-depth mapping, and directional brush-lag
compensation. Only consider more complex iterative learning or re-training
after this observation loop works. Switching motion-planning frameworks alone
does not identify brush state or actual paper geometry.

## Sources consulted

- OpenCV planar homography and perspective correction:
  https://docs.opencv.org/4.x/d9/dab/tutorial_homography.html
- Lin et al., 2020, Calligraphy Brush Trajectory Control of by a Robotic Arm:
  https://www.mdpi.com/2076-3417/10/23/8694
  (brush-handle/footprint relationships, skew correction, width and lag).
- Guelzow et al., 2018, Self-Improving Robotic Brushstroke Replication:
  https://www.mdpi.com/2076-0752/7/4/84
  (measuring widths and visually correcting stroke reproduction).

## Remaining inputs

Original photo files, physical grid spacing, paper orientation/placement and
ideally clean simulator footprint output plus coordinate semantics. The user
identified the goal as standard regular-script Yong; this identifies style,
but does not supply simulator coordinate semantics or a clean registered mask.
