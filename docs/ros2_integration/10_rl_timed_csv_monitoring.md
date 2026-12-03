# RL timed CSV execution and monitoring

Entry point: `Software/ros2_ws/rl_waypoint_trajectory.py`. Default is offline;
only `--execute` connects and moves the arm. Source `contact_s_after` is ignored
per the dataset author's instruction. Consecutive source waypoints within each
stroke are spaced 0.05 seconds apart. XY remains in original millimetres.

## Original-planner comparison adapter

`--timing-mode legacy --constant-depth-mm 0` retimes the same source strokes
with the existing `TrajectoryPlanner.plan_segment` arc-length trapezoidal profile
and `_smooth_pva_trajectory(window_len=5)` Hanning feedforward smoothing.
The source 0.05 s timing is replaced. The previously checked source-mode
quintic transfer samples are retained, and the command stream remains 100 Hz.
The adapter preserves every source point in the input polyline, but arc-length
sampling does not guarantee a command exactly at every interior original vertex.
The source-step field is blank for these retimed interior samples.

Default maximum write speed is total XY(Z) path length divided by the source
writing duration; acceleration is 80 mm/s². This roughly matches total writing
duration, not instantaneous speed. Configure explicitly with
`--legacy-write-speed-mm-s` and `--legacy-write-accel-mm-s2`.
The log metadata records actual parameters and planned writing duration.

Two adapter corrections avoid old numerical issues: short profiles receive
their feasible triangular peak speed, and rounded profile end samples are set
back to the exact source endpoint. Joint dynamics, feedforward limits, geometry
and tip-height checks run again before execution. The original planner file is
not changed. This reproduces its writing speed-profile method with explicit
boundary fixes; it is not a replay of an old default configuration.

## Mapping and timing

Defaults: source canvas centre (34.56, 34.56) mm maps to robot (0, 200) mm;
X = source X - 34.56, Y = 234.56 - source Y; Z = -33 + source Z (mm).
The source canvas centre is an explicit assumption, configurable through
`--source-center-mm`. Changing pen or paper placement requires checking the
contact baseline and mapping again. These are model tip coordinates.

The executor now accepts `sample_period_s=0.01`; existing callers retain 0.02.
RL execution uses 100 Hz. Travel durations are rounded UP to multiples of
0.05 seconds, so every stroke begins on the source clock. Each original
waypoint then coincides with every fifth command, including each stroke's last
point. This alignment also needs travel quantization: merely changing 50 Hz
to 100 Hz would not align strokes starting at arbitrary travel-end times.
Interpolation is linear in XYZ within strokes. Quintic travel uses independent
durations. All source points and commands pass IK, joint limits and the tip
height guard. Sampled joint velocity/acceleration limits are checked without
clipping; failure aborts offline planning. This is a sampled preflight, not a
proof of continuous physical tracking or force limits.

## Logs

Each execution creates these under `tmp/rl_waypoint_logs/`:

- `rl_<UTC>.csv`: streamed command records with source stroke/segment step,
  `waypoint_step` at exact original waypoint times, planned time, actual host
  publication time, scheduling lateness, current feedback age, boot ID,
  feedback state sequence, acknowledged command sequence, target and encoder
  joint positions, and FK tip positions. Feedback is a snapshot taken BEFORE
  publishing the current command; it cannot be interpreted as the response to
  that same command. It includes phase lag and telemetry latency.
- `rl_<UTC>.feedback.csv`: one row per received MCU feedback message, host
  monotonic arrival, MCU uptime/sequence, faults, enable state, acknowledgement,
  rejection count and joint encoders. Feedback frequency remains independent
  of 100 Hz command publication. Receive-time alignment includes transport lag.
- `rl_<UTC>.json`: source hash, mapping/timing/geometry, program hashes,
  start time, planned/recorded counts, completion or failure status and reason.
- `rl_<UTC>.summary.json`: write-phase and per-stroke XY/Z RMS, p95 and max;
  scheduling/feedback-age metrics; separate unique feedback statistics aligned
  to the planned host clock, receive gaps, boot/fault IDs and rejection changes.

CSV commands flush every 100 records, telemetry after each row. Exceptions
preserve partial logs; a process/power loss can still lose buffered data.
Existing checks stop on stale/disconnected feedback, reboot, command rejection,
tracking violations or unsafe measured height. Scheduler lateness over 100 ms
stops execution. Printed snapshot errors are diagnostic, not ink measurements.

## Comparing runs

Run `python Software/ros2_ws/analyze_writing_log.py <log1.csv> <log2.csv>
--output <comparison.json>` (arguments on one command line).
Travel samples are excluded from write metrics. Per-stroke metrics show where
tracking changes. Historical files lacking timing columns report unavailable
timing metrics as null. Keep the original source, placement, depth, paper/pen
and test conditions matched. FK is derived from joint encoders: pen bending,
backlash and geometry errors may be absent from these numbers. Ink accuracy
requires registered photographs or independent measurements.

The Nov 22 initial comparison is RL 50 Hz vs RL 100 Hz, NOT the original
speed planner vs RL timing. An original-planner comparison needs the SAME
mapped XYZ stroke geometry passed through `TrajectoryPlanner`, full target/
feedback logging, and a declared speed condition. Since retiming changes speed,
report both durations and speeds and do not attribute changes solely to planner
quality. Legacy logs with different depth/characters are not a causal baseline.

## Verification

Tests cover source order rejection, height rejection, stroke separation,
preservation of each source step/time/position, and known error calculations.
Both real supplied datasets pass complete 100 Hz offline planning. Physical
s0 first-stroke and full-character 100 Hz runs completed on Nov 22 with fault=0
and no observed rejections; source trajectory/ink appearance still needs visual
inspection. Later additions to metadata and live printing use the same trajectory
planner and have unit checks; they do not imply another physical test occurred.

## J3 host diagnostic monitor revision

Update: at the user's request, `rl_waypoint_trajectory.py --guard-j3` uses
the host J3 monitor in **log-only** mode. Exceedances are streamed to
`rl_<UTC>.j3_events.jsonl` with kind, measured value, threshold, stroke,
phase and feedback identity. The flag name is retained for compatibility.
The monitor's default remains stop-on-exceedance for other callers, including
the separate visual-contact probe. MCU tracking/velocity protection, stale
feedback, reboot, rejected commands, height and other safety stops remain
independent and can still stop execution. Older stopping descriptions below
describe historical behaviour, not current RL log-only behaviour.

On 2026-11-22 two H0 runs stopped at 5.40 and 6.68 deg/s when the
additional host monitor divided two positions by a single short MCU uptime
interval. Replaying those captured runs gives maximum 100 ms window speeds
2.58 and 2.51 deg/s, respectively. MCU state publication time is not
guaranteed to equal encoder sampling time; neither estimate proves physical
speed. The host diagnostic now stops for position error >0.6 degrees, speed
over a 100 ms window >5 deg/s, OR a single-interval jump >15 deg/s. The
15 deg/s bound is a provisional diagnostic bound, not a certified safe speed.
The original firmware safety guard remains unchanged. Unit tests include
repeated feedback, short-interval spikes, sustained overspeed, abrupt jumps,
and error exceedance. Both captured short-interval stops replay without
triggering the revised host guard. This change has NOT been tested in motion.
The earlier user-observed sudden motion is not established to be the same
phenomenon; do not claim that the root cause is resolved.
