# MPC, RPC and DPC Run Logs

The Python MPC, RPC and DPC nodes use the same RB-gated experiment workflow.
Logging is enabled by default. Each file begins with the first successfully
published controller command, after computational warmup and vehicle startup.

As of 2026-12-04, all three default scenarios use a 2.0 m/s startup/tracking
target and a 3.0 m/s^2 startup speed-command ramp. After measured speed first
enters the inclusive 1.9--2.1 m/s band, request 2.0 m/s for the one-second motion hold before scene
creation. Older logs, including the November 28 runs, retain their original
reference speeds; read `reference_0_v` rather than assuming the current default.

## Experiment workflow

1. Start the controller node and the usual joystick, localization, and vehicle
   bringup nodes. The controller runs `warmup_iterations` synthetic calculations
   before creating its drive publisher or accepting joystick input. MPC compiles
   and solves dummy optimization problems; RPC runs dummy inference and model
   rollouts; DPC infers dummy control sequences and propagates them without
   additional network calls. No real scene, drive commands, or experiment CSVs are produced by
   warmup. The node then waits in `WAITING`.
2. Hold RB (button index 5). The default `STARTUP` ramps the speed command at
   3.0 m/s^2 to 2.0 m/s, with zero steering. Commands do not exceed the startup
   target. Once the command reaches 2.0 m/s, keep requesting it until measured
   speed first enters the inclusive 1.9--2.1 m/s band. The command ramp needs about 0.67 s from
   zero with regular callbacks, but actual acceleration depends on the vehicle.
   The retained optional `startup_boost_speed=1.0` is below the new target, so
   it does not trigger by default. If explicitly configured above the startup
   target, `BOOSTING` instead sends that breakaway speed directly until the
   measured lower speed bound is reached, then returns to the target. Overspeed
   above the upper bound must settle into the band before the timer can start. This optional boost
   is a speed request, not a current/duty-cycle override, and bypasses the ramp.
   Startup and boost duration cutoffs remain disabled by default. Positive
   timeout parameters enable them. Only one boost is issued per RB hold.
3. Once the command is at the target and measured speed is within the inclusive
   startup band (1.9--2.1 m/s by default),
   enter `STABILIZING` and start the hold timer. Speed fluctuations no longer
   reset this timer. Only measured speed at or below
   `startup_zero_speed_threshold` (0.1 m/s by default) clears the timer while
   autonomous enable and fresh feedback remain valid. After a near-stop, wait
   for measured speed to enter the band again before restarting the timer.
   RB release, LB takeover, and feedback loss still cancel the startup process.
4. After 1.0 consecutive second by default, enter `PREPARING`. Capture the
   vehicle's current position and heading as the real virtual-road origin,
   construct its first reference trajectory, and calculate the first command.
   Experiment time has not started, and no CSV exists yet.
5. Successfully publish the first controller command to enter `RUNNING`. The
   monotonic timestamp immediately after the ROS publish call returns is the
   experiment zero. The first CSV row has `experiment_time_sec=0.0` and contains
   that command, its measured input state, reference, and prediction sequences.
   The CSV is opened after publication, outside the measured callback work;
   its filename uses the captured first-publication wall-clock time.
6. Release RB or press LB (button index 4) to end the experiment, close the CSV,
   clear its visualization, and reset the startup process. Another qualified
   RB hold creates another CSV even if the node has not been restarted.

The initial speed (`startup_speed`) and tracking target
(`virtual_reference_speed`) may differ. A startup speed of `-1.0` means to use
`virtual_reference_speed`; both default to an effective 2.0 m/s. In waypoint
mode, the waypoint file remains fixed and is not relocated at experiment start.

`startup_speed_tolerance=0.1` defines the inclusive qualification interval
`[startup_target - tolerance, startup_target + tolerance]` in m/s. It does not
change either the requested startup speed or the tracking target. In particular,
1.95 m/s qualifies without first crossing 2.0 m/s; an initial speed above
2.1 m/s does not qualify until it returns to the band. This is an entry condition,
not a continuous one-second in-band requirement: once latched, only near-zero
speed resets the hold timer, preserving the existing experiment rule.

The existing `virtual_lane_change_delay` is measured from the first published
controller command, not from node startup, acceleration, or scene preparation.
The first reference uses experiment time zero. Subsequent references use the
time at the start of their calculation, stored as `reference_time_sec`.
The default delay is 2.0 seconds; use `virtual_lane_change_delay:=0.0` to include
the lane-change target in the first command.

This timing definition describes software command publication, not physical
motor response or acknowledgement by the mux. The scene origin is the measured
pose used to compute the first command; it is not relocated after the solve.

The ramp and any optional boost are validated against the vehicle/checkpoint
limits. Default startup acceleration is 3.0 m/s^2, matching the bundled models'
maximum acceleration. This is a requested speed-command slope, not a guarantee
of measured physical acceleration. The default ramp tops out at 2.0 m/s and
does not time out while waiting for measured speed to enter the band. The optional 1.0 m/s
boost is inactive at this target; set `startup_boost_speed:=0.0` to disable it
explicitly, or override it deliberately for another startup experiment.
After entering the band, no automatic repeated pulses are issued if the car
stalls again. Both `startup_boost_duration` and `startup_timeout` now default to
0.0 (disabled); positive values re-enable the corresponding duration limits.
The boost stays at its configured value rather than increasing with time.
RB release, LB takeover, and stale feedback still stop the autonomous command.
The vehicle needs a straight run-up area.

## Starting the controller after a manual run-up

Starting MPC, RPC or DPC while holding LB does not transfer control away from the
joystick. The new node performs synthetic warmup and waits for autonomous
enable. Keep LB held while manually driving; then release LB and hold RB to
hand over to the program. Holding both buttons keeps manual priority and
resets the program's startup/settling state.

At RB handover, the measured speed determines the next action. With the default
2.0 m/s initial speed, a lower speed receives the 3.0 m/s^2 command ramp toward
2.0 m/s. A speed within 1.9--2.1 m/s starts the settling check once the command
has reached 2.0 m/s. A speed above 2.1 m/s gets a 2.0 m/s command but must first
return to the accepted band. After initially entering the band, every case
requires 1.0 second of continued forward motion above
0.1 m/s before scene creation. The actual initial speed can differ from the
requested startup speed; the first CSV state records that measured value.
The +/-0.1 m/s band qualifies entry only; it does not restore the old continuous
speed-error reset rule. Manual driving,
warmup, and settling do not create scene data or start the experiment clock.

Fresh joystick and odometry messages are required. Losing either stream for
more than 0.3 s aborts an active startup or experiment and sends a zero command.
Release RB before retrying after an abort. The existing mux keeps LB manual
commands at higher priority than autonomous commands.

Default directory:

```text
~/.ros/f1tenth_controller_logs
```

File names use the local experiment start time:

```text
MPC_YYYYMMDD_HHMMSS_microseconds.csv
RPC_YYYYMMDD_HHMMSS_microseconds.csv
DPC_YYYYMMDD_HHMMSS_microseconds.csv
```

Examples:

```text
MPC_20260809_153012_123456.csv
RPC_20260809_154455_654321.csv
```

Only `RUNNING` controller updates are written. Synthetic warmup, waiting,
boost, acceleration, settling, and preparation samples are excluded. Every row is
flushed immediately. If the first solve, inference, or publication fails, the
experiment aborts without opening a CSV. Failed MPC
solves and failed RPC/DPC inferences during the experiment are also recorded with
an English `status` value and empty unavailable output fields. Files close
on RB release, LB takeover, feedback loss, or node shutdown. If file creation
or writing fails with logging enabled, the experiment aborts.

## Timing columns

- `controller_compute_ms`: Complete algorithm time. For MPC this includes
  motion prediction, CVXPY parameter updates, and the OSQP call. For RPC this
  includes the actual one-step control inference and the future trajectory
  rollout. For DPC it includes one whole-sequence inference and the subsequent
  open-loop model rollout.
- `solver_internal_ms`: OSQP's internal solver time reported by CVXPY. This is
  populated only for MPC.
- `control_inference_ms`: One feature construction and one neural network
  evaluation. RPC produces one control pair; DPC produces the entire control
  sequence. This field is blank for MPC. It is a computation measurement, not
  the elapsed time to actual vehicle actuation or even command publication.
- `prediction_rollout_ms`: Future prediction work for RPC/DPC. RPC reuses the
  first control and includes model propagation plus the remaining network
  evaluations (seven additional evaluations for horizon eight). DPC propagates
  its already-inferred sequence without additional network evaluations. This
  field is blank for MPC, whose prediction is part of optimization.
- `callback_total_ms`: Full callback work before the CSV write, including
  reference generation, command publication, and visualization publication.
- `scene_preparation_ms`: Time from speed qualification to completion of the
  first real-scene/reference construction, before the controller calculation.
- `first_command_latency_ms`: Time from speed qualification to the first
  successful controller publication. This includes scene/reference preparation
  and the first controller calculation. It precedes experiment zero and is
  stored separately rather than added to `experiment_time_sec`.

The two preparation/first-command metrics are constant metadata repeated in
each row of a run. First-solve/inference time remains in the first row's normal
controller timing columns. Startup computational warmup duration is printed in
the terminal and excluded from experiment measurements.

Controller compute values use `time.perf_counter_ns()`; lifecycle and
publication intervals use `time.monotonic()`. All `*_ms` values are milliseconds.
CSV creation and row-write time are excluded from controller/callback timings.

## State and control columns

Each row contains:

- Current state: `state_x`, `state_y`, `state_v`, `state_yaw`.
- `phase`: always `RUNNING` for recorded rows.
- `experiment_time_sec`: elapsed monotonic time at each successful command
  publication, relative to the first publication. The first row is exactly zero.
- `reference_time_sec`: experiment time at the beginning of reference generation.
  It is zero for the first command. The measured state and reference belong to
  the input of that calculation, before command publication.
- `ros_time_sec` and `wall_time_iso`: timestamps captured at command publication,
  not at the later CSV write. Failed calculations after takeover use their
  failure-time timestamps and have no newly published command.
- Controller command: requested acceleration, steering angle, and speed command.
- Full reference sequence: `reference_0_*` through `reference_8_*`.
- Full predicted state sequence: `predicted_0_*` through `predicted_8_*`.
- Full predicted control sequence: `predicted_control_0_*` through
  `predicted_control_7_*`.

The exact number of sequence columns follows the configured/checkpoint horizon.
State order is `[x, y, v, yaw]`; control order is
`[acceleration, steering_angle]`. All values use SI units.

## Portable CSV data contract

This section describes the current generated CSV files for another device or
analysis program. It does not require ROS, PyTorch, or the controller model to
read them. The reader example below requires only pandas and NumPy.

### File encoding and row meaning

- Encoding is UTF-8, with a comma delimiter, one header row, and a decimal dot.
  There are no unit rows or comment rows. Filenames, headers, status values and
  phases use English. Read by column name, not by a spreadsheet's column letters.
- One file is one qualified experiment, not necessarily one node process.
  A new qualified RB hold creates a new file. No warmup, run-up, settling,
  manual-driving or scene-preparation rows are included.
- An `ok` row describes one successfully published autonomous command together
  with the measured state used to compute it, its reference and its prediction.
  The state is the latest available controller input, not a post-command response.
- A recorded failure row does not describe a new published command. Keep it
  for diagnostics, but filter `status == "ok"` for normal trajectory/control
  analysis. `phase == "RUNNING"` alone does not exclude failures.
- Empty numeric fields mean unavailable/not applicable, not zero. Load them as
  NaN or a missing value. Never replace all missing timing/output fields by zero.
- Samples are normally near 10 Hz, but spacing can vary. Use the recorded times;
  do not reconstruct experiment time as `sample * 0.1`.
- A normal or abnormal experiment end need not add an explicit final row. Stop
  commands, RB release, manual takeover, feedback timeout and termination reasons
  are not guaranteed to appear as CSV records. There is no end-of-run sentinel.

### Fixed columns and units

| Columns | Type / unit | Meaning |
| --- | --- | --- |
| `sample` | integer | Zero-based CSV row counter; includes any recorded failure row, not an odometry sequence number |
| `wall_time_iso` | ISO 8601 text | Host-local wall time with UTC offset, written to millisecond precision |
| `ros_time_sec` | seconds | ROS-clock value; do not assume all devices or simulated clocks share its epoch |
| `status` | text | `ok`, `solve_exception`, `solve_failed`, or `inference_failed` in the current nodes |
| `phase` | text | `RUNNING` for recorded rows, including recorded calculation failures |
| `experiment_time_sec` | seconds | For `ok` rows, successful publication time relative to the first publication; the first is exactly 0.0 |
| `reference_time_sec` | seconds | Experiment-relative time at reference generation, before controller computation; first is 0.0 |
| Seven `*_ms` columns listed above | milliseconds | Algorithm, inference, rollout, callback, or first-command preparation duration; missing fields remain missing |
| `state_x`, `state_y` | meters | Controller-input position in the odometry/map frame, not scene-relative distance |
| `state_v` | m/s | Controller-input forward speed; not the map-frame x velocity component |
| `state_yaw` | radians | Controller-input heading in the position frame; not degrees |
| `command_acceleration` | m/s^2 | Requested first-control acceleration, not measured longitudinal acceleration |
| `command_steering` | radians | Requested front-wheel steering angle, not steering rate or a measured actuator angle; model left is positive |
| `command_speed` | m/s | Published speed request, not measured speed or necessarily the reference speed |

On failure rows, the time fields describe the failed calculation rather than a
new command. Command fields are empty. Prediction fields may be empty or partly
available depending on the point of failure. The state and reference can remain
available. Feedback-abort or logging-failure reasons are not additional allowed
`status` values unless a future logger version explicitly adds them.

The default input topic is `/pf/pose/odom`, with map-frame visualization.
The CSV does not store `frame_id`, raw message acquisition time, or pose-frame
calibration. Confirm the actual input frame with the run configuration. MPC/RPC
clamp their input forward speed to nonnegative values; DPC retains the reported
speed for validity/model-range checks. These are controller-input state values,
not an untouched recording of every raw sensor message.

### Sequence columns and array layout

Let `H` be the prediction horizon. Infer it from the header rather than assuming
it is always eight. All current default controllers use `H=8`.

| Column template | Indices | Units / state order | Meaning |
| --- | --- | --- | --- |
| `reference_{k}_x/y/v/yaw` | `k=0..H` | m, m, m/s, rad | Full target-state sequence generated for this calculation |
| `predicted_{k}_x/y/v/yaw` | `k=0..H` | m, m, m/s, rad | MPC optimized states or neural-controller model-predicted states |
| `predicted_control_{k}_acceleration/steering` | `k=0..H-1` | m/s^2, rad | Planned control sequence; only its first pair drives the car this cycle |

The slash notation in this table is shorthand: for example, the four actual
column names are `reference_0_x`, `reference_0_y`, `reference_0_v`, and
`reference_0_yaw`. Each sequence is flattened **step first**, then component:

```text
reference_0_x, reference_0_y, reference_0_v, reference_0_yaw,
reference_1_x, reference_1_y, reference_1_v, reference_1_yaw, ...

predicted_control_0_acceleration, predicted_control_0_steering,
predicted_control_1_acceleration, predicted_control_1_steering, ...
```

The current schema contains `29 + 10*H` columns: 21 fixed columns,
`4*(H+1)` references, `4*(H+1)` predictions, and `2*H` controls. It therefore
contains 109 columns at `H=8`. Read labels explicitly so later extra metadata
columns do not silently shift the arrays.

For one CSV row, reconstruct reference/prediction arrays as `(H+1, 4)` in
`[x, y, v, yaw]` order and controls as `(H, 2)` in `[acceleration, steering]`
order. The controller's internal arrays are their transposes, `(4, H+1)` and
`(2, H)`. MATLAB is one-based: CSV model step zero becomes array row one.

`predicted_0_*` is the prediction's initial state, not an additional measured
sample. For MPC, it may differ slightly from `state_*` due to solver tolerances.
`predicted_k_*` for `k>0` is not the state actually observed later. Use successive
rows of `state_x/state_y` to draw the measured path. Do not concatenate all
overlapping prediction horizons and label that as the measured trajectory.

The default prediction spacing is 0.2 s, while default command/callback spacing
is 0.1 s. Thus model step `k` is nominally `k*0.2 s` after its input state,
not `k` CSV rows later. Model/command step sizes are not explicitly stored in
the CSV, and input odometry acquisition timestamps are absent. Supply actual
run parameters externally before doing time-aligned prediction-error analysis.

### Portable Python reader example

Save the following as `read_controller_log.py` on the analysis device if needed.
It preserves the complete input table for failure diagnostics, then exposes
successful states and correctly ordered sequence arrays. No controller code or
model loading is required.

```python
import re
import numpy as np
import pandas as pd


def read_controller_log(path):
    raw = pd.read_csv(path, encoding="utf-8-sig", keep_default_na=True)
    fields = ["x", "y", "v", "yaw"]
    steps = sorted({int(match.group(1)) for name in raw.columns
                    for match in [re.fullmatch(r"reference_(\d+)_x", name)] if match})
    if len(steps) < 2 or steps != list(range(steps[-1] + 1)):
        raise ValueError("Missing or non-contiguous reference horizon")
    horizon = steps[-1]
    state_cols = ["state_" + field for field in fields]
    reference_cols = [f"reference_{k}_{field}" for k in range(horizon + 1) for field in fields]
    prediction_cols = [f"predicted_{k}_{field}" for k in range(horizon + 1) for field in fields]
    control_cols = [f"predicted_control_{k}_{field}" for k in range(horizon)
                    for field in ["acceleration", "steering"]]
    numeric_cols = ["experiment_time_sec", "reference_time_sec", *state_cols,
                    "command_acceleration", "command_steering", "command_speed",
                    *reference_cols, *prediction_cols, *control_cols]
    required = ["sample", "status", "phase", "wall_time_iso", "ros_time_sec", *numeric_cols]
    missing = set(required) - set(raw.columns)
    if missing:
        raise ValueError("Missing columns: " + ", ".join(sorted(missing)))
    if not raw["sample"].is_unique:
        raise ValueError("Duplicate sample counters; do not merge experiments without run IDs")
    ok = raw.loc[raw["status"].eq("ok")].copy()
    if ok.empty:
        raise ValueError("No successful controller samples")
    ok[numeric_cols] = ok[numeric_cols].apply(pd.to_numeric, errors="raise")
    ok = ok.copy()  # Consolidate numeric blocks before adding derived columns.
    if not np.isfinite(ok[numeric_cols].to_numpy(dtype=float)).all():
        raise ValueError("Missing or non-finite required values in successful rows")
    if (ok["experiment_time_sec"].diff().dropna() < 0).any():
        raise ValueError("Experiment time goes backwards; keep runs separate")
    ok["wall_time_utc"] = pd.to_datetime(ok["wall_time_iso"], utc=True, errors="raise")
    return {
        "raw": raw, "ok": ok, "horizon": horizon,
        "state": ok[state_cols].to_numpy(dtype=float),                 # [N, 4]
        "reference": ok[reference_cols].to_numpy(dtype=float).reshape(-1, horizon + 1, 4),
        "prediction": ok[prediction_cols].to_numpy(dtype=float).reshape(-1, horizon + 1, 4),
        "predicted_controls": ok[control_cols].to_numpy(dtype=float).reshape(-1, horizon, 2),
    }


# run = read_controller_log("MPC_20261128_161129_102276.csv")
# measured_xy = run["state"][:, :2]
# time_sec = run["ok"]["experiment_time_sec"].to_numpy()
```

Read each experiment separately or add a filename/run-ID column before merging.
Do not join independent files only on `sample` or `experiment_time_sec`, since
both restart at zero in each experiment. UTC conversion makes wall-clock values
comparable in representation, but cannot correct unsynchronized device clocks.

### Coordinate conversion for the virtual lane-change scene

Measured, reference and predicted x/y values share the input position frame.
They are not already longitudinal/lateral scene coordinates. For the virtual
scene, let `(x0, y0)` be the first successful row's **measured** position and
`psi0` its `reference_0_yaw`. Then for any measured/reference/predicted point:

```text
dx = x - x0; dy = y - y0
longitudinal_m =  cos(psi0)*dx + sin(psi0)*dy
lateral_m     = -sin(psi0)*dx + cos(psi0)*dy
```

The scene's positive lateral direction is left. With the default lane-change
delay, the initial lane center is 0.0 m and the target lane center is 0.3 m.
Use the measured initial position, not the initial reference point, because
with a zero lane-change delay the first reference is already laterally shifted.
This scene-origin rule does not identify a physical road origin in waypoint mode.

### Information not stored in the CSV

For reproducible cross-device experiments, also transfer a run note containing
the controller type and code revision, model SHA-256, ROS parameters, prediction
and command periods, input coordinate frame, pose reference-point calibration,
vehicle limits and speed/steering calibration. The CSV does not contain an
explicit schema version, model identity, code revision, mode flag, raw sensor
streams, actuator acknowledgement, covariance or experiment end reason.

Current defaults use `clip(state_v + a*0.2, 0, 6)` for MPC/RPC speed requests,
and `clip(state_v + a*control_period, 0, 6)` for DPC (default period 0.1 s).
Custom checkpoints or parameters can change these values; do not infer them
only from the controller prefix. Old MPC logs made before the reference-speed
fix have the same column names as new logs, so the header cannot identify that
algorithm revision. Preserve raw data and disclose smoothing separately.

## Current virtual lane-change scenario

This is the default online virtual-reference scenario used by
`mpc_launch.py`, `rpc_launch.py`, and `dpc_launch.py`, as implemented on
2026-12-04. It is not a complete Gazebo/F1TENTH simulator world or a recorded
sensor replay. The controller creates a virtual straight road around the
qualified vehicle pose and consumes externally supplied odometry; the same
reference scenario can be driven by real-vehicle or compatible simulator input.
Copy this section together with the CSV contract when reproducing an experiment
on another device. These are code defaults, not proof of the parameters used
for a particular historical log.

### Default configuration

The following JSON is a scenario description, not a ROS parameter-file format.
All numeric values use SI units. The origin and heading are determined at run
time and must not be replaced by fixed global coordinates for every experiment.

```json
{
  "scenario": "straight_two_lane_left_lane_change",
  "ros_parameters": {
    "virtual_road_mode": true,
    "virtual_reference_speed": 2.0,
    "virtual_lane_width": 0.3,
    "virtual_road_length": 5.0,
    "virtual_lane_change_delay": 2.0,
    "startup_speed": -1.0,
    "startup_acceleration": 3.0,
    "startup_speed_tolerance": 0.1,
    "startup_boost_speed": 1.0,
    "startup_boost_duration": 0.0,
    "startup_zero_speed_threshold": 0.1,
    "startup_stable_duration": 1.0,
    "startup_timeout": 0.0,
    "control_period": 0.1,
    "warmup_iterations": 3,
    "joy_timeout": 0.3,
    "odometry_timeout": 0.3
  },
  "prediction": {
    "horizon_steps": 8,
    "model_dt_sec": 0.2,
    "horizon_duration_sec": 1.6
  },
  "road_scene_coordinates": {
    "initial_lane_center_m": 0.0,
    "target_lane_center_m": 0.3,
    "lane_marking_offsets_m": [-0.15, 0.15, 0.45],
    "visible_longitudinal_range_m": [-0.5, 5.0],
    "positive_lateral_direction": "left"
  },
  "vehicle_model": {
    "position_reference": "rear_axle_center",
    "length_m": 0.58,
    "width_m": 0.31,
    "wheelbase_m": 0.33,
    "min_speed_mps": 0.0,
    "max_speed_mps": 6.0,
    "max_acceleration_abs_mps2": 3.0,
    "max_steering_abs_rad": 0.4189
  }
}
```

The model/checkpoint determines the actual horizon, prediction step and vehicle
limits for RPC/DPC; the values above describe the bundled default checkpoints.
The 0.3 m nominal lane width is slightly less than the 0.31 m nominal vehicle
width. These virtual lanes are tracking/visualization references, not a verified
physical lane-clearance or collision-avoidance specification. The current
controllers do not enforce a vehicle-footprint road-boundary constraint.

### Road pose and geometry

After startup qualification, capture the current input position as
`p0 = [x0, y0]` and current heading as `psi0`. They remain fixed for that
experiment. Define unit vectors:

```text
forward = [ cos(psi0), sin(psi0)]
left    = [-sin(psi0), cos(psi0)]
point(s, d) = p0 + s*forward + d*left
```

The initial lane center is `d=0`, the left target lane center is `d=0.3`, and
the three visible lane markings are at `d=-0.15`, `d=0.15`, and `d=0.45`.
Road markers span `s=-0.5..5.0` by default and the colored lane-center guides
are dashed. The markers are not obstacles or cost-function constraints.

`virtual_road_length=5.0` sets the displayed road extent only. It is not a route
endpoint, a distance limit, a stopping condition, or a cap on reference-point
positions. The car and references can continue beyond the visible five meters.
The node does not automatically finish after a fixed experiment duration or
after reaching the target lane.

For the default virtual scene, recover `p0` from the first successful CSV row's
`state_x/state_y` and `psi0` from `reference_0_yaw`, as described in the coordinate
conversion section. A new qualified RB hold captures a new road pose and starts
a new independent file; global coordinates can differ between experiments.

### Startup and scene timeline

| Stage | Behavior | Experiment CSV/time |
| --- | --- | --- |
| Node startup | Three synthetic controller warmups | No real scene, commands, or experiment CSV |
| RB run-up | Ramp the speed request at 3.0 m/s^2 up to 2.0 m/s; wait until measured speed first enters 1.9--2.1 m/s, including both endpoints | Not recorded |
| Motion hold | Continue for 1.0 s; reset only if speed is at or below 0.1 m/s, then require entry into the band again | Not recorded |
| Scene preparation | Fix road origin/heading at the current pose and compute the first formal command | Experiment clock not started |
| First successful command publication | Begin formal control and create the experiment log | `t=0`, first row has `experiment_time_sec=0.0` |
| `0 <= t < 2.0 s` | Track initial lane center `d_ref=0.0 m`, with speed reference 2.0 m/s | Recorded |
| `t >= 2.0 s` | Track left lane center `d_ref=0.3 m`, with speed reference still 2.0 m/s | Recorded |
| End/abort | RB release, LB takeover, stale feedback, calculation failure, or node shutdown | Close the file; no guaranteed end row |

The hold only checks continued motion after first entering the accepted band. It does
not guarantee that the actual initial speed or subsequent measured speed is
exactly 2.0 m/s. Startup time limits are disabled by default; feedback/deadman
checks still apply. Keep a straight run-up area available.

The lane switch uses `reference_time_sec`, not `sample*0.1` or time since node
startup. It occurs in the first reference-generation callback whose elapsed
experiment time is at least 2.0 s. Its successful command is published later,
so the first changed-target row's `experiment_time_sec` need not equal exactly
2.0 s. Both the initial straight segment and the lane-change response are logged.

### Exact reference-state construction

At each callback, project the measured position `p` onto the fixed road:

```text
s_current = max(0, dot(p - p0, forward))
d_ref = 0.0 if reference_time_sec < 2.0 else 0.3

For each model step k = 0..H:
    [x_ref_k, y_ref_k] = point(s_current + k*delta_s, d_ref)
    v_ref_k = 2.0
    yaw_ref_k = psi0
```

Use the configured speed, lane width, delay, horizon and model step instead of
these defaults when overrides were supplied. The current implementations use:

| Controller | `delta_s` per prediction step | Published speed request before limits |
| --- | --- | --- |
| Corrected MPC | `virtual_reference_speed * model_dt`, default 0.4 m | `state_v + first_acceleration * model_dt`, default dt 0.2 s |
| RPC, unchanged | `max(abs(state_v), virtual_reference_speed, 0.1) * model_dt` | `state_v + first_acceleration * model_dt`, default dt 0.2 s |
| DPC | `virtual_reference_speed * model_dt`, default 0.4 m | `state_v + first_acceleration * control_period`, default dt 0.1 s |

The published speed request is clipped to the vehicle/checkpoint speed limits.
These differences are intentional descriptions of current code, not a claim
that all three speed interfaces or future reference sequences are identical.
Historical MPC logs made before its speed-reference fix used the RPC-style
reference spacing. Keep the code revision with every experiment.

Reference positions are re-anchored to the current longitudinal projection on
every callback; they are not a fixed global schedule `s=2.0*t`. Before the lane
switch, the whole reference horizon stays in the initial lane. Once the switch
triggers, the whole horizon moves to the target lane. There is no advance
lane-change preview based on `t+k*model_dt`, and no predefined quintic or S-shaped
transition path. Actual lateral motion is produced by the closed-loop controller.
The reference heading remains the initial straight-road heading throughout.

The `ref_target_point` marker is the last reference state of the current horizon,
not a fixed destination or a stop target. Reference/prediction markers use the
existing topics `ref_trajectory`, `opt_trajectory`, `virtual_road`, and
`ref_target_point`, with the default visualization frame `map`.

### Distinction from the DPC deployment bundle's simulation example

The supplied standalone DPC `demo_closed_loop.py` uses initial road-frame state
`[0.0, 0.4, 2.0, 0.0]`, target lane center `y=1.2 m`, target speed `4.0 m/s`, and
simulation duration `5.0 s`. Its lateral shift is 0.8 m, starting from `y=0.4 m`.
That is a separate numerical demonstration, not the default ROS virtual scene
described above. The ROS DPC defaults now use a 2.0 m/s speed target and a 0.3 m
left lane change. The speed is on the supplied model's 1--5 m/s training grid,
but real-vehicle performance and the narrower lane shift still need validation.

## MPC virtual-reference speed consistency

In the virtual-road mode launched by `mpc_launch.py`, future MPC reference
positions advance by `virtual_reference_speed * DTK` per model step. The
reference speed field uses the same `virtual_reference_speed`. The first
reference position remains anchored to the vehicle's current longitudinal
projection onto the scene road, with the existing lane-change offset.

Measured vehicle speed no longer increases the spacing of future MPC reference
positions. This prevents an overspeeding vehicle from being asked to keep up
with reference positions that advance faster than the requested speed. Even
targets below 0.1 m/s use their requested spacing without a hidden speed floor.

The startup sequence, lane-change delay, MPC weights, command limits, speed
command conversion, topics, and CSV schema are unchanged. This correction does
not alter RPC, the separate MPC-CBF node, or waypoint-following mode. Commands
still come from the MPC acceleration output; they are not hard-clamped to the
reference speed. Actual vehicle speed tracking must be checked on the car.

## DPC sequence deployment

Build with `colcon build --packages-select dpc`, source the workspace, and run
`ros2 run dpc verify_model.py` before `ros2 launch dpc dpc_launch.py`.
The supplied DPC checkpoint predicts all eight controls in one inference. Only
its first control drives the car; prediction visualization and CSV states use
the whole already-inferred sequence with a 0.2 s model step. Files use the
`DPC_` prefix and the same CSV schema and per-experiment lifecycle described here.

For DPC, `control_inference_ms` measures a whole-sequence network evaluation;
`prediction_rollout_ms` measures model propagation without further inference.
Following the supplied deployment bundle, acceleration-to-speed conversion uses
the actual `control_period` (0.1 s by default), not the separate 0.2 s prediction
step. Existing MPC/RPC conversions are unchanged; this difference must be kept
in mind when comparing experiments. DPC reference positions use target-speed
spacing as in the corrected MPC virtual-road reference.

The scene defaults are a 2.0 m/s reference and a 0.3 m lane shift. The provided
model's training speed grid is 1--5 m/s and its example lane shift is 0.8 m.
Being on the training speed grid is not a real-vehicle performance guarantee.
See `src/dpc/README.md` and the unchanged model card for deployment
limits, rear-axle pose requirements, and the hardware verification procedure.

## ROS parameters

All three launch files expose the same startup parameters:

| Parameter | Default | Meaning |
| --- | --- | --- |
| `warmup_iterations` | `3` | Synthetic controller calculations before waiting for RB |
| `startup_speed` | `-1.0` | Initial speed in m/s; -1 uses the tracking reference |
| `startup_acceleration` | `3.0` | Speed-command ramp rate in m/s^2, bounded by model limits |
| `startup_speed_tolerance` | `0.1` | Inclusive startup qualification half-width in m/s; lower bound must remain above the near-zero threshold |
| `startup_boost_speed` | `1.0` | Optional breakaway request in m/s; inactive below the default 2.0 m/s target; 0 disables |
| `startup_boost_duration` | `0.0` | Optional boost duration limit in s; 0 disables |
| `startup_zero_speed_threshold` | `0.1` | Near-zero speed in m/s that resets the hold timer; must be below startup speed |
| `startup_stable_duration` | `1.0` | Required motion-hold duration after entering the startup speed band in s |
| `startup_timeout` | `0.0` | Optional startup/settling duration limit in s; 0 disables |
| `virtual_reference_speed` | `2.0` | Scenario speed target in m/s |
| `virtual_lane_change_delay` | `2.0` | Delay from the first controller publication in s |
| `joy_topic` | `/joy` | Joystick input topic |
| `joy_timeout` | `0.3` | Maximum joystick receive age in s |
| `odometry_timeout` | `0.3` | Maximum odometry receive age in s |

Button indices can also be configured with the ROS node parameters
`autonomous_button` and `manual_button` when using `ros2 run`. They must match
the existing `joy_teleop` configuration. Its default 20 Hz autorepeat supplies
fresh joystick messages while a button is held.

For a 1.0 m/s startup and a 1.0 m/s scenario target:

```bash
colcon build --packages-select mpc rpc
source install/setup.bash
ros2 launch rpc rpc_launch.py \
  virtual_reference_speed:=1.0 \
  startup_stable_duration:=1.0
```

For a speed-change experiment starting at 1.0 m/s and tracking 2.0 m/s:

```bash
ros2 launch rpc rpc_launch.py \
  startup_speed:=1.0 virtual_reference_speed:=2.0
```

Use `ros2 launch mpc mpc_launch.py` with the same arguments to run MPC instead.

The default fast startup targets 2.0 m/s, followed by the one-second motion hold.
All three nodes accept the same startup parameters:

```bash
ros2 launch rpc rpc_launch.py \
  virtual_reference_speed:=2.0 startup_acceleration:=3.0 \
  startup_speed_tolerance:=0.1 \
  startup_stable_duration:=1.0
```

To run a lower-speed 0.6 m/s boosted startup instead:

```bash
ros2 launch rpc rpc_launch.py \
  startup_boost_speed:=1.0 startup_boost_duration:=0.0 startup_timeout:=0.0 \
  virtual_reference_speed:=0.6
```

The boost continues until the measured lower startup bound is reached while RB is
held and feedback remains fresh. Boost does not change controller warmup, scenario generation, the
one-second motion-hold test, or the first-publication definition of time zero.

Use a custom output directory:

```bash
ros2 launch mpc mpc_launch.py \
  log_directory:=/home/nvidia/controller_logs

ros2 launch rpc rpc_launch.py \
  log_directory:=/home/nvidia/controller_logs
```

Disable logging when needed:

```bash
ros2 launch rpc rpc_launch.py save_run_data:=false
```

MPC and RPC do not need to run simultaneously. Their timestamped files can be
loaded afterward with pandas, MATLAB, Excel, or another analysis tool for
comparison.
