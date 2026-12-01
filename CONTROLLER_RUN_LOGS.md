# MPC, RPC and DPC Run Logs

The Python MPC, RPC and DPC nodes use the same RB-gated experiment workflow.
Logging is enabled by default. Each file begins with the first successfully
published controller command, after computational warmup and vehicle startup.

## Experiment workflow

1. Start the controller node and the usual joystick, localization, and vehicle
   bringup nodes. The controller runs `warmup_iterations` synthetic calculations
   before creating its drive publisher or accepting joystick input. MPC compiles
   and solves dummy optimization problems; RPC runs dummy inference and model
   rollouts; DPC infers dummy control sequences and propagates them without
   additional network calls. No real scene, drive commands, or experiment CSVs are produced by
   warmup. The node then waits in `WAITING`.
2. Hold RB (button index 5). If measured speed is below the startup target and
   `startup_boost_speed` exceeds the startup target, enter `BOOSTING`. Send a
   1.0 m/s speed command by default, matching full-forward joystick input in this
   repository's `joy_teleop.yaml` (axis scale 1.0), with zero steering. This is a
   motor speed request, not a duty-cycle or current override. Once measured
   speed reaches `startup_speed`, immediately return the command to that target
   and begin the settling check. By default there is no duration cutoff: keep
   holding RB and the same boost command continues until the target is reached.
   A positive `startup_boost_duration` optionally enables a boost timeout.
   Only one boost is issued per RB hold. If already at or above the target, with boost disabled,
   or with a startup target at least as high as the boost, use the normal
   `STARTUP` speed ramp at `startup_acceleration` instead. Steering remains zero.
3. Once the command is at the target and measured speed reaches or exceeds it,
   enter `STABILIZING` and start the hold timer. Speed fluctuations no longer
   reset this timer. Only measured speed at or below
   `startup_zero_speed_threshold` (0.1 m/s by default) clears the timer while
   autonomous enable and fresh feedback remain valid. After a near-stop, wait
   for measured speed to reach the target again before restarting the timer.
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
`virtual_reference_speed`; both default to an effective 0.6 m/s. In waypoint
mode, the waypoint file remains fixed and is not relocated at experiment start.

The existing `virtual_lane_change_delay` is measured from the first published
controller command, not from node startup, acceleration, or scene preparation.
The first reference uses experiment time zero. Subsequent references use the
time at the start of their calculation, stored as `reference_time_sec`.
The default delay is 2.0 seconds; use `virtual_lane_change_delay:=0.0` to include
the lane-change target in the first command.

This timing definition describes software command publication, not physical
motor response or acknowledgement by the mux. The scene origin is the measured
pose used to compute the first command; it is not relocated after the solve.

The boost command is limited by the vehicle speed limit. Its default command
is 1.0 m/s until measured speed reaches the configured startup target (0.6 m/s
by default). There is no intermediate exit speed or default duration cutoff.
Set `startup_boost_speed:=0.0` to disable it.
After reaching the target, no automatic repeated pulses are issued if the car
stalls again. Both `startup_boost_duration` and `startup_timeout` now default to
0.0 (disabled); positive values re-enable the corresponding duration limits.
The boost stays at its configured value rather than increasing with time.
RB release, LB takeover, and stale feedback still stop the autonomous command.
The vehicle needs a straight run-up area.

## Starting the controller after a manual run-up

Starting MPC or RPC while holding LB does not transfer control away from the
joystick. The new node performs synthetic warmup and waits for autonomous
enable. Keep LB held while manually driving; then release LB and hold RB to
hand over to the program. Holding both buttons keeps manual priority and
resets the program's startup/settling state.

At RB handover, the measured speed determines the next action. With the default
0.6 m/s initial speed, a lower speed receives the 1.0 m/s boost until it reaches
0.6 m/s. A speed already at the target starts the settling check. A higher speed
gets a 0.6 m/s command and can start the hold timer immediately because the
target has already been reached or exceeded. After initially reaching the
target, every case requires 1.0 second of continued forward motion above
0.1 m/s before scene creation. The actual initial speed can differ from the
requested startup speed; the first CSV state records that measured value.
This replaces the previous +/-0.05 m/s speed-error tolerance rule. Manual driving,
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
solves and failed RPC inferences during the experiment are also recorded with
an English `status` value and empty unavailable output fields. Files close
on RB release, LB takeover, feedback loss, or node shutdown. If file creation
or writing fails with logging enabled, the experiment aborts.

## Timing columns

- `controller_compute_ms`: Complete algorithm time. For MPC this includes
  motion prediction, CVXPY parameter updates, and the OSQP call. For RPC this
  includes the actual one-step control inference and the future trajectory
  rollout.
- `solver_internal_ms`: OSQP's internal solver time reported by CVXPY. This is
  populated only for MPC.
- `control_inference_ms`: One feature construction and one neural network
  inference used for the actual RPC command. This is the fair RPC value to
  compare against the time needed by MPC to obtain its actual command.
- `prediction_rollout_ms`: RPC-only future trajectory generation. The already
  computed first command is reused, so the rollout does not infer the first
  command a second time.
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

The existing 0.6 m/s reference and 0.3 m lane shift remain the DPC scene defaults.
The provided model's training speed grid is 1--5 m/s and its example lane shift
is 0.8 m. These default low-speed tests are not guaranteed by that training
coverage. See `src/dpc/README.md` and the unchanged model card for deployment
limits, rear-axle pose requirements, and the hardware verification procedure.

## ROS parameters

Both launch files expose the same startup parameters:

| Parameter | Default | Meaning |
| --- | --- | --- |
| `warmup_iterations` | `3` | Synthetic controller calculations before waiting for RB |
| `startup_speed` | `-1.0` | Initial speed in m/s; -1 uses the tracking reference |
| `startup_acceleration` | `0.5` | Speed-command ramp rate in m/s^2 |
| `startup_boost_speed` | `1.0` | Breakaway speed command in m/s; 0 disables boost |
| `startup_boost_duration` | `0.0` | Optional boost duration limit in s; 0 disables |
| `startup_zero_speed_threshold` | `0.1` | Near-zero speed in m/s that resets the hold timer; must be below startup speed |
| `startup_stable_duration` | `1.0` | Required motion-hold duration after reaching the target in s |
| `startup_timeout` | `0.0` | Optional startup/settling duration limit in s; 0 disables |
| `virtual_reference_speed` | `0.6` | Scenario speed target in m/s |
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

The default 0.6 m/s experiment uses boost until the target is reached. Both nodes
accept the same parameters:

```bash
ros2 launch rpc rpc_launch.py \
  startup_boost_speed:=1.0 startup_boost_duration:=0.0 startup_timeout:=0.0 \
  virtual_reference_speed:=0.6
```

The boost continues until the measured startup target is reached while RB is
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
