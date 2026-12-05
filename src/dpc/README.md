# DPC controller for F1TENTH

This standalone ROS 2 package deploys the supplied
`F1TENTH_DPC_Deployment_2026-11-30.zip` model. It does not require the RPC
package, the training project, CVXPY, or an MPC solver at runtime.

The checkpoint SHA-256 is
`d8e9d74a02726a7ac90d4ace17516a1df3e5793e46273b29666ec735fb40f26c`.
The unchanged deployment model card is installed as `models/model_card.json`.

## Build, verify, and launch

Use the Python interpreter used by ROS 2. NumPy and a compatible PyTorch build
must already be available in that interpreter. On Jetson, retain the NVIDIA
build compatible with JetPack; do not replace it with an arbitrary desktop wheel.
The adapter uses basic Linear/GELU layers and safe `weights_only=True` loading.
The original bundle specifies PyTorch 2.5 or newer. Other target versions must
pass the supplied inference check before driving; compatibility is not assumed.

```bash
colcon build --packages-select dpc
source install/setup.bash
ros2 run dpc verify_model.py
ros2 launch dpc dpc_launch.py
```

The verification command evaluates the five supplied known input/output cases,
checks the sequence rollout and speed conversion, and does not publish commands.
For a source-tree check without ROS, add `src/dpc` to `PYTHONPATH` and run
`python src/dpc/scripts/verify_model.py`.

Optional launch settings:

```bash
ros2 launch dpc dpc_launch.py \
  device:=cpu cpu_threads:=1 virtual_reference_speed:=2.0 \
  virtual_lane_width:=0.3 virtual_lane_change_delay:=2.0
```

`model_path`, `control_period`, `joy_topic`, `save_run_data`, `log_directory`,
`warmup_iterations`, and the existing MPC/RPC startup arguments are also exposed.
Use `device:=cuda` only with a verified compatible PyTorch/CUDA installation.

## Sequence inference and units

The policy receives six float32 features in exactly the bundle's order:
`[0, lateral_error, speed, heading_error, 0, speed_reference]`. The node projects
map-frame poses into the reference road frame. Positive lateral position and
steering mean left; positions are meters, speed is m/s, yaw and steering are
radians, and acceleration is m/s^2. There is no extra normalization.

One network evaluation outputs all eight `[acceleration, steering_angle]` pairs.
The first pair controls the car. The complete already-predicted sequence is
propagated through the rear-axle bicycle model to publish a 1.6 s prediction.
This is an open-loop sequence rollout, not eight recursive network evaluations.
The full sequence is recomputed from the latest state every control cycle.

The prediction step is the checkpoint's `model_dt=0.2 s`. Following the supplied
deployment interface, the speed command is
`clip(measured_speed + acceleration * control_period, 0, 6)`, with a default
command period of `0.1 s`. These are separate time scales. The existing MPC/RPC
nodes currently use their 0.2 s model step for that conversion; this package
does not silently change them. Account for this interface difference in comparisons.

Future virtual reference positions advance at the requested reference speed,
matching the corrected MPC reference rather than an overspeeding measurement.

## Startup and recording

The existing experiment lifecycle and CSV writer are copied unchanged so each
controller package can be built independently:

1. Run three synthetic sequence-inference/rollout warmups, without driving,
   creating the real scene, or writing experiment CSV data.
2. Hold RB to start. Ramp the speed command at 3.0 m/s^2 to the 2.0 m/s target,
   with zero steering, and continue requesting 2.0 m/s until measured speed
   enters the inclusive 1.9--2.1 m/s band. The ROS parameter
   `startup_speed_tolerance=0.1` sets this band around the startup target; it
   does not change the 2.0 m/s speed command. An initial overspeed above 2.1 m/s
   must return to the band first. Actual physical acceleration depends on the vehicle. The optional
   1.0 m/s boost is below the target and therefore inactive by default. Optional
   boost and startup time limits are disabled by default, as in MPC/RPC.
3. After first entering the band with the speed command at its target, keep
   moving for one second. Only measured speed at or below 0.1 m/s resets the
   timer; entry into the band is required again after a near-stop. Other speed
   fluctuations do not reset the timer. This is an entry-band check, not a
   continuous one-second speed-stability requirement.
4. Generate the real scene from the current pose, infer the first sequence,
   and begin experiment time at the first successful controller publication.
   The first CSV row has experiment time zero. Change the target lane after
   two seconds of formal control.
5. Release RB, take over with LB, lose fresh feedback, or encounter invalid
   inference to end the experiment. A new qualified RB hold creates a new scene
   and a new CSV. Normal node shutdown also closes the file.

Files are named `DPC_YYYYMMDD_HHMMSS_microseconds.csv` and saved by default to
`~/.ros/f1tenth_controller_logs`. Column names and content are English and use
the same schema as MPC/RPC. `control_inference_ms` measures one whole-sequence
network evaluation, while `prediction_rollout_ms` measures model propagation
without additional network calls. Full reference, predicted state and predicted
control sequences are recorded separately from the actual first command.

## ROS and RViz interfaces

- Subscribe: `/pf/pose/odom` (`nav_msgs/Odometry`) and `/joy` (`sensor_msgs/Joy`).
- Publish: `/drive` (`ackermann_msgs/AckermannDriveStamped`).
- Marker topics: `ref_trajectory`, `opt_trajectory`, `ref_target_point`.
- MarkerArray topics: `virtual_road`, `ref_goal_points`.
- Default visualization frame: `map`.

Existing RViz display items can be reused. Only run one autonomous controller
at a time because MPC, RPC and DPC share `/drive` and visualization topics.

## Training and physical deployment limits

The supplied model was trained for straight-road lane keeping and lane changes,
with initial/target speed grid 1, 2, 3, 4 and 5 m/s. The default 2.0 m/s scene
target is in that grid, but the current 0.3 m lane shift differs from the
bundle's 0.8 m example. Membership in the training speed grid does not establish
validated real-vehicle performance at this operating point.

The state position must represent the rear-axle center. If odometry refers to
another point, apply the measured rigid offset upstream before using its pose.
Confirm speed feedback, steering sign, geometry and actuator mapping on the car.
Waypoint mode uses the existing file interface but is unvalidated: this model
has no curvature preview, collision avoidance, or track-boundary constraints.

Keep the existing deadman/mux and emergency stop available. Neither the supplied
simulation results nor local software tests establish real-vehicle safety or
closed-loop tracking performance. Hardware validation remains required.
