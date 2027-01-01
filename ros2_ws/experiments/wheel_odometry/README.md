# Mapping Bot wheel odometry evaluation

The simulated `/odom` tracked a slow straight drive closely on the stock floor. Turning error was large enough to make the square look closed in odometry while the axle missed the start by roughly a quarter meter on that same floor. The physical firmware and ROS adapter currently have no encoder data path. With that path added and calibrated, wheel odometry can provide short-term relative motion for localization. A stable map pose requires environmental observations that can correct drift.

## What the stack estimates

Gazebo's drive joints expose their accumulated angles through the custom `WheelEncoders` hardware plugin. At 256 decoded counts per wheel revolution, it rounds each accumulated angle to the nearest tick. At 0 counts per revolution, it passes through the continuous simulated joint angle. The nominal radius is 34.46 mm, which gives 0.846 mm of wheel travel per tick. The nominal wheel separation is 132.38 mm, so one tick of left–right differential travel gives about 0.366° of inferred yaw.

The ROS 2 `diff_drive_controller` uses position feedback with `open_loop: false`. It computes forward travel as the mean of the two wheel travels and yaw change as their difference divided by wheel separation. It integrates those increments into `/odom`. In the benchmark, the controller sees simulated wheel motion while the reference is Gazebo's world pose of the axle midpoint, sampled independently of the controller. [Jazzy controller documentation](https://control.ros.org/jazzy/doc/ros2_controllers/diff_drive_controller/doc/userdoc.html)

## Method

The experiment used ROS 2 Jazzy and Gazebo Harmonic 8.11.0 with the default DART physics engine and the model/controller settings at commit `30aa17e`. It covered 60 trials, with two repetitions of each combination of floor, command pattern, and encoder setting. Each run launched a fresh robot and world and allowed about one second of settling after data became available. The camera rendering system was disabled for the matrix. The launch, dynamics model, controller, and command topic were shared with manual simulation. [Gazebo Harmonic physics engines](https://gazebosim.org/api/sim/8/physics.html)

Only the floor collision's friction settings changed across surfaces. The stock floor uses the SDFormat default of 1.0 for both `mu` and `mu2`. Both coefficients were set to 0.10 or 0.01 for lower-grip stress tests. The drive wheels and caster kept the repository's coefficients of 1.0. These are solver inputs and have no measured correspondence to particular flooring materials. DART reads these settings from `surface/friction/ode` in this Gazebo release. [Gazebo Physics 7 DART implementation](https://github.com/gazebosim/gz-physics/blob/gz-physics7/dartsim/src/SDFFeatures.cc#L851-L869)

| Scenario | Stamped `/cmd_vel` pattern |
|---|---|
| Straight | 0.12 m/s forward for 8 s, nominally 0.96 m |
| Pivot | +0.7 rad/s for one nominal revolution, zero commanded translation |
| Arc | 0.12 m/s and +0.7 rad/s for one nominal circle |
| Square | Four 0.36 m straight legs, each followed by a nominal 90° clockwise pivot, with brief stops |
| Reversals | Forward and backward at 0.24 m/s with stops, then opposite arcs and pivots up to 1.8 rad/s |

The runner schedules commands on simulation time and targets a 40 ms publication interval. It records timestamped `/odom` poses and takes the top-level `mapping_bot` pose from Gazebo's `/world/flat/dynamic_pose/info`. That model origin coincides with `base_link`. The runner extracts x, y and yaw, unwraps yaw, interpolates Gazebo samples to the odometry timestamps, and aligns the two trajectories once at their first synchronized poses before motion. Each trial includes one second of commanded stop after motion. Position RMSE uses Euclidean XY error over the recorded window. Signed yaw error is odometry minus Gazebo, with accumulated turns preserved. The runner checks that the quantized wheel positions reported on `/joint_states` lie on the requested encoder grid.

## Results

Each cell shows **XY RMSE / signed final yaw error** with the default 256-count encoders, averaged over two runs. Yaw and translation need separate checks. For example, the robot stays near the same XY position in a pivot even when the heading estimate diverges by tens of degrees.

| Scenario | Stock floor | Floor μ = 0.10 | Floor μ = 0.01 |
|---|---:|---:|---:|
| Straight | 0.09 cm / 0.0° | 0.93 cm / +0.1° | 9.26 cm / +0.1° |
| Pivot | 0.58 cm / −47.5° | 0.55 cm / +38.2° | 0.30 cm / +64.2° |
| Arc | 11.41 cm / −65.5° | 3.42 cm / −5.9° | 25.43 cm / +64.8° |
| Square | 14.98 cm / +64.1° | 10.56 cm / −40.0° | 34.48 cm / −122.4° |
| Reversals | 1.36 cm / +8.3° | 4.66 cm / −25.1° | 18.03 cm / −42.1° |

![Gazebo ground truth and wheel odometry for straight drives, pivots and square loops on three floors](data/comparison.png)

The figure shows the first 256-count trial for each case. Dots mark square-loop endpoints.

- **Straight driving.** The stock floor held peak error below 2 mm over roughly 0.96 m. The lowest-grip floor reached 10.3 cm of error during the drive. The robot kept moving after the wheel estimate plateaued, and the error fell to about 3.2 cm by the final sample. An endpoint check alone would miss the larger error during motion.
- **Turning.** On the stock floor the nominal 360° pivot measured about 408° in Gazebo, while `/odom` reported about 360°. The lowest-grip floor gave about 297° of actual rotation for the nominally identical command. A separate stock pivot with the camera running reproduced the 47.4° yaw error. The friction setting changed the direction of the error, so a single turn-scale correction fitted to this simulation would fail across the tested conditions.
- **Loop closure.** The square looked almost closed in `/odom` for all three surfaces. On the stock floor the axle ended 23–26 cm from where it started, versus 1.5–2.0 cm in `/odom`. On the lowest-grip floor it ended 47–51 cm from the start, versus 0.7–2.0 cm in `/odom`.

**Continuous wheel feedback left the turning errors in place.** With quantization disabled, mean final pivot errors were −47.6°, +38.2°, and +64.2° on the stock, 0.10 and 0.01 floors respectively. Across the matrix, switching feedback settings changed mean XY RMSE by at most 3.9 mm for a given scenario and floor. Increasing encoder resolution alone cannot correct the observed mismatch between wheel rotation and chassis motion.

The sweep is a comparison within one simulator and robot model. The runs used uniform flat floors and idealized wheel velocity actuation. The measurements capture chassis pose and wheel-based motion, so individual contact forces and accuracy on physical floors remain unmeasured.

[Per-run metrics](data/metrics.json) · [Timestamp-aligned pose samples](data/aligned_poses.csv.gz)

## Sim-to-real transfer

**The current physical ROS adapter cannot publish wheel odometry.** It converts the sign of a command to a fixed-PWM forward, backward, or pivot action, stops on mixed linear/angular commands, and publishes ultrasonic range. The ESP32 firmware has IMU telemetry but no wheel encoder counts, and the ROS adapter drains the IMU samples without publishing them. The older Python command and IMU pose estimates are separate from ROS `/odom`. See [the serial adapter](../../src/mapping_bot_hardware/scripts/serial_drive), [the firmware](../../../Robot.ino), and [the legacy pose estimator](../../../pose_estimator.py).

Even with physical encoders installed, several effects matter:

- **Contact and geometry.** Encoders measure shaft rotation. Wheel spin, sideways skid, a wheel lifting or crossing a seam, and caster swivel or scrub can change the relationship between wheel travel and chassis travel. The DART contact model, simplified collision cylinders, and assumed mass and inertia leave the exact simulated turning error uncalibrated for hardware. An effective radius mismatch of 1% between wheels on a 132 mm track can cause about 4.3° of heading change and 3.8 cm of lateral displacement over 1 m of nominal straight travel, even with perfect count capture. Effective rolling radius depends on tire condition and load. Effective track width depends on how the wheels contact the floor when turning. [Borenstein and Feng's measurement and calibration study](https://web.cecs.pdx.edu/~mperkows/CLASS_479/S2006/Paper-correction-odometry-error.pdf)
- **Encoders and telemetry.** Measure decoded counts per wheel revolution, including any gearbox and quadrature multiplier, and verify sign on both sides. Low-speed count steps add velocity jitter. Real wiring, missed edges, reset or rollover, backlash, and stale or delayed serial samples can damage position or time continuity. Use both cumulative counts from the same MCU-timestamped sample, detect resets and dropouts, and verify units and joint direction. Accumulated counts can recover displacement across a missed packet if the counters themselves remain valid.
- **Actuation.** Gazebo tracks wheel velocity targets. On hardware, PWM deadband, unequal motors, battery sag, saturation and acceleration limits change the executed motion. Independent wheel velocity targets and measured wheel joint states are needed to run the simulated controller's command interface on the robot. Closed-loop wheel speed control improves repeatability but cannot measure slip.
- **Localization and uncertainty.** Calibrated wheel odometry can supply short-term `odom → base_link`. The simulation wheel twist covariances are starting values for the EKF and need to be remeasured on hardware. A calibrated gyro can help constrain short-term yaw, but will drift and cannot recover common-mode longitudinal slip. For a stable pose in a maze or map, add independent observations such as fixed visual landmarks or range-scan matching through a localization or SLAM system that owns `map → odom`. [Jazzy controller covariance settings](https://control.ros.org/jazzy/doc/ros2_controllers/diff_drive_controller/doc/userdoc.html), [ROS REP 105](https://www.ros.org/reps/rep-0105.html)

For a hardware acceptance test, capture axle pose against an independent overhead camera or motion-capture reference. Verify counts on a stand, then calibrate left/right rolling scale on measured straight runs and effective track width on turns. Repeat squares in both directions and test arcs, starts and reversals on the intended maze floor, across representative loads and battery states. Reserve runs for validation and compare peak path error, endpoint error, and heading error against the application's clearance and mapping error budget. Physical accuracy remains unmeasured.

## Reproduce

Build and source the [ROS workspace](../../README.md), then run these commands from the repository root. They use the installed launcher's optional `world_file` argument. Each invocation owns its Gazebo partition and uses the specified unused ROS domain. The plotting step needs NumPy and Matplotlib.

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
export GZ_IP=127.0.0.1

experiment=ros2_ws/experiments/wheel_odometry
output="$(mktemp -d)"
for surface in stock mu_0.10 mu_0.01; do
  for counts in 256 0; do
    /usr/bin/python3 "$experiment/run.py" "$output" \
      --surface "$surface" --counts "$counts" --domain 78 --repeat 2
  done
done
/usr/bin/python3 "$experiment/summarize.py" "$output" "$output/summary"
```

Add `--scenario pivot` to run that scenario alone, or `--resume` to keep completed runs after an interruption. Each trial writes compressed aligned poses, metrics, and launch logs to the output directory.

## IMU fusion

The simulation EKF uses encoder forward speed, zero lateral speed with a soft covariance, and the simulated MPU6050 yaw rate. It publishes `/odometry/filtered` at 50 Hz and owns `odom → base_link`. Gyro yaw rate and encoder speed constrain relative motion, so yaw and position remain subject to drift. The benchmark uses Gazebo world pose only as a reference. [robot_localization configuration](https://docs.ros.org/en/jazzy/p/robot_localization/doc/configuring_robot_localization.html) · [Gazebo IMU](https://gazebosim.org/docs/harmonic/sensors/#imu-sensor)

The velocity rolling mean was shortened from ten to four encoder updates to reduce lag. Publishing each controller update at 50 Hz avoids uneven sampling of the quantized speed. The EKF uses standard deviations of 0.01 m/s for wheel forward speed, 0.02 m/s for the lateral constraint, and 0.01 rad/s for the gyro, with the default process covariance. The forward value covers the scale of quantization over the 80 ms wheel window. The gyro value allows for simulated dynamics beyond the injected 0.003 rad/s white noise.

The slip monitor aligns the center of the rolling wheel measurements with the IMU time series. Over a shared 0.35 s window, it checks the mean encoder yaw rate against the mean gyro yaw rate and flags a difference of at least 0.07 rad/s. For longitudinal slip, it compares the change in wheel forward speed with the integral of forward acceleration after subtracting the stationary baseline. It warns at 0.08 m/s. The low-traction trials showed that a yaw mismatch can have either sign.

Pitch changes, vibration, and rapid maneuvers can also produce a longitudinal warning. The accelerometer reports changes in speed over short windows. During sustained constant-speed wheel spin, the signal can drop below threshold even if the chassis remains stationary. An EKF alone cannot reliably infer absolute forward speed from these signals during sustained slip. Recovering translation then requires an independent speed or position reference, such as a passive tracking wheel or visual odometry.

### Tuned Gazebo results

With 256 counts per revolution, each row below compares the two estimates from the same run. Position error is XY distance to Gazebo ground truth.

| Surface and maneuver | Wheel → EKF final yaw error | Wheel → EKF XY RMSE | Wheel → EKF final XY error |
|---|---:|---:|---:|
| Stock straight | 0.00° → +0.12° | 0.09 → 0.27 cm | 0.04 → 0.44 cm |
| Stock pivot | −47.43° → −0.47° | 0.58 → 0.58 cm | 0.09 → 0.09 cm |
| Stock square | +63.50° → +0.40° | 14.91 → 0.40 cm | 23.86 → 0.39 cm |
| Stock reversals | +8.87° → −0.08° | 1.27 → 1.13 cm | 2.00 → 1.14 cm |
| μ = 0.01 pivot | +64.24° → −0.31° | 0.30 → 0.30 cm | 0.35 → 0.35 cm |
| μ = 0.01 square | −120.06° → +0.13° | 33.75 → 5.61 cm | 47.87 → 4.20 cm |

Both zero-friction straight trials left the axle effectively stationary while the wheels reported about 0.96 m of travel. Longitudinal warnings began within 0.08 s of the start command, cleared as wheel speed settled, and returned when the wheels stopped. No longitudinal warnings occurred in the stock straight run. The stock square and reversal runs also produced occasional longitudinal warnings. The zero-friction EKF still accumulated about 0.97 m of false translation because the diagnostic does not change its wheel speed input.

### Run the fusion comparison

Use the same build and setup commands as above, with a fresh output directory.

```bash
experiment=ros2_ws/experiments/wheel_odometry
output="$(mktemp -d)"
/usr/bin/python3 "$experiment/run.py" "$output" --domain 78 --surface stock --fusion \
  --scenario straight --scenario pivot --scenario square --scenario reversals
/usr/bin/python3 "$experiment/run.py" "$output" --domain 78 --surface mu_0.01 --fusion \
  --scenario pivot --scenario square
/usr/bin/python3 "$experiment/run.py" "$output" --domain 78 --surface mu_0.00 --fusion \
  --scenario straight --repeat 2
```

`--fusion` adds the filtered trajectory, per-sample residuals and warning flags in `slip.csv`, and a side-by-side comparison in `metrics.json`.

### Compare the camera-assisted EKF

`--visual-fusion` runs two copies of the planar EKF on the same Gazebo run. The baseline receives raw wheel twist. The camera-assisted EKF receives wheel twist with a zero forward-speed measurement substituted during confirmed visual stationarity and sustained wheel motion. Both use the same gyro and filter settings. Gazebo axle pose is the reference for both estimates.

With 256 encoder counts per revolution, the zero-friction trials produced these errors while the chassis stayed effectively still.

| Zero-friction trial | Baseline XY RMSE | Camera-assisted XY RMSE | Baseline final XY error | Camera-assisted final XY error |
|---|---:|---:|---:|---:|
| 1 | 60.4 cm | 18.6 cm | 96.7 cm | 34.0 cm |
| 2 | 60.2 cm | 6.0 cm | 96.4 cm | 7.7 cm |

The first wheel corrections arrived 0.44 and 0.52 seconds into the runs. Correction gaps during missed frames account for some of the remaining drift. The constraint changed zero wheel samples during the workshop crawl, straight, pivot, and reversals, during the low-traction straight and square, and during the run without camera frames. The paired XY RMSE differed by less than 0.02 cm across those seven trials.

```bash
experiment=ros2_ws/experiments/wheel_odometry
output="$(mktemp -d)"
xvfb-run -a /usr/bin/python3 "$experiment/run.py" "$output/slip" \
  --domain 78 --visual-fusion --surface mu_0.00 --scenario straight --repeat 2
xvfb-run -a /usr/bin/python3 "$experiment/run.py" "$output/workshop" \
  --domain 78 --visual-fusion --world workshop --surface stock \
  --scenario crawl --scenario straight --scenario pivot --scenario reversals
xvfb-run -a /usr/bin/python3 "$experiment/run.py" "$output/traction" \
  --domain 78 --visual-fusion --surface mu_0.01 --scenario straight --scenario square
/usr/bin/python3 "$experiment/run.py" "$output/no-camera" \
  --domain 78 --visual-fusion --camera-off --surface stock --scenario straight
```

`metrics.json` records `filtered` for the baseline and `visual` for the camera-assisted EKF. `wheel_twists.csv` records both EKF wheel inputs at matched timestamps, and `visual_status.csv` records the camera verdicts and constraint state. `--camera-off` exercises the wheel pass-through with no image frames.
