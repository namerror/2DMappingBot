# Mapping Bot on ROS 2 Jazzy

## Build and drive in simulation

From the repository root, use a terminal outside the legacy Python virtual environment. Jazzy uses Ubuntu's system Python.

```bash
source /opt/ros/jazzy/setup.bash
cd ros2_ws
colcon build --symlink-install --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
ros2 launch mapping_bot_bringup sim.launch.py
```

If dependencies are missing, run `rosdep install --from-paths src --ignore-src -r -y --rosdistro jazzy` from the workspace before building. Pass `gui:=false rviz:=false` to disable both windows. On a machine without a display, prefix the launch command with `xvfb-run -a` so Gazebo can still render the camera.

The default workshop has a 9 × 7 m floor, two openings into a receiving bay, and space to drive under the benches. The world keeps the internal name `flat` for the spawn service. To use the original open test floor with two camera targets, add `world_file:="$(ros2 pkg prefix --share mapping_bot_bringup)/worlds/flat.sdf"` to the launch command. Edit `src/mapping_bot_bringup/scripts/workshop.py` and rebuild to change the workshop layout.

![Workshop from the robot camera at spawn](../docs/workshop-camera.png)

In another terminal, source Jazzy and `ros2_ws/install/setup.bash`, then run stamped teleop with simulation time.

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
  -p stamped:=true -p frame_id:=base_link -p use_sim_time:=true \
  -p speed:=0.12 -p turn:=0.7
```

Use `i` to drive forward, `,` to reverse, `j` and `l` to pivot, `u` or `o` for arcs, and `k` to stop. Hold keys to repeat commands. The controller stops after 0.5 seconds of simulation time without a fresh stamped command.

```bash
ros2 control list_controllers
ros2 topic echo /joint_states --once
ros2 topic echo /odom --once
ros2 topic echo /odometry/filtered --once
ros2 run tf2_ros tf2_echo odom camera_optical_frame
```

The joint state broadcaster and drive controller should be active. `diff_drive_controller` accepts `geometry_msgs/msg/TwistStamped` on `/cmd_vel` and computes `/odom` from simulated wheel encoder positions. Gazebo provides the simulation clock. RViz uses the fused transform published by the EKF.

## Simulated wheel encoders

Both drive wheels default to **256 decoded counts per wheel revolution**, about 0.85 mm of travel per count at the CAD wheel radius. Treat 256 as provisional until the hardware counts are measured. At each controller update, the simulator rounds each accumulated wheel angle to the nearest tick. `/joint_states` reports the resulting position in radians and velocity from the change in ticks. `/odom` uses those same positions.

Set `left_encoder_counts_per_rev` and `right_encoder_counts_per_rev` at launch to match the measured counts. Set either value to `0` for continuous Gazebo feedback on that wheel. For an ideal baseline on both wheels, run the following command.

```bash
ros2 launch mapping_bot_bringup sim.launch.py left_encoder_counts_per_rev:=0 right_encoder_counts_per_rev:=0
```

The [wheel odometry benchmark](experiments/wheel_odometry/README.md) compares `/odom` against Gazebo ground truth across drive patterns and floor friction settings.

## Simulated IMU fusion and slip diagnostics

The simulated MPU6050 sits at the axle midpoint with axes aligned to `base_link`. The IMU is sampled at 100 Hz with Gaussian gyro and accelerometer noise. Keep the robot still for the first second to establish the forward acceleration baseline, which includes the gravity projection from the chassis' resting pitch. Custom worlds used with `world_file:=...` need the `gz-sim-imu-system` plugin from the stock world.

The planar EKF publishes `/odometry/filtered` and owns `odom → base_link`. It fuses forward speed, a soft zero lateral speed constraint, and gyro yaw rate. The raw wheel pose and twist remain available on `/odom`. The IMU slip monitor reports on `/diagnostics`. Once the wheels spin at constant speed, near-zero acceleration can describe either a stationary chassis or one moving at constant speed.

```bash
ros2 topic echo /imu/data_raw --once
ros2 topic echo /diagnostics
```

See the benchmark for the simulation tuning, thresholds, and how to repeat the [wheel-only and fused comparison](experiments/wheel_odometry/README.md#imu-fusion).

## Visual motion diagnostics and EKF fusion

The simulation starts `visual_motion_monitor` by default. It tracks Shi–Tomasi corners with pyramidal Lucas–Kanade optical flow and compares their displacement with wheel and gyro samples over the same image interval. Compare the `Localization: Visual motion` status on `/diagnostics` with the IMU slip warnings. The `camera_state` field reports `moving`, `stationary`, or `unknown`. The status reports likely wheel slip when the camera and gyro are quiet while the wheels report motion, or possible unmeasured motion when the camera sees movement while both other sensors are quiet. Pivots reported by the gyro count as motion.

The fixed-camera simulation enables visual EKF fusion by default. The monitor passes wheel twist through to the EKF and substitutes a zero forward-speed measurement with finite covariance when fresh images and the gyro confirm sustained wheel spin. Camera motion, ambiguous flow, and stale camera or gyro data release the constraint. A pivot continues to use the gyro for yaw. Slow translation toward distant features can produce `unknown` and retain wheel speed. Settings are in [`localization.yaml`](src/mapping_bot_bringup/config/localization.yaml).

Pass `visual_ekf_fusion:=false` to run camera diagnostics with the raw wheel EKF. `fixed_camera:=false` or `visual_motion_monitor:=false` also selects raw wheel fusion. See the [paired Gazebo benchmark](experiments/wheel_odometry/README.md#compare-the-camera-assisted-ekf) for results and reproduction commands. Physical deployment requires synchronized wheel odometry, IMU, and camera streams plus ground-truth validation.

## View and aim the camera in simulation

RViz opens the **XIAO Sense Camera** panel with the live Gazebo feed from the lens on the pitch stage. The simulation of the Seeed XIAO ESP32-S3 Sense uses 640 × 480 RGB at 15 Hz of simulation time and an estimated 65° horizontal field of view. [Seeed camera documentation](https://wiki.seeedstudio.com/xiao_esp32s3_camera_usage/)

The ROS bridge publishes frames on `/camera/image_raw` and simulated pinhole intrinsics on `/camera/camera_info`, both in `camera_optical_frame`.

To aim the simulated camera, launch with `fixed_camera:=false` to start `camera_position_controller`. Send `[yaw, pitch]` in radians from a second terminal with the workspace sourced. Positive yaw looks left and positive pitch looks down. The simulated limits are ±π/2 for yaw and ±π/4 for pitch.

```bash
# Look left and down.
ros2 topic pub --once /camera_position_controller/commands std_msgs/msg/Float64MultiArray \
  '{data: [0.45, 0.15]}'

# Return to center.
ros2 topic pub --once /camera_position_controller/commands std_msgs/msg/Float64MultiArray \
  '{data: [0.0, 0.0]}'
```

## Revise the model

The Xacro uses link-local visual meshes and joint origins from the [simulation FreeCAD assembly](../2wd_robot/2wd_robot_simulation.FCStd). The exporter converts millimetres to metres, maps CAD −Y to ROS forward and CAD +X to ROS left, and places `base_link` at the drive axle midpoint. The rear caster follows the CAD offsets, so the chassis settles at a small pitch angle in Gazebo. The URDF uses simple collision geometry and estimated masses and inertias.

After editing the CAD, regenerate the assets with FreeCAD's Python interpreter. For the Linux AppImage, run the following from the repository root with `FREECAD_APP_DIR` pointing to its mounted or extracted directory.

```bash
PYTHONPATH="$FREECAD_APP_DIR/usr/lib" "$FREECAD_APP_DIR/AppRun" python \
  ros2_ws/src/mapping_bot_description/tools/export_freecad.py
```

If the drive-wheel geometry changes, copy the generated `wheel_separation` and `wheel_radius` from `cad_geometry.yaml` into `controllers.yaml`. Recheck any hand-authored collision boxes against the new geometry. Rebuild and validate the installed description.

```bash
xacro "$(ros2 pkg prefix --share mapping_bot_description)/urdf/mapping_bot.urdf.xacro" \
  > /tmp/mapping_bot.urdf
check_urdf /tmp/mapping_bot.urdf
```

## Bench-test the existing ESP32 over USB

End the simulation session or use a separate `ROS_DOMAIN_ID` for hardware. Close other serial clients and lift the drive wheels before issuing commands. Start the adapter with the actual device path and an explicit PWM percentage. Use a low bench-tested value for your motors. The adapter waits for the ESP32's IMU calibration before accepting commands.

```bash
ros2 run mapping_bot_hardware serial_drive --ros-args \
  -p port:=/dev/ttyUSB0 -p pwm_percent:=20
```

Use the same teleop command as above with `use_sim_time:=false`. The bridge uses the sign of the requested linear or angular speed to select forward, reverse, or a pivot at the configured PWM. It sends a stop for mixed linear and angular commands, zero commands, or when commands expire after 0.25 seconds. The ESP32 retains its 150 ms timed drive commands if the USB link drops.

Verify all four directions, then stop transmitting commands and verify that the wheels stop. Repeat with USB disconnected while the wheels are lifted. Read `/ultrasonic/range_m` for received, filtered distance values in metres. The encoderless USB adapter does not publish odometry.

The original Python app and PlatformIO firmware remain available for hardware comparison. An encoder upgrade will require independent wheel velocity targets and measured wheel states over serial before a hardware `ros2_control` interface can share the simulation's drive controller.
