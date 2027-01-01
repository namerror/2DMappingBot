# Ongoing Work

## Improve localization

Use the [Gazebo wheel odometry benchmark](../ros2_ws/experiments/wheel_odometry/README.md) as the baseline for comparing estimators. Prioritize heading error during turns and position drift on closed paths.

### IMU fusion in simulation

- [x] Publish simulated MPU6050 gyro and accelerometer data with Gazebo timestamps and base-aligned axes.
- [x] Fuse encoder forward speed and gyro yaw rate in a planar `robot_localization` EKF. The EKF owns `odom → base_link`.
- [x] Compare wheel and gyro yaw rates for turn slip and compare changes in wheel speed with short-window IMU acceleration for longitudinal slip. See the [Gazebo fusion results](../ros2_ws/experiments/wheel_odometry/README.md#imu-fusion).

### Physical wheel odometry and IMU fusion

- [ ] Add encoders to both drive wheels and verify decoded counts per wheel revolution and direction. Send synchronized, timestamped cumulative counts from the ESP32 and handle counter resets and stale samples.
- [ ] Add independent wheel velocity targets and measured wheel states to the hardware interface so the ROS 2 drive controller can publish wheel odometry on the physical robot.
- [ ] Calibrate the effective left and right wheel radii and track width using measured straight runs and clockwise and counterclockwise turns or squares. Reserve separate runs to validate the calibration on the intended maze floor.
- [ ] Publish timestamped MPU6050 gyro data in ROS 2. Verify axis alignment, estimate stationary bias, and measure sensor uncertainty.
- [ ] Carry the planar EKF and slip diagnostics over to the physical robot. Retune covariances and thresholds on logged runs with calibrated IMU bias and axis alignment.

### Camera motion diagnostics and position correction

- [x] Compare sparse visual motion against wheel speed and gyro yaw rate in simulation. Use a fixed camera pose for the comparison and report disagreements on `/diagnostics`. [Run the visual motion monitor](../ros2_ws/README.md#visual-motion-diagnostics-and-ekf-fusion).
- [x] Compare the camera-assisted and baseline EKFs on the same Gazebo runs. Enable the forward-speed constraint for the fixed-camera simulation. [Paired benchmark](../ros2_ws/experiments/wheel_odometry/README.md#compare-the-camera-assisted-ekf).
- [ ] Bring up the physical XIAO ESP32-S3 Sense camera feed, secure the pan and tilt at a fixed pose for the first tests, and calibrate the camera intrinsics and camera-to-base transform.
- [ ] Measure false stationary detections and detection delay on the physical robot during slow forward motion, pivots, stops, and sustained wheel spin. Use independent ground truth to validate the visual forward-speed constraint before enabling it on hardware.
- [ ] Place AprilTags at surveyed locations in the test maze. Use detections to correct the map pose while wheel and gyro odometry carry the robot between sightings.
- [ ] If the maze needs to run without markers, evaluate visual SLAM with loop closure on its wall textures and lighting. Evaluate 2D lidar and SLAM Toolbox if visual tracking is unreliable.

### Passive tracking wheel

- [ ] If forward slip still limits accuracy, compare drive wheel odometry with a dedicated spring-loaded passive tracking wheel. Consider two perpendicular tracking wheels plus the gyro if lateral motion also needs to be measured.
- [ ] If reusing the rear caster, measure both wheel rotation and swivel angle. Account for the caster's offset from the drive axle, and test for scrub and delayed swivel during pivots and reversals.

### RGB-D odometry with RTAB-Map

- [ ] Evaluate the indoor metric checkpoint of Depth Anything V2 on the fixed camera feed. Compare predicted depth with measured ranges in the maze and check frame-to-frame scale consistency. [Depth Anything V2 metric depth](https://github.com/DepthAnything/Depth-Anything-V2/tree/main/metric_depth)
- [ ] Register the inferred metric depth image to the RGB image, preserve the image capture timestamp, and publish both with the matching `CameraInfo`. Feed them to RTAB-Map's `rgbd_odometry` node and compare the resulting relative pose with Gazebo or overhead-camera ground truth. Use a simulated or measured RGB-D stream as a reference for the inferred-depth experiment. [RTAB-Map ROS 2 odometry](https://github.com/introlab/rtabmap_ros/tree/ros2/rtabmap_odom)
- [ ] If the odometry is reliable, evaluate fusing its planar motion into `robot_localization` with validated covariance and tracking-loss handling. Keep the EKF as the publisher of `odom → base_link`, and evaluate loop closure separately for map pose correction.

### Localization validation

- [ ] Repeat the benchmark maneuvers against independent physical ground truth such as an overhead camera. Compare wheels only, wheels plus gyro, and wheels plus gyro with landmark corrections. Measure heading error, peak path error, and final position error across drive patterns and floor conditions.

## Print and bench-test the camera mount

Use the existing [refined assembly](../2wd_robot/2wd_robot_refined.FCStd) and printable parts linked below. Measure the actual servos, horns, screws, and camera board before printing. Aim for about 180° total yaw travel with the camera facing forward at midpoint. Bench-test each stage and measure the usable yaw and pitch ranges before setting physical software limits. Check chassis and electronics clearance, cable slack, and play across the assembled sweep.

### Hardware for one prototype

| Location | Modelled hardware | Quantity |
|---|---|---:|
| Deck | M3 × 10 socket head, two flat washers and one hex nut per bolt | 2 sets |
| Yaw ears | 8 mm self-tapping screw | 2 |
| Pitch ears | 6 mm self-tapping screw | 2 |
| Servo shafts | 5 mm centre screw supplied with servo, verify length | 2 |
| Horn arms | 4 mm self-tapping screw | 4 |
| Bezel | 6 mm self-tapping screw | 2 |

Lengths are measured under the head. All small screws are provisional, with simplified 1.56 mm cores, 3.7 mm heads (4 mm for centre screws) and no thread geometry. Check the actual thread, pilot diameter, head clearance and engagement on scrap before printing the set. Use the matching servo shaft screws. The STEP body measures 11.8 × 22.5 mm with 27.2 mm between ear holes. Both horn references assume a 22 mm double arm, 2 mm thick, with screws at ±8 mm and a mounting face 31.9 mm from the servo base. Verify those dimensions against the supplied horns.

### Assembly order

1. Print [YawBridge](../2wd_robot/camera/YawBridge.stl) flat on its base. Use the two approximately 4 mm deck holes 48 mm apart at Y −102.805 mm. Seat a washer in each flange recess, insert the bolts from above and fit the other washers and nuts below.
2. Route the yaw lead through the right support before seating the servo with its output on the right. Secure the ears and tie the lead to the upright tab behind the right bolt.
3. Centre yaw. Screw [PitchSaddle](../2wd_robot/camera/PitchSaddle.stl) to the fore-and-aft horn through the recessed seats. Fit the horn to the shaft and insert the centre screw through the 5 mm opening. Test yaw with a dummy load before adding pitch.
4. Feed the pitch servo body through the window from +X, secure the ears and use the slot below the servo for lead restraint. Centre pitch. Screw [CameraCradle](../2wd_robot/camera/CameraCradle.stl) to the vertical horn and fit its centre screw before installing the board.
5. Place the 17 × 21 mm board against the backplate with USB up and the lens forward. Fit [CameraBezel](../2wd_robot/camera/CameraBezel.stl) from the front with its tie slot at upper right. Check the rails seat against the cradle without pressing components or flex cable. Install the two side screws. The bezel assumes 2 mm board thickness and an 18 × 11.6 mm front opening. Check the physical camera module before tightening.
6. Thread a narrow tie through the aligned bezel and cradle slot for the USB lead. Leave a service loop at each moving joint. Move both axes by hand to check slack and connector access.
