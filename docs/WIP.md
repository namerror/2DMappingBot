# Ongoing Work

## Planned Camera 
Start with Seeed XIAO ESP32-S3 Sense on a 180° positional micro servo. For that to work we have to design a mount for the camera and servo. The mount should be designed to fit on the robot chassis and allow for easy adjustment of the camera angle.

### Yaw and pitch mount

Prototype with two positional SG90 micro servos. Build the yaw stage first and use the second servo for pitch. Aim for about 180° total yaw travel, with the camera facing forward at the midpoint. Measure the usable range on the bench before setting the software limits.

Use the [FreeCAD library SG90 STEP model](https://github.com/FreeCAD/FreeCAD-library/blob/master/Electrical%20Parts/Servos/SG-90/Servo-sg90.step) for layout. The [SG90 and horn model](https://www.printables.com/model/727559-servo-sg90-and-arm) also provides separate STEP files for the servo and horn. Measure the actual servo body, mounting ears, hole spacing, shaft location, and supplied horn before finalizing the printed parts.

1. **Lay out both servos in the master CAD.** Use [2wd_robot_refined.FCStd](../2wd_robot/2wd_robot_refined.FCStd) to locate the yaw axis and check that the planned pitch stage and camera clear the chassis and electronics throughout the sweep.
2. **Design and print the chassis-to-yaw bracket first.** Hold the yaw servo with its shaft vertical. Reuse existing chassis holes where practical, and leave access to the mounting screws and room for the servo wire. Test the sweep with a representative load and check for interference, cable tug, and play.
3. **Design the yaw-to-pitch saddle.** Screw the saddle to the supplied yaw horn and mount the pitch servo with its shaft horizontal. Keep the pitch servo close to the yaw axis to limit wobble.
4. **Design the pitch-to-camera cradle.** Screw the cradle to the supplied pitch horn and secure the XIAO ESP32-S3 Sense board in it. Keep the camera assembly's center of mass close to the pitch axis. Check lens clearance, connector access, and cable slack through both axes of motion.

### Camera mount prototype with hardware

Open [the refined assembly](../2wd_robot/2wd_robot_refined.FCStd) and expand `CameraMount`. The end opposite the caster (−Y) is assumed forward. The yaw axis is at X 3.485, Y −102.805 mm. For manual posing, edit only the rotation in Placement. Rotate `YawStage` about Z and its child `PitchStage` about local X. Their origins are on the shafts. There are no joint limits.

#### Hardware for one prototype

| Location | Modelled hardware | Quantity |
|---|---|---:|
| Deck | M3 × 10 socket head, two flat washers and one hex nut per bolt | 2 sets |
| Yaw ears | 8 mm self-tapping screw | 2 |
| Pitch ears | 6 mm self-tapping screw | 2 |
| Servo shafts | 5 mm centre screw supplied with servo, verify length | 2 |
| Horn arms | 4 mm self-tapping screw | 4 |
| Bezel | 6 mm self-tapping screw | 2 |

Lengths are measured under the head. All small screws are provisional, with simplified 1.56 mm cores, 3.7 mm heads (4 mm for centre screws) and no thread geometry. Check the actual thread, pilot diameter, head clearance and engagement on scrap before printing the set. Use the matching servo shaft screws. The STEP body measures 11.8 × 22.5 mm with 27.2 mm between ear holes. Both horn references assume a 22 mm double arm, 2 mm thick, with screws at ±8 mm and a mounting face 31.9 mm from the servo base. Verify those dimensions against the supplied horns.

#### Assembly order

1. Print [YawBridge](../2wd_robot/camera/YawBridge.stl) flat on its base. Use the two approximately 4 mm deck holes 48 mm apart at Y −102.805 mm. Seat a washer in each flange recess, insert the bolts from above and fit the other washers and nuts below.
2. Route the yaw lead through the right support before seating the servo with its output on the right. Secure the ears and tie the lead to the upright tab behind the right bolt.
3. Centre yaw. Screw [PitchSaddle](../2wd_robot/camera/PitchSaddle.stl) to the fore-and-aft horn through the recessed seats. Fit the horn to the shaft and insert the centre screw through the 5 mm opening. Test yaw with a dummy load before adding pitch.
4. Feed the pitch servo body through the window from +X, secure the ears and use the slot below the servo for lead restraint. Centre pitch. Screw [CameraCradle](../2wd_robot/camera/CameraCradle.stl) to the vertical horn and fit its centre screw before installing the board.
5. Place the 17 × 21 mm board against the backplate with USB up and the lens forward. Fit [CameraBezel](../2wd_robot/camera/CameraBezel.stl) from the front with its tie slot at upper right. Check the rails seat against the cradle without pressing components or flex cable. Install the two side screws. The bezel assumes 2 mm board thickness and an 18 × 11.6 mm front opening. Check the physical camera module before tightening.
6. Thread a narrow tie through the aligned bezel and cradle slot for the USB lead. Leave a service loop at each moving joint. Move both axes by hand to check slack and connector access.

#### CAD checks and limits

[check.py](../2wd_robot/camera/check.py) checks the 30 mount components at neutral, then samples yaw ±90° and pitch ±45° separately at 5° intervals. It checks a straight 4 mm diameter, 50 mm long driver path for each screw in assembly order. These checks exclude the original robot, driver handles, nut tools, cables, connectors and electronics. The saddle starts at Z 85.32 mm, above the tyres at Z 69.40 mm. Allow for front overhang. The STEP servo and estimated board and horn envelopes still require a physical fit test.

Run [build.py](../2wd_robot/camera/build.py) with FreeCAD's Python interpreter and the linked `Servo-sg90.step` path as its argument in a scratch directory. It replaces the camera group in memory and writes `preview.FCStd` and four millimetre STL files there. Run the same interpreter with `check.py preview.FCStd` before adopting changes.
