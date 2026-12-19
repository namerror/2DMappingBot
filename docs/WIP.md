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
