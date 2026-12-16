# Remove the segmented vial crimp

| Field | Value |
|---|---|
| Setting and robot | Hospital equipment bench, Franka Panda |
| Simulator | Isaac Sim 5.1, PhysX 5, CPU dynamics at 240 Hz |
| DIY | One printed tool per reference episode |
| Hidden property | Skirt bending resistance |
| Author | daoan.zhang |

## 1. Scenario
The vial is fixed upright. A 12 mm tall, 12 mm diameter centre post in the receiving tray supports the cap disk and leaves the curled tabs clear of the bench. The edge of the closure curls under the neck all the way around. The fixed neck has a 9 mm radius and a rolled bead with a lower chamfer rising 1.5 mm over 2 mm leading to an 11 mm radius. A 7 g cap 25 mm across with twelve 0.8 g skirt tabs around a fixed vial. Twelve independent passive torque-limited bending joints approximate the skirt. The hinge stiffness is 0.07 N·m/rad with a 6–8 mN·m torque limit. The skirt bends elastically without fracturing.

## 2. Goal sentence
Remove the entire crimped aluminium closure and place it in the tray with the skirt attached.

## 3. Design intent
Test whether the robot can release a curled skirt around a fixed neck while retaining all twelve tabs and controlling the cap after release.

## 4. Stock gripper control
The neck shields the undercut. A squeeze pushes the curled tabs against the glass while a vertical pull loads them all at once. The stock gripper scored 0. The cap never passed the 85 mm lift threshold. Its centre finished 45.3 mm above the bench, still over the vial.

## 5. Tool structure
Open design set. The reference uses one tool change. Any permitted approach is graded by the same physical criteria.

## 6. Reference solution
The program, designs and controls are private.

## 7. Success predicates
Lift the cap centre above 85 mm from the bench. Keep all twelve tabs connected. Finish less than 12 mm horizontally from tray centre with the cap centre below 25 mm above the bench. Release every part and keep the final conditions for at least 1 second. Every tracked body must move below 10 mm/s and rotate below 0.1 rad/s. No hand or tool contact above 0.001 N or active attachment may remain during this interval. The verifier also checks dynamic bodies, gravity, declared joints and the continuity of the recorded trace.

## 8. Stages
crimp clear → in tray → done. The final stage requires all conditions to hold.

## 9. What varies between seeds
The vial shifts by up to 2 mm. Tab torque limits vary from 0.006 to 0.008 N·m.

## 10. Assets and licences
Procedural geometry with the platform robot and tool station. Task content is CC BY 4.0 and code is Apache 2.0.

## 11. Risks
This is a simplified bench fixture. The 30 Hz record may miss brief motions. Check for missed contacts, initial settling and excessive solver compliance before accepting a run.
