# Remove the prosthetic foot shell

| Field | Value |
|---|---|
| Setting and robot | Hospital equipment bench, Franka Panda |
| Simulator | Isaac Sim 5.1, PhysX 5, CPU dynamics at 240 Hz |
| DIY | One printed tool per reference episode |
| Hidden property | Heel bending stiffness |
| Author | daoan.zhang |

## 1. Scenario
The toe and flexible heel wrap around a raised fitting block. The tray is on the heel side. A 78 g shell 92 by 50 mm with a 16 g heel panel. A passive hinge models the heel only. The fitting block and raised retention shoulders are fixed.

## 2. Goal sentence
Slide the prosthetic foot shell off the fitting block and leave it sole down in the tray.

## 3. Design intent
Test whether the robot can free an enclosing shell from an overhang while limiting heel flexion and controlling the final orientation.

## 4. Stock gripper control
The overhang keeps a straight pull from clearing the block. The pads cannot maintain purchase behind the narrow heel lip as it rotates. The stock gripper scored 0. The shell never met the combined 55 mm lateral clearance and 45 mm height condition. The sole ended 3 mm above the bench outside the tray target.

## 5. Tool structure
Open design set. The reference uses one tool change. Any permitted approach is graded by the same physical criteria.

## 6. Reference solution
The program, designs and controls are private.

## 7. Success predicates
Move the sole centre over 55 mm horizontally from its original position with the sole centre below 45 mm above the bench. Keep heel bend below 0.5 rad throughout. Finish within 12 mm horizontally of tray centre, sole centre below 16 mm above the bench and upright cosine above 0.94. Release every part and keep the final conditions for at least 1 second. Every tracked body must move below 10 mm/s and rotate below 0.1 rad/s. No hand or tool contact above 0.001 N or active attachment may remain during this interval. The verifier also checks dynamic bodies, gravity, declared joints and the continuity of the recorded trace.

## 8. Stages
shell free → sole down → done. The final stage requires all conditions to hold.

## 9. What varies between seeds
The fitting block shifts by up to 2 mm. Heel stiffness ranges from 0.08 to 0.12 N m/rad.

## 10. Assets and licences
Procedural geometry with the platform robot and tool station. Task content is CC BY 4.0 and code is Apache 2.0.

## 11. Risks
This is a simplified bench fixture. The 30 Hz record may miss brief motions. Check for missed contacts, initial settling and excessive solver compliance before accepting a run.
