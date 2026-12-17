# Remove the prosthetic foot shell

| Field | Value |
|---|---|
| Setting and robot | Hospital equipment bench, Franka Panda |
| Simulator | Isaac Sim 5.1, PhysX 5, CPU dynamics at 240 Hz |
| DIY | One printed tool per reference episode |
| Hidden property | Which receiving tray position is occupied |
| Author | DwanZhang |

## 1. Scenario
The toe and flexible heel wrap around a raised fitting block. The tray is on the heel side. A 78 g shell 92 by 50 mm with a 16 g heel panel. A passive hinge models the heel only. The fitting block and raised retention shoulders are fixed to a cantilever supported by a post on the toe side. The tray has two possible mounting positions. Identify the fitted tray. The fitting block is supported from the toe side. The cell is on a repair bench in a clinical equipment workshop. The background cabinets and room are visual only.

## 2. Goal sentence
Slide the prosthetic foot shell off the fitting block and leave it sole down in the tray.

## 3. Design intent
Test whether the robot can free an enclosing shell from an overhang while limiting heel flexion and controlling the final orientation.

The closest comparison is [muffin-tray-from-the-oven](../muffin-tray-from-the-oven-standard/). The shell wraps around a fixed last. Pulling straight up traps the toe and heel. Clearance requires a change in orientation that stays within the heel bend limit.

## 4. Stock gripper control
In the previous public-seed gate at revision `2c87b3d`, the original fingers scored zero. The stock pads contacted the shell but lost purchase during the pivot. Below 45 mm height, lateral travel reached 41.9 mm against the required 55 mm. The sole finished on the bench outside the tray. These measurements predate the layout change. A fresh control run is required for this revision.

## 5. Tool structure
The grip must resist pitching as the heel flexes, then allow the sole to settle flat. The wrong-tool control tests this requirement with a plausible competing design. Any permitted tool that meets the same predicates can succeed.

## 6. Reference solution
The reference uses only the robot interface. It determines the unreported setting before manipulating the workpiece. Its program and controls stay in the private package.

## 7. Success predicates
Move the sole centre over 55 mm horizontally from its original position with the sole centre below 45 mm above the bench. Keep heel bend below 0.5 rad throughout. Finish within 12 mm horizontally of tray centre, sole centre below 16 mm above the bench and upright cosine above 0.94. Release every part and keep the final conditions for at least 1 second. Every tracked body must move below 10 mm/s and rotate below 0.1 rad/s. No hand or tool contact above 0.001 N or active attachment may remain during this interval. The verifier checks body dynamics, gravity and declared joints. The recorder writes 30 samples per simulated second. A valid record includes 30 settling samples, optional action and tool-service samples, and 60 final samples. Doing nothing is scored on the physical conditions.

## 8. Stages
shell free → sole down → done. The final stage requires all conditions to hold.

## 9. What varies between seeds
The source shifts by up to 26 mm along either horizontal axis. The fixture turns by up to 10 degrees in either direction. The two possible centres are 96 mm apart across the fixture. Only the mounting sites are reported. Inspect the receiver itself to identify the occupied site. Heel stiffness ranges from 0.08 to 0.12 N m/rad.

## 10. Assets and licences
Procedural geometry with the platform robot and tool station. Task content is CC BY 4.0 and code is Apache 2.0.

## 11. Risks
Inspect clearance under the new cantilever and at the toe during regrasp. A single heel hinge cannot represent deformation of a real elastomer shell.
