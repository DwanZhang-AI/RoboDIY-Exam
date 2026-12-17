# Extract the training staple

| Field | Value |
|---|---|
| Setting and robot | Hospital equipment bench, Franka Panda |
| Simulator | Isaac Sim 5.1, PhysX 5, CPU dynamics at 240 Hz |
| DIY | One printed tool per reference episode |
| Hidden property | Which collection tray position is occupied |
| Author | DwanZhang |

## 1. Scenario
The wire passes around two spring-backed blocks. Both feet curl inward under the blocks. Six 2 g wire segments of radius 0.9 mm and two 20 g pad blocks. Five elastic torque-limited hinges represent bends. Both slides share a fixed support. Each pad slides vertically against a 700 N/m spring and a 5 N s/m damper. This is a bench model only. The collection tray can sit in either of two positions. Locate the tray and identify the forward axis from the pad to the tray mounts. The cell is on a repair bench in a clinical equipment workshop. The background cabinets and room are visual only.

## 2. Goal sentence
Remove the staple from the practice pad and deposit it in the collection tray without lifting the pads.

## 3. Design intent
Test whether the robot can free both curled feet while limiting displacement of the practice pad.

The closest comparison is [slide-under-the-stage-clips](../slide-under-the-stage-clips-standard/). The two wire feet turn inward under independently moving pads. Clearance of one foot can lever the other pad out of tolerance. All six segment origins must leave the practice area.

## 4. Stock gripper control
In the previous public-seed gate at revision `2c87b3d`, the original fingers scored zero. The stock fingers contacted both pad blocks. The mean wire height reached only 28.8 mm against the required 65 mm. A central pull loads the curled feet against the blocks. These measurements predate the layout change. A fresh control run is required for this revision.

## 5. Tool structure
Contact near both legs must preserve a path for the feet to clear without levering either compliant block. The wrong-tool control tests this requirement with a plausible competing design. Any permitted tool that meets the same predicates can succeed.

## 6. Reference solution
The reference uses only the robot interface. It determines the unreported setting before manipulating the workpiece. Its program and controls stay in the private package.

## 7. Success predicates
Lift the mean segment height above 65 mm from the bench. Keep each pad displacement below 3 mm throughout. Finish with the mean segment position within 14 mm horizontally of tray centre. All six segment origins must be more than 50 mm beyond the starting centre along the fixture’s forward axis (toward the midpoint of the two tray positions). Release every part and keep the final conditions for at least 1 second. Every tracked body must move below 10 mm/s and rotate below 0.1 rad/s. No hand or tool contact above 0.001 N or active attachment may remain during this interval. The verifier checks body dynamics, gravity and declared joints. The recorder writes 30 samples per simulated second. A valid record includes 30 settling samples, optional action and tool-service samples, and 60 final samples. Doing nothing is scored on the physical conditions.

## 8. Stages
feet clear → in tray → done. The final stage requires all conditions to hold.

## 9. What varies between seeds
The source shifts by up to 26 mm along either horizontal axis. The fixture turns by up to 15 degrees in either direction. The two possible centres are 76 mm apart across the fixture. Only the mounting sites are reported. Inspect the receiver itself to identify the occupied site. Wire torque limits range from 0.003 to 0.004 N m.

## 10. Assets and licences
Procedural geometry with the platform robot and tool station. Task content is CC BY 4.0 and code is Apache 2.0.

## 11. Risks
The trainer has sliding blocks and elastic bends. It represents neither tissue stress nor clinical safety. Check brief pad motion at the logging cadence and contact with the support.
