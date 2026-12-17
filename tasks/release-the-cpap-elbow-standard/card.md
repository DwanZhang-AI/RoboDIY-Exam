# Release the CPAP elbow

| Field | Value |
|---|---|
| Setting and robot | Hospital equipment bench, Franka Panda |
| Simulator | Isaac Sim 5.1, PhysX 5, CPU dynamics at 240 Hz |
| DIY | One printed tool per reference episode |
| Hidden property | Which side carries the outlet |
| Author | DwanZhang |

## 1. Scenario
Two opposing tabs sit beneath retaining bridges. A side outlet projects over one edge of the elbow. A 62 g elbow with two 6 g buttons. Each button has 4.5 mm travel. Two spring-loaded sliding hooks catch under fixed bridges. The outlet can point to either side of the socket. Check its direction before removing the elbow. The cell is on a repair bench in a clinical equipment workshop. The background cabinets and room are visual only.

## 2. Goal sentence
Remove the breathing circuit elbow from its retaining socket and leave it in the tray.

## 3. Design intent
Test whether the robot can disengage two recessed latches and retain an asymmetric elbow through the lift.

The closest comparison is [unplug-the-network-cable](../unplug-the-network-cable-standard/). Two latches must clear opposite bridges while an asymmetric outlet puts a moment on the elbow. A push that retracts a latch can still leave no purchase for lifting.

## 4. Stock gripper control
In the previous public-seed gate at revision `2c87b3d`, the original fingers scored zero. The fingers hit the two bridges with peaks of 54.6 and 50.6 N. The elbow base stayed at 4.0 mm above the bench, well below the required 35 mm. These measurements predate the layout change. A fresh control run is required for this revision.

## 5. Tool structure
Access to both buttons and resistance to the outlet's overturning moment must coexist in a narrow opening. The wrong-tool control tests this requirement with a plausible competing design. Any permitted tool that meets the same predicates can succeed.

## 6. Reference solution
The reference uses only the robot interface. It determines the unreported setting before manipulating the workpiece. Its program and controls stay in the private package.

## 7. Success predicates
Lift the elbow base above 35 mm from the bench. Finish less than 15 mm horizontally from tray centre with the base between −1 and 35 mm relative to the bench. Release every part and keep the final conditions for at least 1 second. Every tracked body must move below 10 mm/s and rotate below 0.1 rad/s. No hand or tool contact above 0.001 N or active attachment may remain during this interval. The verifier checks body dynamics, gravity and declared joints. The recorder writes 30 samples per simulated second. A valid record includes 30 settling samples, optional action and tool-service samples, and 60 final samples. Doing nothing is scored on the physical conditions.

## 8. Stages
elbow free → in tray → done. The final stage requires all conditions to hold.

## 9. What varies between seeds
The source shifts by up to 26 mm along either horizontal axis. The fixture turns by up to 14 degrees in either direction. The outlet projection reverses between the two sides. Each spring ranges from 400 to 600 N/m.

## 10. Assets and licences
Procedural geometry with the platform robot and tool station. Task content is CC BY 4.0 and code is Apache 2.0.

## 11. Risks
Inspect the side outlet for collisions during closure. The model has no hose tension, flow or seal test. Validate both outlet orientations.
