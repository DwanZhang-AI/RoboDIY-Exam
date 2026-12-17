# Transfer six linked caps

| Field | Value |
|---|---|
| Setting and robot | Hospital equipment bench, Franka Panda |
| Simulator | Isaac Sim 5.1, PhysX 5, CPU dynamics at 240 Hz |
| DIY | One printed tool per reference episode |
| Hidden property | Which socket row position is fitted |
| Author | DwanZhang |

## 1. Scenario
The row is held down by paired catches. Three thin central webs join the caps between the two thicker end webs. Each cap has a corresponding empty socket across the bench. Six 3.8 g caps at 10 mm pitch with paired 0.4 g catches. Five sprung revolute links model the flexible web. Each hinge uses 1 × 10⁻⁷ kg·m² of numerical armature and a 3000 degree/s speed limit for stability during contact. The 24 degree bend limit is evaluated separately. Twelve passive prismatic joints model the catches. The base and plug start 0.1 mm apart. Each detent centre starts 4.03 mm off axis, giving about 0.10 mm of radial clearance to the plug surface along the line of centres. The receiving row can occupy either of two positions. Locate the sockets and match the order of all six caps. Cap sizes also vary. The cell is on a repair bench in a clinical equipment workshop. The background cabinets and room are visual only.

## 2. Goal sentence
Move the entire flexible strip of six caps into the empty row of sockets.

## 3. Design intent
Test how well the robot distributes load along a flexible strip when catches release at different forces. All six caps must seat in their own sockets.

The closest comparison is [open-the-snap-cap-tube](../open-the-snap-cap-tube-standard/). Releasing one catch changes the load on its neighbours through five flexible webs. Success requires simultaneous clearance and correct seating at six distinct destinations.

## 4. Stock gripper control
On public seed 11, the stock fingers lifted all six caps clear of the source. The unsupported ends rotated relative to the centre. The largest angle between neighbours reached 91.77°, well above the 24° limit, and the row missed the destination sockets. A shorter printed support managed to seat all six caps but bent one web to 26.78°. Both reference runs stayed within 14.94° and settled for 7.90 seconds after release.

## 5. Tool structure
Support along the row limits the bending moment when the catches let go at different times. A retaining surface above the domes controls recoil. The supports must leave the outer rims free to clear the catches. On development seeds 21–40, the shorter support succeeded in 11 of 20 scenes. The reference succeeded in all 20, and the stock fingers in none. This comparison tests consistency across scenes. Several support geometries can work on a given row.

## 6. Reference solution
The private review package contains the reference program, tool designs and operating sequence.

## 7. Success predicates
Lift all six caps clear of the catches together, above 23 mm from the bench. Keep each web bend below 24 degrees throughout. Each cap centre must finish less than 5 mm horizontally from its own socket centre and strictly between 7 and 10 mm above the bench. Release every part and keep the final conditions for at least 1 second. Every tracked body must move below 10 mm/s and rotate below 0.1 rad/s. No hand or tool contact above 0.001 N or active attachment may remain during this interval. The verifier checks body dynamics, gravity and declared joints. The recorder writes 30 samples per simulated second. A valid record includes 30 settling samples, optional action and tool-service samples, and 60 final samples. Doing nothing is scored on the physical conditions.

## 8. Stages
row clear → row seated → done. The final stage requires all conditions to hold.

## 9. What varies between seeds
The source shifts by up to 26 mm along either horizontal axis. The fixture turns by up to 16 degrees in either direction. The two possible centres are 70 mm apart across the fixture. Only the mounting sites are reported. Inspect the receiver itself to identify the occupied site. Cap radii span 3.55 to 4.18 mm. Springs span 1600 to 3200 N/m. The two 1.5 mm end webs have hinge stiffness 0.004 to 0.009 N m/rad. The three 0.75 mm central webs use 0.0005 to 0.001125 N m/rad, assuming cubic scaling with thickness.

## 10. Assets and licences
Procedural geometry with the platform robot and tool station. Task content is CC BY 4.0 and code is Apache 2.0.

## 11. Risks
A previous reference produced transient contact loads up to 1,375 N. After correcting the initial plug clearance and increasing solver iterations, a 160.79 N cap-to-tool peak remained on seed 40 at 59.50 s during lift, near the outside rim of cap 5. With the two outer ledges removed and the upper rail retained, that seed peaked at 2.03 N. The contact log identifies the bodies and contact location, not the exact convex hull. These measurements are simulator diagnostics and do not predict material failure. The largest recorded cap-to-tool contact peak across the 20 revised reference runs was 2.78 N.
