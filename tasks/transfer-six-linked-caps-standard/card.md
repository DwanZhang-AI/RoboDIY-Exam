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
In the previous public-seed gate at revision `2c87b3d`, the original fingers scored zero. The fingers contacted the central caps and the nearby catches. The row cleared but the largest relative web angle reached 114.1 degrees, above the 24 degree limit. Cap heights at rest ranged from 8.5 to 23.5 mm. These measurements predate the layout change. A fresh control run is required for this revision.

## 5. Tool structure
Distributed contact must limit differential lift along the row and permit the six plugs to enter their own sockets. The wrong-tool control tests this requirement with a plausible competing design. Any permitted tool that meets the same predicates can succeed.

## 6. Reference solution
The reference uses only the robot interface. It determines the unreported setting before manipulating the workpiece. Its program and controls stay in the private package.

## 7. Success predicates
Lift all six caps clear of the catches together, above 23 mm from the bench. Keep each web bend below 24 degrees throughout. Each cap centre must finish less than 5 mm horizontally from its own socket centre and strictly between 7 and 10 mm above the bench. Release every part and keep the final conditions for at least 1 second. Every tracked body must move below 10 mm/s and rotate below 0.1 rad/s. No hand or tool contact above 0.001 N or active attachment may remain during this interval. The verifier checks body dynamics, gravity and declared joints. The recorder writes 30 samples per simulated second. A valid record includes 30 settling samples, optional action and tool-service samples, and 60 final samples. Doing nothing is scored on the physical conditions.

## 8. Stages
row clear → row seated → done. The final stage requires all conditions to hold.

## 9. What varies between seeds
The source shifts by up to 26 mm along either horizontal axis. The fixture turns by up to 16 degrees in either direction. The two possible centres are 70 mm apart across the fixture. Only the mounting sites are reported. Inspect the receiver itself to identify the occupied site. Cap radii span 3.55 to 4.18 mm. Springs span 1600 to 3200 N/m. The two 1.5 mm end webs have hinge stiffness 0.004 to 0.009 N m/rad. The three 0.75 mm central webs use 0.0005 to 0.001125 N m/rad, assuming cubic scaling with thickness.

## 10. Assets and licences
Procedural geometry with the platform robot and tool station. Task content is CC BY 4.0 and code is Apache 2.0.

## 11. Risks
In the previous revision, 7 of 20 development scenes exceeded 100 N between a cap and the printed tool. The maximum was 1374.865 N at cap 0 during free transport. A 30 Hz log cannot identify a single responsible hull. The new geometry clears the initial plug contacts and changes solver velocity iterations. Compare substep forces and web angles before treating this as resolved.
