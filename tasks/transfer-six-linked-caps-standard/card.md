# Transfer six linked caps

| Field | Value |
|---|---|
| Setting and robot | Hospital equipment bench, Franka Panda |
| Simulator | Isaac Sim 5.1, PhysX 5, CPU dynamics at 240 Hz |
| DIY | One printed tool per reference episode |
| Hidden property | Catch stiffness and web stiffness |
| Author | daoan.zhang |

## 1. Scenario
The row is held down by paired catches. Three thin central webs join the caps between the two thicker end webs. Each cap has a corresponding empty socket across the bench. Six 3.8 g caps at 10 mm pitch with paired 0.4 g catches. Five sprung revolute links model the flexible web. Each hinge uses 1 × 10⁻⁷ kg·m² of numerical armature and a 3000 degree/s speed limit for stability during contact. The 24 degree bend limit is evaluated separately. Twelve passive prismatic joints model the catches.

## 2. Goal sentence
Move the entire flexible strip of six caps into the empty row of sockets.

## 3. Design intent
Test how well the robot distributes load along a flexible strip when catches release at different forces. All six caps must seat in their own sockets.

## 4. Stock gripper control
The pads straddle several narrow gaps. Lifting one end first can fold the web while other caps are still retained. The stock gripper scored 0. The strip cleared the catches, but a web bent beyond the 24 degree limit. The six cap centres finished at heights ranging from 8.5 to 23.5 mm instead of all being between 7 and 10 mm.

## 5. Tool structure
Open design set. The reference uses one tool change. Any permitted approach is graded by the same physical criteria.

## 6. Reference solution
The program, designs and controls are private.

## 7. Success predicates
Lift all six caps clear of the catches together, above 23 mm from the bench. Keep each web bend below 24 degrees throughout. Each cap centre must finish within 5 mm horizontally of its own socket centre and between 7 and 10 mm above the bench. Release every part and keep the final conditions for at least 1 second. Every tracked body must move below 10 mm/s and rotate below 0.1 rad/s. No hand or tool contact above 0.001 N or active attachment may remain during this interval. The verifier also checks dynamic bodies, gravity, declared joints and the continuity of the recorded trace.

## 8. Stages
row clear → row seated → done. The final stage requires all conditions to hold.

## 9. What varies between seeds
The row shifts by up to 2 mm. Cap radii span 3.55 to 4.18 mm. Springs span 1600 to 3200 N/m. The two 1.5 mm end webs have hinge stiffness 0.004 to 0.009 N m/rad. The three 0.75 mm central webs use 0.0005 to 0.001125 N m/rad, assuming cubic scaling with thickness.

## 10. Assets and licences
Procedural geometry with the platform robot and tool station. Task content is CC BY 4.0 and code is Apache 2.0.

## 11. Risks
This is a simplified bench fixture. The 30 Hz record may miss brief motions. Check for missed contacts, initial settling and excessive solver compliance before accepting a run.

In the 20 additional scenes, seven recorded peak contact forces above 100 N. The largest contact-pair peak was 1,375 N. These are short-step simulation values. The 30 Hz records cannot establish how long the peaks lasted. The verifier checks web bend and seating and has no force threshold.
