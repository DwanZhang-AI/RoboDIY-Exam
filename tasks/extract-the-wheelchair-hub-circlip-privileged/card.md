# Extract the wheelchair hub circlip

| Field | Value |
|---|---|
| Setting and robot | Hospital equipment bench, Franka Panda |
| Simulator | Isaac Sim 5.1, PhysX 5, CPU dynamics at 240 Hz |
| DIY | One printed tool per reference episode |
| Hidden property | Ring flexural stiffness and friction |
| Author | daoan.zhang |

## 1. Scenario
An open ring sits inside the recessed bore. Each end has a small through hole. A 16-link ring of radius 15.8 to 16.2 mm inside a bore of radius 16 mm. End holes are 2 mm across. Fifteen passive in-plane hinges represent the elastic ring. The housing is rigid. This is a compliant training ring. Its hinge stiffness is a simulation parameter, not calibrated to a steel service part. The model omits out-of-plane torsion.

## 2. Goal sentence
Remove the internal retaining ring from the wheelchair hub and leave it flat in the collection tray.

## 3. Design intent
Test whether the robot can clear the full circumference of a recessed retaining ring while keeping the links within the allowed bend and load limits.

## 4. Stock gripper control
The pads cannot enter the holes inside the bore. Grasping the outside is blocked by the hub wall. The stock gripper scored 0. The ring never cleared the bore. Its link centres finished about 31.1 mm above the bench, still below the lip.

## 5. Tool structure
Open design set. The reference uses one tool change. Any permitted approach is graded by the same physical criteria.

## 6. Reference solution
The program, designs and controls are private.

## 7. Success predicates
Clear the top of the bore with every link centre more than 0.45 mm above the lip. Keep every hinge within 0.06 rad of rest and contact loads on the ring below 80 N. Finish with each link centre within 29 mm on both tray axes and less than 6 mm above the bench. Release every part and keep the final conditions for at least 1 second. Every tracked body must move below 3 mm/s and rotate below 0.2 rad/s. No hand or tool contact above 0.001 N or active attachment may remain during this interval. The verifier also checks dynamic bodies, gravity, declared joints and the continuity of the recorded trace.

## 8. Stages
ring clear → in tray → done. The final stage requires all conditions to hold.

## 9. What varies between seeds
The hub shifts by up to 2 mm on each axis and rotates by up to 0.18 rad. Ring radius ranges from 15.8 to 16.2 mm, groove height from 31 to 33 mm and lip height from 51 to 53 mm. Friction ranges from 0.25 to 0.35 and bending stiffness from 0.24 to 0.32 N m/rad.

## 10. Assets and licences
Procedural geometry with the platform robot and tool station. Task content is CC BY 4.0 and code is Apache 2.0.

## 11. Risks
This is a simplified bench fixture. The 30 Hz record may miss brief motions. Check for missed contacts, initial settling and excessive solver compliance before accepting a run.
