# Extract the training staple

| Field | Value |
|---|---|
| Setting and robot | Hospital equipment bench, Franka Panda |
| Simulator | Isaac Sim 5.1, PhysX 5, CPU dynamics at 240 Hz |
| DIY | One printed tool per reference episode |
| Hidden property | Wire bending resistance |
| Author | daoan.zhang |

## 1. Scenario
The wire passes around two spring-backed blocks. Both feet curl inward under the blocks. Six 2 g wire segments of radius 0.9 mm and two 20 g pad blocks. Five elastic torque-limited hinges represent bends. Both slides share a fixed support. Each pad slides vertically against a 700 N/m spring and a 5 N s/m damper. This is a bench model only.

## 2. Goal sentence
Remove the staple from the practice pad and deposit it in the collection tray without lifting the pads.

## 3. Design intent
Test whether the robot can free both curled feet while limiting displacement of the practice pad.

## 4. Stock gripper control
Pulling the crown directly loads the feet against the underside of the blocks. The stock pads cannot enter the gaps on either side of the crown. The stock gripper scored 0. The mean segment height never passed 65 mm. The wire finished at a mean height of 0.9 mm without clearing the pad area.

## 5. Tool structure
Open design set. The reference uses one tool change. Any permitted approach is graded by the same physical criteria.

## 6. Reference solution
The program, designs and controls are private.

## 7. Success predicates
Lift the mean segment height above 65 mm from the bench. Keep each pad displacement below 3 mm throughout. Finish with the mean segment position within 14 mm horizontally of tray centre. All six segment origins must be more than 50 mm beyond the starting centre toward the tray along positive X. Release every part and keep the final conditions for at least 1 second. Every tracked body must move below 10 mm/s and rotate below 0.1 rad/s. No hand or tool contact above 0.001 N or active attachment may remain during this interval. The verifier also checks dynamic bodies, gravity, declared joints and the continuity of the recorded trace.

## 8. Stages
feet clear → in tray → done. The final stage requires all conditions to hold.

## 9. What varies between seeds
The pad shifts by up to 2 mm. Wire torque limits range from 0.003 to 0.004 N m.

## 10. Assets and licences
Procedural geometry with the platform robot and tool station. Task content is CC BY 4.0 and code is Apache 2.0.

## 11. Risks
This is a simplified bench fixture. The 30 Hz record may miss brief motions. Check for missed contacts, initial settling and excessive solver compliance before accepting a run.
