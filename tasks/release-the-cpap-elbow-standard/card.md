# Release the CPAP elbow

| Field | Value |
|---|---|
| Setting and robot | Hospital equipment bench, Franka Panda |
| Simulator | Isaac Sim 5.1, PhysX 5, CPU dynamics at 240 Hz |
| DIY | One printed tool per reference episode |
| Hidden property | Independent return spring stiffness |
| Author | daoan.zhang |

## 1. Scenario
Two opposing tabs sit beneath retaining bridges. A side outlet projects over one edge of the elbow. A 62 g elbow with two 6 g buttons. Each button has 4.5 mm travel. Two spring-loaded sliding hooks catch under fixed bridges.

## 2. Goal sentence
Remove the breathing circuit elbow from its retaining socket and leave it in the tray.

## 3. Design intent
Test whether the robot can disengage two recessed latches and retain an asymmetric elbow through the lift.

## 4. Stock gripper control
The fingers meet the bridges or the projecting outlet before they can depress both recessed tabs and retain the body. The stock gripper scored 0. The elbow base never rose above the 35 mm threshold and finished 4 mm above the bench.

## 5. Tool structure
Open design set. The reference uses one tool change. Any permitted approach is graded by the same physical criteria.

## 6. Reference solution
The program, designs and controls are private.

## 7. Success predicates
Lift the elbow base above 35 mm from the bench. Finish less than 15 mm horizontally from tray centre with the base between −1 and 35 mm relative to the bench. Release every part and keep the final conditions for at least 1 second. Every tracked body must move below 10 mm/s and rotate below 0.1 rad/s. No hand or tool contact above 0.001 N or active attachment may remain during this interval. The verifier also checks dynamic bodies, gravity, declared joints and the continuity of the recorded trace.

## 8. Stages
elbow free → in tray → done. The final stage requires all conditions to hold.

## 9. What varies between seeds
The socket and tray shift by up to 2 mm. Each spring ranges from 400 to 600 N/m.

## 10. Assets and licences
Procedural geometry with the platform robot and tool station. Task content is CC BY 4.0 and code is Apache 2.0.

## 11. Risks
This is a simplified bench fixture. The 30 Hz record may miss brief motions. Check for missed contacts, initial settling and excessive solver compliance before accepting a run.
