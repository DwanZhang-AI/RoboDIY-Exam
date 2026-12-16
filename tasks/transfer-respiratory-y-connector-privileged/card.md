# Transfer the respiratory Y connector

| Field | Value |
|---|---|
| Setting and robot | Hospital equipment bench, Franka Panda |
| Simulator | Isaac Sim 5.1, PhysX 5, CPU dynamics at 240 Hz |
| DIY | One printed tool per reference episode |
| Hidden property | Surface friction and connector mass |
| Author | daoan.zhang |

## 1. Scenario
One stem and two branches rest on three separate pads. The second cradle is inside a low rectangular rim. The stem has a 6 mm radius and each branch a 5 mm radius. The stem support is 16 mm wide. Three rigidly connected capsule colliders form one free body.

## 2. Goal sentence
Move the Y connector from its three supports to the matching empty cradle without tipping it.

## 3. Design intent
Test whether the robot can keep a branched connector level while lifting it from three separated supports and setting it into a matching cradle.

## 4. Stock gripper control
The round branches roll when pinched. The short pads interrupt access beneath the fork and the stem alone offers little resistance to tipping. The stock gripper scored 0 on the public scene. The connector never reached the 50 mm lift threshold and finished with its centre 6.1 mm above the bench.

## 5. Tool structure
Open design set. The reference uses one tool change. Any permitted approach is graded by the same physical criteria.

## 6. Reference solution
The program, designs and controls are private.

## 7. Success predicates
Lift the centre more than 50 mm from rest. Once more than 12 mm above rest, keep tilt below 20 degrees. Finish within 6 mm horizontally of the cradle centre, less than 2 mm from the initial height and with upright cosine above 0.985. Release every part and keep the final conditions for at least 1 second. Every tracked body must move below 10 mm/s and rotate below 0.1 rad/s. No hand or tool contact above 0.001 N or active attachment may remain during this interval. The verifier also checks dynamic bodies, gravity, declared joints and the continuity of the recorded trace.

## 8. Stages
lifted → seated → done. The final stage requires all conditions to hold.

## 9. What varies between seeds
Source and receiver shift together by up to 2 mm per axis. Friction is 0.25 to 0.55 and mass is 45.9 to 62.1 g.

## 10. Assets and licences
Procedural geometry with the platform robot and tool station. Task content is CC BY 4.0 and code is Apache 2.0.

## 11. Risks
This is a simplified bench fixture. The 30 Hz record may miss brief motions. Check for missed contacts, initial settling and excessive solver compliance before accepting a run.
