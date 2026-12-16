# Secure the wheelchair cable adjuster

| Field | Value |
|---|---|
| Setting and robot | Hospital equipment bench, Franka Panda |
| Simulator | Isaac Sim 5.1, PhysX 5, CPU dynamics at 240 Hz |
| DIY | One printed tool per reference episode |
| Hidden property | Barrel and thread drag |
| Author | daoan.zhang |

## 1. Scenario
A smaller nut sits above a hexagonal adjuster barrel and spring washer. A sliding holder with an offset release handle sits behind the barrel. The 12 g lower and upper hexagons measure 18 and 13.2 mm across the flats. The washer weighs 1 g. A fixed trainer base carries revolute bearings, a coupled axial slide, a 4000 N/m washer and a passive guided holder. The thread advances 0.4 mm/rad. A weak reverse torque on the nut tests retention.

## 2. Goal sentence
Tighten the upper jam nut without changing the wheelchair cable adjustment.

## 3. Design intent
Test whether the robot can apply torque to the upper nut while keeping the lower barrel in adjustment and leaving the washer under compression.

## 4. Stock gripper control
The two hexagons are only a small distance apart. Pads that touch both rotate the barrel along with the nut. The stock gripper scored 0. The barrel moved beyond its 5 degree tolerance while the nut failed to turn more than 0.72 rad relative to it. The washer did not reach the required preload.

## 5. Tool structure
Open design set. The reference uses one tool change. Any permitted approach is graded by the same physical criteria.

## 6. Reference solution
The program, designs and controls are private.

## 7. Success predicates
Turn the upper nut counterclockwise as seen from above by more than 0.72 rad relative to the barrel. Keep barrel rotation below 5 degrees throughout and thread advance error below 0.03 mm. Finish with washer compression above 0.10 mm under reverse load. Release every part and keep the final conditions for at least 1 second. Every tracked body must move below 10 mm/s and rotate below 0.1 rad/s. No hand or tool contact above 0.001 N or active attachment may remain during this interval. The verifier also checks dynamic bodies, gravity, declared joints and the continuity of the recorded trace.

## 8. Stages
relative rotation → preload → done. The final stage requires all conditions to hold.

## 9. What varies between seeds
The mounting point shifts by up to 3 mm. Barrel drag is 0.008 to 0.016 N m and thread drag 0.028 to 0.048 N m.

## 10. Assets and licences
Procedural geometry with the platform robot and tool station. Task content is CC BY 4.0 and code is Apache 2.0.

## 11. Risks
This is a simplified bench fixture. The 30 Hz record may miss brief motions. Check for missed contacts, initial settling and excessive solver compliance before accepting a run.
