# Remove the service module

| Field | Value |
|---|---|
| Setting and robot | Hospital equipment bench, Franka Panda |
| Simulator | Isaac Sim 5.1, PhysX 5, CPU dynamics at 240 Hz |
| DIY | One printed tool per reference episode |
| Hidden property | Latch spring stiffness |
| Author | daoan.zhang |

## 1. Scenario
The two ends of the module have different latch recesses. Each latch pad has a raised grip along its top edge. Side ribs flank the middle of the housing. A 115 g housing 52 mm long carries four 7 g latches. Four sprung slides have physical stops on the housing. Stop load is the summed normal impulse rate per tab against the housing.

## 2. Goal sentence
Free the wheelchair service module and place it upright in the receiving tray without overloading the stops.

## 3. Design intent
Test whether one grasp can release latches at unequal depths while limiting contact loads and keeping the module upright.

## 4. Stock gripper control
Wide pads run into the centre ribs. Equal travel at both ends overloads the shallow stops before the deeper end clears. The stock gripper scored 0. The module never cleared the 38 mm height threshold and ended with its centre 5 mm above the bench.

## 5. Tool structure
Open design set. The reference uses one tool change. Any permitted approach is graded by the same physical criteria.

## 6. Reference solution
The program, designs and controls are private.

## 7. Success predicates
Raise the module centre above 38 mm from the bench. Keep each tab contact load against the housing below 8 N. Finish less than 10 mm horizontally from tray centre, within 1.8 mm of 5 mm above the bench, with upright cosine above 0.985. Release every part and keep the final conditions for at least 1 second. Every tracked body must move below 10 mm/s and rotate below 0.1 rad/s. No hand or tool contact above 0.001 N or active attachment may remain during this interval. The verifier also checks dynamic bodies, gravity, declared joints and the continuity of the recorded trace.

## 8. Stages
module clear → module seated → done. The final stage requires all conditions to hold.

## 9. What varies between seeds
Position varies by 4 mm per axis. Half span varies from 17.8 to 19.4 mm. End assignment swaps. Travel is 2.3 to 3.1 or 5 to 6 mm. Springs span 270 to 510 N/m.

## 10. Assets and licences
Procedural geometry with the platform robot and tool station. Task content is CC BY 4.0 and code is Apache 2.0.

## 11. Risks
This is a simplified bench fixture. The 30 Hz record may miss brief motions. Check for missed contacts, initial settling and excessive solver compliance before accepting a run.
