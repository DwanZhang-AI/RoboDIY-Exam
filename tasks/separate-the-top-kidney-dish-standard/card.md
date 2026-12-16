# Separate the top kidney dish

| Field | Value |
|---|---|
| Setting and robot | Hospital equipment bench, Franka Panda |
| Simulator | Isaac Sim 5.1, PhysX 5, CPU dynamics at 240 Hz |
| DIY | One printed tool per reference episode |
| Hidden property | Dish mass and sliding friction |
| Author | daoan.zhang |

## 1. Scenario
Three kidney-shaped dishes nest on the bench. A raised teal stand is beside them. Three dishes, 150 by 70 by 30 mm with 1.5 mm rims. The receiving surface is 175 by 95 mm. Each dish is a free body built from 32 sectors. Gravity sets the nesting depth.

## 2. Goal sentence
Move just the top dish of the nested stack to the empty stand.

## 3. Design intent
Test selective grasping where the accessible rims are closely spaced. The lower dishes must stay in place during the entire transfer.

## 4. Stock gripper control
The rims sit closer together than the stock fingertips can enter. Squeezing the outer walls risks lifting the middle dish. The stock gripper scored 0. The dishes separated at 18.73 s, but the lower dishes exceeded both the 5 mm lift and 10 mm horizontal displacement limits. The top dish did not finish on the stand.

## 5. Tool structure
Open design set. The reference uses one tool change. Any permitted approach is graded by the same physical criteria.

## 6. Reference solution
The program, designs and controls are private.

## 7. Success predicates
Keep each lower dish within 10 mm of its initial horizontal position and at most 5 mm above its initial height throughout. Lift the top so its base is over 30 mm above the middle base. Finish with the top supported only by the stand, within 12 mm horizontally of its centre and 2.5 mm vertically of its surface. Release every part and keep the final conditions for at least 1 second. Every tracked body must move below 5 mm/s and rotate below 0.15 rad/s. No hand or tool contact above 0.001 N or active attachment may remain during this interval. The verifier also checks dynamic bodies, gravity, declared joints and the continuity of the recorded trace.

## 8. Stages
separated → supported → done. The final stage requires all conditions to hold.

## 9. What varies between seeds
Stack and stand move independently by up to 3 mm. Friction varies from 0.22 to 0.28 and each dish weighs 67.5 to 82.5 g.

## 10. Assets and licences
Procedural geometry with the platform robot and tool station. Task content is CC BY 4.0 and code is Apache 2.0.

## 11. Risks
This is a simplified bench fixture. The 30 Hz record may miss brief motions. Check for missed contacts, initial settling and excessive solver compliance before accepting a run.
