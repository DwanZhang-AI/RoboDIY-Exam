# Remove the service module

| Field | Value |
|---|---|
| Setting and robot | Hospital equipment bench, Franka Panda |
| Simulator | Isaac Sim 5.1, PhysX 5, CPU dynamics at 240 Hz |
| DIY | One printed tool per reference episode |
| Hidden property | Which end has short latch travel |
| Author | DwanZhang |

## 1. Scenario
The two ends of the module have different latch recesses. Each latch pad has a raised grip along its top edge. Side ribs flank the middle of the housing. A 115 g housing 52 mm long carries four 7 g latches. Four sprung slides have physical stops on the housing. Stop load is the summed normal impulse rate per tab against the housing. One end has shorter latch travel. Its backing feet rise higher than the recessed feet at the opposite end. The end assignment and latch spacing vary. The cell is on a repair bench in a clinical equipment workshop. The background cabinets and room are visual only.

## 2. Goal sentence
Free the wheelchair service module and place it upright in the receiving tray without overloading the stops.

## 3. Design intent
Test whether one grasp can release latches at unequal depths while limiting contact loads and keeping the module upright.

The closest comparison is [ribbon-cable-out-of-connector](../ribbon-cable-out-of-connector-standard/). Four catches must clear together. The short stops can be overloaded while the other end is still retained. The two ends swap roles independently of fixture heading.

## 4. Stock gripper control
In the previous public-seed gate at revision `2c87b3d`, the original fingers scored zero. Both fingers contacted the central ribs at about 70 N each. The centre stayed at 5.0 mm above the bench instead of clearing 38 mm. The ribs block a central pinch from reaching both pairs of latches. These measurements predate the layout change. A fresh control run is required for this revision.

## 5. Tool structure
Separate end contacts must deliver different travel without loading the short stops past the force limit. The wrong-tool control tests this requirement with a plausible competing design. Any permitted tool that meets the same predicates can succeed.

## 6. Reference solution
The reference uses only the robot interface. It determines the unreported setting before manipulating the workpiece. Its program and controls stay in the private package.

## 7. Success predicates
Raise the module centre above 38 mm from the bench. Keep each tab contact load against the housing below 8 N. Finish less than 10 mm horizontally from tray centre, within 1.8 mm of 5 mm above the bench, with upright cosine above 0.985. Release every part and keep the final conditions for at least 1 second. Every tracked body must move below 10 mm/s and rotate below 0.1 rad/s. No hand or tool contact above 0.001 N or active attachment may remain during this interval. The verifier checks body dynamics, gravity and declared joints. The recorder writes 30 samples per simulated second. A valid record includes 30 settling samples, optional action and tool-service samples, and 60 final samples. Doing nothing is scored on the physical conditions.

## 8. Stages
module clear → module seated → done. The final stage requires all conditions to hold.

## 9. What varies between seeds
The source shifts by up to 26 mm along either horizontal axis. The fixture turns by up to 12 degrees in either direction. Half span varies from 17.8 to 19.4 mm. End assignment swaps. Travel is 2.3 to 3.1 or 5 to 6 mm. Springs span 270 to 510 N/m.

## 10. Assets and licences
Procedural geometry with the platform robot and tool station. Task content is CC BY 4.0 and code is Apache 2.0.

## 11. Risks
Distinguish a retained hook from an overloaded stop. The recorded force sums the contact impulses of each tab against the housing, including incidental contacts.
