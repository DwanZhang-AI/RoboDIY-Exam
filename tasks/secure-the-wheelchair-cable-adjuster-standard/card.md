# Secure the wheelchair cable adjuster

| Field | Value |
|---|---|
| Setting and robot | Hospital equipment bench, Franka Panda |
| Simulator | Isaac Sim 5.1, PhysX 5, CPU dynamics at 240 Hz |
| DIY | One printed tool per reference episode |
| Hidden property | Which side carries the holder release handle |
| Author | DwanZhang |

## 1. Scenario
A smaller nut sits above a hexagonal adjuster barrel and spring washer. A sliding holder with an offset release handle sits behind the barrel. The 12 g lower and upper hexagons measure 18 and 13.2 mm across the flats. The washer weighs 1 g. A fixed trainer base carries revolute bearings, a coupled axial slide, a 4000 N/m washer and a passive guided holder. The thread advances 0.4 mm/rad. A weak reverse torque on the nut tests retention. The return handle can be on either side of the slide. Locate it and leave the holder clear of the barrel. The cell is on a repair bench in a clinical equipment workshop. The background cabinets and room are visual only.

## 2. Goal sentence
Tighten the upper jam nut without changing the wheelchair cable adjustment.

## 3. Design intent
Test whether the robot can apply torque to the upper nut while keeping the lower barrel in adjustment and leaving the washer under compression.

The closest comparison is [hold-bolt-and-tighten-nut](../hold-bolt-and-tighten-nut-standard/). One arm must isolate the setting from the tightening torque. The washer has to remain compressed under reverse load after all external support is removed.

## 4. Stock gripper control
In the previous public-seed gate at revision `2c87b3d`, the original fingers scored zero. The pads drove the lower hexagon with the upper one. The barrel departed from its setting by up to 168.0 degrees. Relative nut rotation peaked at 0.163 rad against the required 0.72 rad. These measurements predate the layout change. A fresh control run is required for this revision.

## 5. Tool structure
The upper flats need torque without coupling the adjacent lower flats. A separate sliding holder is available for reaction torque. The wrong-tool control tests this requirement with a plausible competing design. Any permitted tool that meets the same predicates can succeed.

## 6. Reference solution
The reference uses only the robot interface. It determines the unreported setting before manipulating the workpiece. Its program and controls stay in the private package.

## 7. Success predicates
Turn the upper nut counterclockwise as seen from above by more than 0.72 rad relative to the barrel. Keep barrel rotation below 5 degrees throughout and thread advance error below 0.03 mm. Finish with washer compression above 0.10 mm under reverse load. Finish with the holder centre more than 24 mm horizontally from the barrel centre. Release every part and keep the final conditions for at least 1 second. Every tracked body must move below 10 mm/s and rotate below 0.1 rad/s. No hand or tool contact above 0.001 N or active attachment may remain during this interval. The verifier checks body dynamics, gravity and declared joints. The recorder writes 30 samples per simulated second. A valid record includes 30 settling samples, optional action and tool-service samples, and 60 final samples. Doing nothing is scored on the physical conditions.

## 8. Stages
relative rotation → preload → done. The final stage requires all conditions to hold.

## 9. What varies between seeds
The source shifts by up to 26 mm along either horizontal axis. The fixture turns by up to 12 degrees in either direction. The handle lies 28 mm to either side of the slide centreline. Barrel drag is 0.008 to 0.016 N m and thread drag 0.028 to 0.048 N m.

## 10. Assets and licences
Procedural geometry with the platform robot and tool station. Task content is CC BY 4.0 and code is Apache 2.0.

## 11. Risks
Verify withdrawal on both handle sides. The previous stock run reached roughly 2858 N against the barrel. Inspect contact impulses and commanded travel on the revised bench before interpreting this control. The final 24 mm separation tests clearance only. The guide need not be used if another design preserves adjustment. The ideal coupled thread does not model cross-threading.
