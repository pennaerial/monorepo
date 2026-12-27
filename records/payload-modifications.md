# Payload modifications

The camera simulation supports a landed Advanced Class aircraft and a separate ring of calibration targets. Both use the same rover and camera pipeline. The [behavior map](payload-behavior-map.md) links the evidence and outstanding checks.

## Aircraft scene

[The aircraft world](../gz-models/worlds/payload_aircraft.sdf) places the stationary V3.2 airframe 0.85 m ahead of the rover spawn. The [model](../gz-models/models/advanced_aircraft/model.sdf) uses separate frame and film meshes for rendering and static collision. The tags are visual only. The simulation uses a translucent red film for contrast, inspired by the 2026 photo. There is no flight or capture physics.

The [importer](../gz-models/models/advanced_aircraft/wrap_tags.py) converts the supplied Wrapped airframe.step in millimeters. STEP +X points toward world -Y, STEP +Y points down and STEP +Z points toward world +X. The 236 mm lift brings the lowest point within 0.01 mm of the ground.

The modeled stickers measure 63.5 mm including the border and 50.8 mm across the black square. Each pattern comes from its tag36h11 image. The importer projects a 41 by 41 grid onto the surface, corrects the row and column lengths, and places the ink and paper 0.18 mm above the surface to avoid rendering overlap. The edges of the black square define a representative orientation for the planar pose estimator. Film wrinkles and adhesive behavior are unmodeled.

| ID | Location | Mounting detail |
|---|---|---|
| 20 and 21 | Rear spar, front and back | Centered 86.8 mm above ground. The simulated front sticker bridges the rib and spar where the frame protrudes through the film. |
| 24 and 25 | Front left and right | 315 mm from center at 123 mm height |
| 26 and 27 | Back left and right | 315 and 362 mm from center at 123 mm height. A fitting obstructs the original right position. |
| 22 and 23 | Left and right fin | 54 mm above ground on the flat outside faces |

## Localization and planning

The [camera launch](../ros_ws/src/sae/payload/launch/payload_camera_sitl.launch.py) selects the [aircraft map](../ros_ws/src/sae/payload/config/aircraft_apriltag_map.yaml) or the [ring map](../ros_ws/src/sae/payload/config/apriltag_map.yaml). The [localizer](../ros_ws/src/sae/payload/payload/apriltag_localizer.py) rescales the detector's 165 mm pose estimate to the selected black square size. Changing the aircraft pose or mounts requires updating the corresponding world coordinates and rerunning the scene tests.

The [firmware camera driver](../payload_controller/components/drivers/camera/camera.cpp) receives position via DDS. [Drone costmap](../ros_ws/src/sae/drone_costmap/src/drone_costmap.cpp) and [approach mode](../ros_ws/src/sae/payload/payload/modes/PayloadApproachMode.py) are separate planning components. They need an aircraft pose on `/drone_pose`. The camera launch alone does not run a docking mission.
