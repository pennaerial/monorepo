# Payload modifications

The [standard camera study](payload-autonomy.md) covers autonomous parking, coordinate transfer, return to the spar and the limits of the simulation. The camera-only worlds support a landed Advanced Class aircraft and a separate ring of calibration targets. Both use the same rover and camera pipeline. The [behavior map](payload-behavior-map.md) links the evidence and outstanding checks.

## Aircraft scene

For autonomous delivery, [the parking simulation](../analysis/delivery-replay/README.md#closed-loop-delivery) builds a temporary world with the surveyed perimeter and a variable landing pose. The [survey](../ros_ws/src/sae/payload/payload/dlz.py) keeps WGS84 fixes usable after the aircraft moves. The [pilot](../payload_controller/components/payload/parking.cpp) fuses encoder travel and gyro yaw with two-tag camera poses in the landed aircraft frame. The [companion](../ros_ws/src/sae/payload/payload/parking_node.py) can publish wheel targets to the [firmware speed loop](../payload_controller/components/payload/wheel_drive.hpp) over DDS. The Linux firmware now waits at zero instead of applying fixed test speeds. ESP32 startup and the hardware encoder stub remain unchanged.

[The fixed camera world](../gz-models/worlds/payload_aircraft.sdf) places the stationary V3.2 airframe 0.85 m ahead of the rover spawn. The [model](../gz-models/models/advanced_aircraft/model.sdf) uses separate frame and film meshes for rendering and static collision. The tags are visual only. The simulation uses a translucent red film for contrast, inspired by the 2026 photo. The airframe stays fixed. Winching and release are outside the simulation.

The [importer](../gz-models/models/advanced_aircraft/wrap_tags.py) converts the supplied Wrapped airframe.step in millimeters. STEP +X points toward world +Y, STEP +Y points down and STEP +Z points toward world −X. The 236 mm lift brings the lowest point within 0.01 mm of the ground.

**Front means the payload side, opposite the landing gear.** The [docked STL](assets/dock-mountedangle.png) shows the rover on CAD +Z above tag 21. The [wheel side](assets/dock-gear.png) faces world +X. The front camera looks along world +X, so left is world +Y. These face names apply to the upright aircraft. The nose points up.

The modeled stickers measure 63.5 mm including the border and 50.8 mm across the black square. Each pattern comes from its tag36h11 image. The importer projects a 41 by 41 grid onto the surface, corrects the row and column lengths, and places the ink and paper 0.18 mm above the surface to avoid rendering overlap. The edges of the black square define a representative orientation for the planar pose estimator. Film wrinkles and adhesive behavior are unmodeled.

| ID | Location | Mounting detail |
|---|---|---|
| 20, 21, 22 | Payload side, left to right | Wing tags 362 and 315 mm from center at 123 mm height. A fitting shifts 20 outward. Center tag 21 sits on the rear spar at 86.8 mm. |
| 23, 24, 25 | Landing gear side, left to right while facing the gear | Wing tags 315 mm from center at 123 mm height. Center tag 24 bridges the rib and rear spar at 86.8 mm. |
| 26, 27 | Left and right fins as seen from the front | 54 mm above ground on the flat outside faces |

Each face reads in order from the rover's viewpoint. Tags 20 and 25 share the end with fin 26. Tags 22 and 23 share the end with fin 27. The calibration ring uses a separate range of IDs. Regenerate the local meshes whenever IDs change because the ink geometry encodes each number.

## Delivery and capture

The [route planner](../payload_controller/components/payload/routes.cpp) prefers inset corners and then searches the perimeter. Keeping the center free can make a landing infeasible. Before release the planner checks a departure corridor and, when another rover is waiting, reserves a path from its stored position around the new parking spot. It repeats that check against the saved stop. A landing with no clear route results in a hold.

The [capture pilot](../payload_controller/components/payload/capture.cpp) turns toward the tag map before moving, routes around the fins and aligns on the flight-top side of the rear spar. The [camera fit](../ros_ws/src/sae/payload/payload/capture.py) uses the mapped corners and the previous wheel and gyro estimate. A distant fin mainly corrects heading. Only fresh observations of tag 21 qualify for the final stop. A lone tag cannot produce a delivery record.

The [forward camera](../ros_ws/src/sae/payload/payload/camera_node.py) keeps exposure timestamps and full-image corner coordinates through the crop. [Reverse steering](../ros_ws/src/sae/payload/payload/tracked.py) limits blind travel and requires fresh pairs to save. The [passive camera check](../ros_ws/src/sae/payload/payload/camera_check.py) measures usable rate and stationary pose error on the companion without a motor command path.

The [companion bridge](../ros_ws/src/sae/payload/payload/parking_node.py) runs one maneuver per process. [Flight and handoff checks](../ros_ws/src/sae/payload/payload/interlock.py) gate motion on a stable disarmed landing. The aircraft supplies read-only [Penn AiR PX4 telemetry](../ros_ws/src/sae/payload/README.md#px4-inputs). The [motion gate](../ros_ws/src/sae/payload/payload/permission.py) checks the mission, camera timing, mechanism contacts and [aircraft IMU](../ros_ws/src/sae/payload/payload/imu_rest.py) before release and during capture. The drive defaults to disabled. See [record transfer and start order](../ros_ws/src/sae/payload/README.md#capture-handoff) for coordinating two isolated rover controllers.

## Localization and planning

The [delivery recorder](../ros_ws/src/sae/payload/payload/delivery_node.py) uses the front tags while the rover reverses away. The [coordinate calculation](../ros_ws/src/sae/payload/payload/delivery.py) subtracts the center of tag 21 from the map, so Gazebo's spawn translation cancels. It fits the visible tag corners together, removes the camera mounting offset and rotates the antenna-to-rover vector into north, east and down with the full PX4 attitude. This works with the nose vertical, where the nose's horizontal bearing is poorly defined. See [calibration and saving](../ros_ws/src/sae/payload/README.md#delivery-coordinates).

The [camera launch](../ros_ws/src/sae/payload/launch/payload_camera_sitl.launch.py) selects the [aircraft map](../ros_ws/src/sae/payload/config/aircraft_apriltag_map.yaml) or the [ring map](../ros_ws/src/sae/payload/config/apriltag_map.yaml). The [localizer](../ros_ws/src/sae/payload/payload/apriltag_localizer.py) rescales the detector's 165 mm pose estimate to the selected black square size. Changing the aircraft pose or mounts requires updating the corresponding world coordinates and rerunning the scene tests.

The [firmware camera driver](../payload_controller/components/drivers/camera/camera.cpp) receives position via DDS. [Drone costmap](../ros_ws/src/sae/drone_costmap/src/drone_costmap.cpp) and [approach mode](../ros_ws/src/sae/payload/payload/modes/PayloadApproachMode.py) are separate planning components. They need an aircraft pose on `/drone_pose`. The camera launch alone does not run a docking mission.
