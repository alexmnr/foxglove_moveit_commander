# Changelog

## 1.0.0

- Show attached tool geometry with the robot during IK and trajectory previews, including while dragging the goal.
- Add an uninstall script and keep only the current archive when packaging a release.

## 0.7.1

- Add **None** to the MoveIt robot selector to clear the active robot and its goal.

## 0.7.0

- Add joint-position goals in degrees for rotary joints and meters for prismatic joints. Check bounds and collisions, preview the requested configuration, and verify the final trajectory waypoint against the requested joints.

## 0.6.0

- Discover MoveIt planners, including Pilz PTP and LIN, and plan six-axis goals with independent velocity and acceleration scaling.
- Loop the amber trajectory preview alongside the measured robot. Pause playback and scrub to a selected time.
- Execute the retained trajectory once, track its ROS action result by goal ID, and stop the selected MoveIt instance through its execution event topic.
- Invalidate plans on goal, motion-setting or starting-state changes. Recover execution results after reconnect without resubmitting goals.

## 0.5.1

- Show recent collision-aware IK samples during continuous gizmo dragging. The release pose still gets its own validation status, and late intermediate replies are discarded.

## 0.5.0

- Validate dragged and numeric goals with collision-aware MoveIt IK over the bridge. Requests use the last accepted solution as the seed and superseded replies are discarded.
- Show a translucent preview of the selected robot and hold the last accepted pose while a newer goal is pending, times out, or fails. Out-of-group joints keep following measured TF and driven mimic joints follow the IK solution.

## 0.4.4

- Grouped Goal settings into Coordinates, Snap, and TCP Offset and removed the converted link pose readouts.

## 0.4.3

- Updated TCP choices from the live TF tree to include attached tools and their descendants.
- Added a coordinate frame selector for goal entry and converted link readouts.

## 0.4.2

- Moved MoveIt diagnostics into a Status subsection with text and icons.

## 0.4.1

- Defaulted the goal gizmo to tool axes and added a center sphere for translation parallel to the camera view.

## 0.4.0

- Added a draggable six-axis goal marker with display and tool axes, optional snapping and camera locking during drags.
- Added native goal settings for exact XYZ and roll, pitch and yaw entry, reset to the measured pose, rigid TCP offsets and fixed TF descendants.
- Added converted link pose readouts and tests for pointer gestures, goal resets and both live robots’ tool frames. Goal editing stays local to the panel.

## 0.3.0

- Added MoveIt discovery by service and action type, with graph-based provider tracking.
- Added native robot, model, planning group and end-effector selectors. Ambiguous model matches require an explicit choice.
- Added separate IK, planning, joint state and execution diagnostics. Stale joint samples expire, and server loss clears pending reads and selections.
- Added read-only live checks for the UR20 and NEX10 cell and a late-starting UR5e demo.

## 0.2.6

- Renamed the extension package to `moveit_commander` under the Alexander Minor publisher.

## 0.2.5

- Removed the manual source entry and added a trash icon that removes models directly.

## 0.2.4

- Added grid spacing, axis length, independent grid and axis visibility, and per-model opacity settings.

## 0.2.3

- Moved the model source dropdown back to the settings pane. Selecting a topic adds it immediately.

## 0.2.2

- Added a model source picker in the viewport. Click a suggestion or press Enter to add a source.

## 0.2.1

- Limited model suggestions to topics ending in `/robot_description` and removed the Transforms and Bridge settings sections.
- Fixed clearing and replacing the display frame. An empty field uses `world` in the viewport.

## 0.2.0

- Added saved models from ROS 2 description topics and node parameters, live TF placement, frame selection, visibility controls and camera focus.
- Added bridge-backed URDF visuals with materials, textures, STL, COLLADA, OBJ/MTL and glTF including Draco GLBs.
- Added per-model diagnostics and recovery from late, changed, withdrawn and restarted descriptions. Included a read-only live cell test.

## 0.1.2

- Restored the native MoveIt Commander panel title and added the ROS 2 command to enable hidden endpoints.

## 0.1.1

- The viewport fills the panel with an XY grid and XYZ axes. Pan, orbit, and zoom work directly in the scene.
- The panel uses Foxglove’s active data source and reports disabled hidden action endpoints in the viewport and native settings.

## 0.1.0

- Added a themed 3D test viewport and persistent bridge URL.
- Added bridge reconnect, discovery, schema inspection, and read-only ROS diagnostics.
