# MoveIt Commander for Foxglove

MoveIt Commander displays live ROS 2 robots and cell geometry in a Three.js viewport. Phase 5 validates six-axis end-effector goals with MoveIt IK and previews the accepted robot configuration. URDF and TF visualization works before MoveIt starts. Planning and execution are reserved for Phase 6.

## Build and install

Run `./install.sh` from this directory inside `ros2_jazzy` to install the version in `package.json` directly into Foxglove Desktop. The script installs the locked npm dependencies, builds the extension and replaces its previous local version. Use Node.js 24.15+ or 26 in the container. Reopen Foxglove if it is already running.

To run the checks and build a portable `.foxe` archive, use the following commands in `ros2_jazzy`.

```sh
npm ci
npm run typecheck
npm test
npm run package
```

For manual installation, open the generated `.foxe` archive in Foxglove Desktop. Connect using **Open connection → Foxglove WebSocket**, then add **MoveIt Commander** to the layout. See the [Foxglove extension installation docs](https://docs.foxglove.dev/docs/extensions/local-development).

Foxglove lists the extension as `moveit_commander` and identifies it internally as `alexanderminor.moveit_commander`. Layouts saved with an older extension ID still reference that installation. To use the new ID in an existing layout, add a new MoveIt Commander panel from the renamed extension and copy over the settings you want to keep.

## Load robot models

1. In the settings pane, open **Models → Add model** and select a description topic. Click an option or highlight it with the arrow keys and press Enter. Sources appear as their publishers start.
2. **View → Display frame** defaults to `world`. Choose a frame connected to your models by TF. If a robot’s TF frames add a prefix to the URDF link names, enter it under **Frame prefix**, including any trailing `_` or `/`. The panel subscribes to `/tf` and `/tf_static`.
3. In the native settings under **Models**, use a model’s eye to toggle visibility, its camera to focus, and its trash icon to remove it. The layout saves sources, visibility, prefixes and the display frame. Expand a model to see its status. Warnings identify missing frames and assets.

The source dropdown lists `std_msgs/msg/String` topics ending in `/robot_description`. Publish complete URDF XML with transient-local durability for late subscribers.

The viewport uses the latest TF per child frame. Measured transforms take precedence over URDF fixed origins, including the RGT tools. A disconnected root waits for TF. A missing moving joint hides its branch. Select a reachable display frame to inspect a standalone robot without `world`. The viewport uses `world` while the field is empty.

## Select a MoveIt robot

1. Open **MoveIt → Robot** in the panel settings. Choose a namespace such as `/ur20` or `/nex10`. A server becomes selectable when the bridge exposes its IK and planning services and the panel can read a usable group. Incomplete entries show what is missing.
2. Check **Model**. The panel matches loaded models by namespace, robot name, links and joints. If more than one source matches equally well, choose the correct one. You can inspect a server before adding its visual model.
3. Choose **Planning group** and **End-effector link**. The default is the SRDF chain tip, such as `ur20_tool0`. The list also includes rigidly connected links. A group known to lack an IK solver is disabled. If solver parameters are inaccessible, the panel reports **Solver unverified**.

Under **MoveIt → Status**, **Joint state** tracks finite positions for the group's active joints on the namespaced `joint_states` topic or, if absent, `/joint_states`. Positions expire after two seconds without a sample. **IK** and **Planning** indicate interface availability. **Execution** reports the action separately and waits for current joint positions. Hover over a status row or warning icon for details. Goal validation status appears in the viewport.

MoveIt selections last for the live session. Losing the server or disconnecting clears the selection and cancels pending reads. Choose the robot again after it returns. Saved visual models remain in the layout.

## Edit a goal

1. Select a MoveIt robot and show its matching model. When the end-effector link has a measured pose, the marker starts there. The live robot continues following TF while the goal stays where you put it.
2. Drag an arrow to translate along one axis, a ring to rotate, or the center sphere to move freely in the plane parallel to the camera view. Red is X, green is Y and blue is Z. Hover highlights the active handle in gold. The camera stays fixed during the drag. Orbit the view if two handles overlap.
3. The gizmo defaults to the goal TCP orientation (**Tool**). Open **Goal → Gizmo axes** to switch to **Display**. In display mode the short inner axes show the TCP orientation. The center sphere follows the camera view in both modes.
4. Under **Goal → Coordinates**, enter **Position** in meters and **Orientation** as fixed-axis roll, pitch and yaw in degrees. **Coordinate frame** defaults to the display frame and can use any connected TF frame, such as the robot base or a workpiece frame. Switching frames preserves the marker pose and converts the numbers. If the reference moves, the numbers update while the marker stays in place in the viewport. Numeric editing waits if TF to the selected reference is unavailable.
   Under **Goal → Snap**, **Move snap** and **Rotate snap** set drag increments from the start of each gesture. Zero disables snapping. Numeric edits remain exact.
5. Use the circular arrow beside **Goal** to **Reset goal to current pose**. Changing robot, group, end-effector link, model, frame prefix or display frame starts a fresh editing session. Goals and editing options are temporary.

**TCP** defaults to the selected MoveIt link. Choose **Rigid offset** to reveal **Goal → TCP Offset**, where you can set the TCP position and orientation relative to that link. You can also select a live TF descendant of the planning group tip (`tool0` on UR20 and NEX10). The list includes both static and dynamic TF. For example, when the grinder is attached, its `grinder_tooltip` frame is selectable. When the tool moves back to the tray, its frames are removed from the available TCP choices. If the selected TCP becomes unavailable, the panel clears the goal and lets you choose another TCP. Changing the TCP or its configured offset initializes the goal from the measured pose.

## Validate and preview a goal

Drag the gizmo or enter a pose under **Goal → Coordinates**. The panel validates the corresponding MoveIt-link pose in the robot's URDF root frame. The editable gizmo follows the requested TCP, and the teal marker and translucent robot show the last accepted IK solution. Joints outside the planning group follow measured TF. Mimic joints driven by the group follow the preview solution.

The viewport distinguishes pending validation, a solver failure and a timeout. During a drag, successful IK samples can advance the teal marker and preview while the gizmo follows the pointer. Intermediate replies arriving over 250 ms after their request are discarded. After release, only the final goal can advance the preview. When a goal fails, the preview holds the last accepted configuration. Resetting the goal or changing the arm, group, end-effector link, TCP or model clears the previous solution.

The panel sends up to one request every 120 ms, with one in flight. The first request uses current measured joint positions. Later requests use the last accepted solution as the seed.

IK checks self-collision and objects in the selected MoveIt planning scene. To participate in collision checking, cell geometry and attached tools must be present in that scene. Loading a visualization URDF in the panel only adds its visuals. MoveIt Jazzy can report `NO_IK_SOLUTION` when its solver exhausts the search budget. The panel shows **No collision-free IK solution found** for that response and reports explicit MoveIt and bridge deadline timeouts separately. [MoveIt Jazzy IK implementation](https://github.com/moveit/moveit2/blob/2.12.4/moveit_ros/move_group/src/default_capabilities/kinematics_service_capability.cpp)

### Required MoveIt interfaces

Keep `services` and `connectionGraph` enabled. Discovery uses ROS types and graph providers, so renamed servers and remapped services work when their provider is visible. Without a graph, the panel assumes one `move_group` per namespace.

| Purpose | ROS 2 interface |
| --- | --- |
| Descriptions | The provider's `get_parameters` service, `robot_description` and `robot_description_semantic` string topics, or bridge parameter reads |
| Solver | `robot_description_kinematics.<group>.kinematics_solver` on the MoveIt node |
| IK and planning | `moveit_msgs/srv/GetPositionIK` and `moveit_msgs/srv/GetMotionPlan` with ROS 2 CDR schemas |
| Joint positions | `sensor_msgs/msg/JointState` |
| Execution | `moveit_msgs/action/ExecuteTrajectory` with `send_goal`, `get_result`, `cancel_goal`, `feedback` and `status` under the same `_action` path |

## View controls

- Drag with the left or middle button to pan along the ground plane.
- Right-drag or Shift-drag to orbit around the camera target.
- Scroll to zoom.
- In **View**, show or hide the grid and XYZ axes independently. Set grid spacing and axis length in meters.
- Expand a model under **Models** to set its opacity from 0–100%. This scales the original material opacity.
- Open the native panel settings in the left sidebar and choose **View → Reset camera** from the section menu.

## Bridge configuration

The panel follows Foxglove’s active live WebSocket connection and opens its own socket to that host and port for discovery, ROS 2 CDR subscriptions, parameter reads and assets. Use a directly reachable bridge at the root path. Port 443 uses `wss` and other ports use `ws`. Keep `connectionGraph` enabled for detecting publisher loss when a subscription keeps a channel advertised. Allow the selected topics, TF, and either `parameters` or the nodes’ `get_parameters` services.

Enable `assets` and source the workspace overlay before starting the bridge. The panel loads visual primitives, STL, COLLADA (DAE), OBJ/MTL and glTF 2.0 (GLB or JSON), including Draco-compressed GLBs. The decoder is bundled. Use `package://` mesh URIs. The bridge must also allow any referenced textures, materials and buffers. Bridge 3.6.3’s default asset allowlist omits `.bin`, so use embedded buffers or explicitly allow the relevant glTF sidecars.

The panel checks `include_hidden` through the bridge’s standard read-only parameter service and shows a viewport warning if the flag is disabled.

```sh
ros2 run foxglove_bridge foxglove_bridge --ros-args -p include_hidden:=true
```

Keep the bridge’s `services` capability and the node’s `get_parameters` service enabled so the panel can read the flag. If you customize topic or service allowlists, allow the required action topics and services. See the [Foxglove Bridge 3.6.3 launch settings](https://github.com/foxglove/foxglove-sdk/blob/ros-v3.6.3/ros/src/foxglove_bridge/README.md).

Launch a local bridge in `ros2_jazzy` if one is needed:

```zsh
distrobox enter --no-tty --name ros2_jazzy -- zsh -c '
  set -e
  source /opt/ros/jazzy/setup.zsh
  cd /home/alex/ros2_ws
  source install/setup.zsh
  exec ros2 launch foxglove_bridge foxglove_bridge_launch.xml address:=127.0.0.1 include_hidden:=true
'
```

The target is Foxglove Desktop 3.7.0. The mock-cell checks use Node.js 26.15, Three.js 0.187.0, urdf-loader 0.13.1, ROS 2 Jazzy, MoveIt 2.12.4 and Foxglove Bridge 3.6.3. The active WebSocket source is reported by [Foxglove’s extension API](https://docs.foxglove.dev/docs/extensions/extension-api/type-aliases/RenderState#connection).

## Verification

For a read-only check against a running UR20, NEX10 and RGT cell, run this in the extension directory inside `ros2_jazzy`. The tests compare every URDF link to TF and check both MoveIt servers, groups, tips, solver settings, joint positions, action endpoints and fixed tool-hook goal conversions.

```zsh
FOXGLOVE_CELL_URL=ws://127.0.0.1:8765 npm test -- test/cell.live.test.ts test/moveit.live.test.ts
```

On the UR20 and NEX10 mock cell, run the Phase 5 acceptance checks in `ros2_jazzy`. They exercise reachable, unreachable, near-singular and self-colliding goals using IK, FK and state validity service calls. These calls leave the robot state and planning scene untouched.

```zsh
FOXGLOVE_IK_URL=ws://127.0.0.1:8765 npm test -- test/ik.live.test.ts
```

In Foxglove Desktop, select one arm, focus its model and drag the marker a short distance. Check that the translucent preview follows a reachable goal and the live robot stays in place. Enter a pose outside the arm's reach and confirm that the last accepted marker and preview stay in place. Drag quickly in both directions, then stop and check that validation settles on the final edit. Reset the goal and repeat on the other arm with a rigid TCP offset.

To check the goal editor in Desktop, select each arm in turn, focus its model and drag each arrow and ring in both axis modes. Drag the center sphere diagonally and verify that the marker moves across the screen at the same depth and orientation. Check that camera controls work again after release. Try 0.01 m and 15° snapping, then type an exact pose off those increments. Switch the coordinate frame between `world` and the robot base and verify that the numeric pose changes while the marker stays in place. Select the robot’s `tc_hook` TCP and check that the marker starts at the hook. Select **Rigid offset** and enter 0.1 m along link X. Check that the marker starts at that offset along the link’s X axis. Switch robots and verify that the old goal clears.

For the late-start test, use a separate, unused `ROS_DOMAIN_ID` in all demo shells. Start a local bridge on port 18765, `ros2 launch ur_robot_driver ur_rsp.launch.py ur_type:=ur5e robot_ip:=127.0.0.1 use_mock_hardware:=true` and `ros2 run joint_state_publisher joint_state_publisher` in separate shells. Run `FOXGLOVE_DEMO_URL=ws://127.0.0.1:18765 npm test -- test/moveit.live.test.ts`. Follow the prompts to start, stop and restart `ros2 launch ur_moveit_config ur_moveit.launch.py ur_type:=ur5e launch_rviz:=false`. The test expects the stock demo in the root namespace.

For Phase 3 Desktop acceptance, select each arm under **MoveIt**. Check the matching model, six current joints, `<robot>_manipulator` group and `<robot>_tool0` default. Switch to the flange, then change robots and check that the new tip is selected. In the isolated demo, open the panel before launching MoveIt. Check that the robot becomes selectable, disappears on shutdown and returns unselected after restart.

For Desktop acceptance on the RGT test cell, load `/ur20/robot_description`, `/nex10/robot_description`, and `/rgt/robot_description`. Pan, orbit, zoom, focus each robot, reset and resize. Hide one model, save and reopen the layout, and confirm that visibility persists. Select an unknown frame, check that the models wait, then switch back to `world`. On an isolated test domain, start a late description, replace it with a URDF referencing a missing mesh, then stop and restart its publisher. Check that the warning names the asset and that exactly one copy returns. Disconnect and reconnect the source and verify that models reload.

The optional live transport test exercises schema discovery, parameter reads, asset retrieval, and the read-only `ListParameters` service. For an isolated test, launch the bridge and `ros2 run action_tutorials_py fibonacci_action_server` in separate `ros2_jazzy` shells with the same unused `ROS_DOMAIN_ID`. Source the workspace overlay in the bridge shell so it can resolve package assets. Append `port:=18765` to the bridge launch command, then run:

```zsh
cd /home/alex/ros2_ws/src/foxglove_moveit_commander
FOXGLOVE_TEST_URL=ws://127.0.0.1:18765 npm test -- test/bridge.live.test.ts
```

Set `FOXGLOVE_TEST_HIDDEN=false` when testing a bridge launched with `include_hidden:=false`. The test inspects the demo action’s advertisements without sending a goal.
