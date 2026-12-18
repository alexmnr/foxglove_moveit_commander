# MoveIt Commander for Foxglove

MoveIt Commander displays multiple live ROS 2 robot and cell descriptions in a Three.js viewport. Phase 2 is read-only. It needs URDF and TF data and works before MoveIt starts. It makes no motion requests.

## Build and install

Run `./install.sh` from this directory to install the version in `package.json` directly into Foxglove Desktop. The script enters `ros2_jazzy` if needed, installs the locked npm dependencies, and builds and installs the extension. Use Node.js 24.15+ or 26 in the container. Reopen Foxglove if it is already running.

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

The target is Foxglove Desktop 3.7.0. Phase 2 was tested in a Chromium WebGL harness with Node.js 26.15, Three.js 0.187.0, urdf-loader 0.13.1, ROS 2 Jazzy and Foxglove Bridge 3.6.3. The active WebSocket source is reported by [Foxglove’s extension API](https://docs.foxglove.dev/docs/extensions/extension-api/type-aliases/RenderState#connection).

## Verification

For a read-only check against a running UR20, NEX10 and RGT cell, run this in the extension directory inside `ros2_jazzy`. The test compares every URDF link to independently composed TF poses and checks both robots’ parameter descriptions.

```zsh
FOXGLOVE_CELL_URL=ws://127.0.0.1:8765 npm test -- test/cell.live.test.ts
```

For Desktop acceptance on the RGT test cell, load `/ur20/robot_description`, `/nex10/robot_description`, and `/rgt/robot_description`. Pan, orbit, zoom, focus each robot, reset and resize. Hide one model, save and reopen the layout, and confirm that visibility persists. Select an unknown frame, check that the models wait, then switch back to `world`. On an isolated test domain, start a late description, replace it with a URDF referencing a missing mesh, then stop and restart its publisher. Check that the warning names the asset and that exactly one copy returns. Disconnect and reconnect the source and verify that models reload.

The optional live transport test exercises schema discovery, parameter reads, asset retrieval, and the read-only `ListParameters` service. For an isolated test, launch the bridge and `ros2 run action_tutorials_py fibonacci_action_server` in separate `ros2_jazzy` shells with the same unused `ROS_DOMAIN_ID`. Source the workspace overlay in the bridge shell so it can resolve package assets. Append `port:=18765` to the bridge launch command, then run:

```zsh
cd /home/alex/ros2_ws/src/foxglove_moveit_commander
FOXGLOVE_TEST_URL=ws://127.0.0.1:18765 npm test -- test/bridge.live.test.ts
```

Set `FOXGLOVE_TEST_HIDDEN=false` when testing a bridge launched with `include_hidden:=false`. The test inspects the demo action’s advertisements without sending a goal.
