# MoveIt Commander for Foxglove

MoveIt Commander is an interactive Three.js viewport for ROS 2. It displays an XY grid and XYZ axes and follows Foxglove’s theme. The panel reads bridge configuration through the active Foxglove WebSocket data source.

## Build and install

From this directory, with Node.js 24 and npm installed:

```sh
npm ci
npm run typecheck
npm test
npm run package
```

Open `rgt.foxglove-moveit-commander-0.1.2.foxe` in Foxglove Desktop, connect to the ROS bridge using **Open connection → Foxglove WebSocket**, then add **MoveIt Commander** to the layout. A developer seat is required to install local extensions. See the [Foxglove extension installation docs](https://docs.foxglove.dev/docs/extensions/local-development).

## View controls

- Drag with the left or middle button to pan along the ground plane.
- Right-drag or Shift-drag to orbit around the camera target.
- Scroll to zoom.
- Open the native panel settings in the left sidebar and choose **View → Reset camera** from the section menu.

## Bridge configuration

In the native panel settings, **Bridge → Hidden endpoints** shows whether the bridge exposes hidden endpoints. The panel reads `include_hidden` through the bridge node’s standard read-only parameter service. If you renamed or namespaced the node, enter its fully qualified name under **Bridge → ROS node**. The default is `/foxglove_bridge`.

If `include_hidden` is disabled, the viewport shows an error with the command to expose the ROS 2 action endpoints.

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

The panel targets Foxglove Desktop 3.7.0 and ROS 2 Jazzy with Foxglove Bridge 3.6.3. The active WebSocket source is reported by [Foxglove’s extension API](https://docs.foxglove.dev/docs/extensions/extension-api/type-aliases/RenderState#connection).

## Verification

In Foxglove, resize the viewport, pan, orbit, zoom, and reset the camera from native panel settings. Switch between active WebSocket sources with `include_hidden` enabled and disabled and check that the on-screen error follows the selected source.

The optional live transport test exercises schema discovery, parameter reads, asset retrieval, and the read-only `ListParameters` service. For an isolated test, launch the bridge and `ros2 run action_tutorials_py fibonacci_action_server` in separate `ros2_jazzy` shells with the same unused `ROS_DOMAIN_ID`. Source the workspace overlay in the bridge shell so it can resolve package assets. Append `port:=18765` to the bridge launch command, then run:

```zsh
cd /home/alex/ros2_ws/src/foxglove_moveit_commander
FOXGLOVE_TEST_URL=ws://127.0.0.1:18765 npm test -- test/bridge.live.test.ts
```

Set `FOXGLOVE_TEST_HIDDEN=false` when testing a bridge launched with `include_hidden:=false`. The test inspects the demo action’s advertisements without sending a goal.
