# MoveIt Commander for Foxglove

[![UR20 and NEX10 in Foxglove with a translucent MoveIt goal preview](docs/preview.jpg)](docs/preview.mp4)

[Watch the demo (2:03)](docs/preview.mp4)

Visualize live ROS 2 robots, cell geometry and attached tools. Set TCP pose or joint goals, check them with MoveIt, and preview and execute trajectories in Foxglove Desktop.

## Quick start

1. Open a `.foxe` build in Foxglove Desktop, or run `./install.sh` in `ros2_jazzy` and restart Foxglove.
2. Start and connect to your Foxglove WebSocket bridge
```bash
ros2 run foxglove_bridge foxglove_bridge --ros-args -p include_hidden:=true
```
3. Add **MoveIt Commander** to your layout.
3. Add a robot description under **Models → Add model**. Select the arm under **MoveIt → Robot** to edit goals and plan motion.

Run `./uninstall.sh` to remove the local extension.

[Development and agent guide](AGENT.md) · [Changelog](CHANGELOG.md)
