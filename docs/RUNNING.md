# Running the Simulation and Skippy (Hardware)

This page shows common commands to run the simulation in Gazebo and the Skippy hardware testing flow.

## Gazebo (Simulation Testing Platform)

This project reuses much of the Virtual RobotX (`vrx_gz`) Gazebo setup with a custom vehicle replacement.


1. Build and source (```colcon build --merge-install``` and then ```source install/setup.bash``` in every terminal).
2. Launch the simulation world:

```bash
ros2 launch vrx_gz flippy.launch.py
```

3. Run planner and controller nodes (examples):

```bash
ros2 run planner basket_path
ros2 run control pos_pid
```

### Notes
- `basket_path` publishes reference paths and basket/world-frame positions used by controllers.
- Replace `pos_pid` with the node you want to test (`mpc` variants are available in `control` packages).
- run ```ros2 run visualizations plot_pose``` to save relevant topics as .npy files

## Skippy (Hardware Testing Platform)

Skippy is a small catamaran used for tank testing (sometimes called `miniFlippy` in the repo). These notes summarize hardware-test-specific files and workflows.

1. The Arduino program to run on Skippy is in `miniFlippyArduino/thrusterController.ino`.

2. Ensure `comms` nodes are running on the host connected to Skippy's USB camera and network/serial link to the Arduino. The miniFlippy launch script launches all the comms nodes.

```bash
ros2 launch vrx_gz miniflippy.launch.py
```

3. Run planner and controller nodes (examples):

```bash
ros2 run planner basket_path
ros2 run control mini_pos_pid
```

4. run ```ros2 run visualizations plot_pose``` to save relevant topics as .npy files

