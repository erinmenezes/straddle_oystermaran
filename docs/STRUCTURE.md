# Repository Structure & Package Overview

High-level summary of the main packages and folders in this workspace.

## Control (vrx_ws)
ROS nodes for manual, PID, and MPC control. 

Nodes labeled `mini` were tuned for Skippy. 

Controllers take boat pose, basket positions, and a reference path and output thruster commands and goal poses.

## Planner (vrx_ws)
Nodes to form basket paths used for testing. 

Primary node: `basketPath.py` which publishes reference paths, intermediate points between baskets, basket positions in world frame, and boat position.

## Comms (hardware testing) (vrx_ws)
Hardware interface nodes for Skippy testing:
- `video`: captures USB camera frames and publishes a ROS Image topic.
- `tagPosePub`: consumes the image topic, detects hardcoded ArUco tags for baskets and boat, and publishes poses.
- `mqttPub`: converts thruster command topics to string messages for the Arduino on Skippy (via MQTT or configured transport).

## Visualizations (vrx_ws)
Nodes to save and plot data during a run. Run during experiments to collect real-time topic data.

## Plotting (vrx_ws)
Standalone plotting scripts used to visualize trial results.

## miniFlippyArduino
Arduino sketches for Skippy. The primary thruster program is `thrusterController.ino`.

## arucoTesting
Utilities and scripts for generating ArUco tags, camera calibration, and tag-based pose detection.

## vrx_ws / vrx_gz (vrx_ws)
Gazebo-based packages and models 

#### Key files
- `vrx_gz/config/flippy.yaml` and `vrx_gz/config/mini_flippy.yaml`: remote control mappings and gains for sim and hardware.
- `vrx_gz/launch/flippy.launch.py` and `vrx_gz/launch/miniflippy.launch.py`: launch scripts for sim world or hardware comms.
- `vrx_gz/worlds/`: world files used (primary: `sydney_regatta.sdf`).
- `vrx_gz/models/`: includes `oyster_basket`, `oyster_basket_skinny`, `flippy`, `flippy_twoThrusters` and other models. `flippy_twoThrusters` was used for stern-thruster tests.
- `vrx_gz/src/vrx_gz/createBasketArray.py`: generator to create the basket array based on number of columns and rows (adjust variables in the script).

#### Notes
Many VRX plugins and models were left in place; the main change is the vehicle/model replacement. If you modify models or plugin behavior, re-run builds and verify plugin library paths.