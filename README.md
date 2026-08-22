# STRADDLE: Safe TrajectoRies for an Autonomous vehicle in crowDed Dynamic Littoral Environments

This repo contains code in Erin Menezes's Master's Thesis (Sept. 2024 - May 2026). It is a continuation of the Oystermaran project at MIT Sea Grant (<https://seagrant.mit.edu/oystermaran/>). It develops two testing platforms for autonomy development for the Oystermaran without relying on the actual vehicle being "test-ready". This allows for parallel work on hardware and software. Basic control autonomy is developed and tested on these two platforms to demonstrate usage of testing platforms and extend the project's autonomy stack. 

**Link to thesis in MIT DSpace coming soon.**

This repository contains the relevant folders and files from the `oyster_sim` project in the MIT Oystermaran Enterprise (private): https://github.mit.edu/OysterMaran/oyster_sim. Contact Andrew Bennett (abennett@mit.edu) to be added.

## Summary
Two controllers (`MPC` and `PID`) were evaluated on two testing platforms: Gazebo (sim) and Skippy (miniature catamaran, sometimes referred to as `miniFlippy` in the code).

<img src="docs/docsImages/flippyinBaskets.png" alt="FlippyInSim" width="200">
<img src="docs/docsImages/imageboatNBaskets_Tank.png" alt="Skippy" width="500">

<img src="docs/docsImages/architecture.png" alt="Architecture" width="100%">

## Quicklinks
- How to run: [docs/RUNNING.md](docs/RUNNING.md)
- Repo structure: [docs/STRUCTURE.md](docs/STRUCTURE.md)

## Prerequisites
- ROS2 Humble
- Gazebo Garden

## Quick start (Sim)

1. Build the workspace (first time and after code updates):

```bash
colcon build --merge-install
```

2. Source the install setup in every new terminal:

```bash
source install/setup.bash
```

3. Example: launch the Gazebo world and run planner/control nodes

```bash
ros2 launch vrx_gz flippy.launch.py
ros2 run planner basket_path
ros2 run control pos_pid
```


Maintained by Erin Menezes

Created: Sept 2024 - Last updated: Aug 2026
