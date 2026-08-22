STRADDLE: Safe TrajectoRies for an Autonomous vehicle in crowDed Dynamic Littoral Environments 


This repo contains code in Erin Menezes's Master's Thesis (Sept. 2024 - May 2026). The documentation here is in progress. 

<!--link to thesis
#link to documentation? -->

This repo contains the relevant folders and files from the oyster_sim repo in the MIT Oystermaran Entreprise hosted at the private github here: https://github.mit.edu/OysterMaran/oyster_sim. Contact Andrew Bennett (abennett@mit.edu) to be added. 





Instructions for Use (coming soon): 
To run sim
colcon build --merge-install (before running code for first time and after updating code)
source install/setup.bash (in all terminals)
ros2 launch vrx_gz flippy.launch.py (launches the world)
ros2 run planner basket_path 
ros2 run control pos_pid 



Planner: 
- i was only using basketPath.py --> basket_path node, takes in basket array and flippy pose, baskets are reported in basket array as 


models
worlds
teleop, launch file and config

To run Skippy
- comms folder deals with video, tag publisher and mqtt publishing. there is a tester file in there too

Run sydney regatta: ros2 launch vrx_gz competition.launch.py world:=sydney_regatta
teleop for remote control: ros2 launch vrx_gz usv_joy_teleop.py (https://github.com/osrf/vrx/wiki/teleop_tutorial)




Created by:
Erin Menezes
Last Updated: May 7, 2026
