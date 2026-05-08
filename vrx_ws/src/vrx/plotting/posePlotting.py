
#%% 
import numpy as np
import matplotlib.pyplot as plt
import os

from plottingUtils import *

# folder = '/Users/erinmenezes/oyster_sim/vrx_ws/src/vrx/visualizations/mpc_test_C01_1'
folder = '/home/emenezes/oyster_sim/vrx_ws/src/vrx/visualizations/2ThrustMPC_Test_C02_1'

isSkippy = False


# check for clipped files, use those 
if os.path.exists(f'{folder}/baskets_over_time_cropped.npy'):
    loadCropped = True
else:            
    loadCropped = False

    #

baskets_over_time,  x_flippy, y_flippy, yaw_flippy, x_path, y_path, yaw_path, back_right, back_left, front_right, front_left, contacts_left, contacts_right = loadData(folder, crop=loadCropped)
print(len(x_flippy), len(x_path), len(contacts_left), len(front_left), baskets_over_time.shape, len(back_left))


if len(front_left) == 0 and len(back_left) > 0:
    print('Using back thruster data for front thruster positions')
    print(back_left[:,0].shape)
    front_left = np.array(np.concatenate( [np.reshape(back_left[:,0], (-1, 1)), np.zeros((len(back_left), 1))], axis=1 ))
    front_right = np.array(np.concatenate( [np.reshape(back_right[:,0], (-1, 1)), np.zeros((len(back_right), 1))], axis=1 ))

    print(front_left.shape, front_right.shape, back_left.shape)





# normalize all times to start at 0
contacts_left[:, 0] -= x_flippy[0, 0]
contacts_right[:, 0] -= x_flippy[0, 0]
back_left[:, 0] -= x_flippy[0, 0]
back_right[:, 0] -= x_flippy[0, 0]
front_left[:, 0] -= x_flippy[0, 0]
front_right[:, 0] -= x_flippy[0, 0]
x_path[:, 0] -= x_flippy[0, 0]
y_path[:, 0] -= y_flippy[0, 0]
yaw_path[:, 0] -= yaw_flippy[0, 0]
x_flippy[:, 0] -= x_flippy[0, 0]
y_flippy[:, 0] -= y_flippy[0, 0]
yaw_flippy[:, 0] -= yaw_flippy[0, 0]
if isSkippy:
    yaw_flippy[:, 1] += np.pi / 2  # offset yaw for skippy

back_left[:,1] -= 1500
back_right[:,1] -= 1500
front_left[:,1] -= 1500
front_right[:,1] -= 1500

print(len(x_flippy), len(x_path), len(contacts_left), len(front_left), baskets_over_time.shape)
# print(len(contacts_left), len(front_left), baskets_over_time.shape)

bool_plot = True
#
# plot_basket_positions_over_time(baskets_over_time, x_flippy, y_flippy, yaw_flippy, x_path, y_path, yaw_path, isSkippy=isSkippy)
# plot_basket_positions_and_metrics_over_time(baskets_over_time, x_flippy, y_flippy, yaw_flippy, x_path, y_path, yaw_path, contacts_left, contacts_right, back_left, back_right, front_left, front_right)
rmse_x, rmse_y, rmse_yaw, rmse_distance = analyze_flippy_vs_path(x_flippy, y_flippy, yaw_flippy, x_path, y_path, yaw_path, plot=bool_plot)
total_thrust, avg_thrust, total_time, total_thrust_energy = analyze_thruster_outputs(front_left, front_right, back_left, back_right, plot=bool_plot)
# total_force, total_collision_energy, _, _ = analyze_contacts(contacts_left, contacts_right, plot=bool_plot)

if bool_plot:
    plt.show()

print('\n')
print('RMSE X:', rmse_x)
print('RMSE Y:', rmse_y)
print('RMSE Yaw:', rmse_yaw)
print('RMSE Distance:', rmse_distance)
print('average thrust:', avg_thrust)
print('total thrust:', np.sum(total_thrust))
print('total time', total_time)
# print('total contact force:', total_force)
# print('total contact energy:', total_collision_energy)
print('total thrust energy:', total_thrust_energy)

