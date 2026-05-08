
#%% 

import numpy as np
import matplotlib.pyplot as plt
import os
import scienceplots

from plottingUtils import *

# folder = '/Users/erinmenezes/oyster_sim/vrx_ws/src/vrx/visualizations/mpc_test_C01_1'
folder = '/home/emenezes/oyster_sim/vrx_ws/src/vrx/visualizations/tankMPC_Test_C00_1'

isSkippy = False

# check for clipped files, use those 
if os.path.exists(f'{folder}/baskets_over_time_cropped.npy'):
    loadCropped = True
else:            
    loadCropped = False

#%% 

plottingParams = {'mpc': ["#f27045", 'MPC'],
                  'pid': ["#707fee", 'PID'],
                  'manual': ["#767676", 'Manual'],
                  'tankMPC': ["#f27045", 'MPC'],
                  'tankPID': ["#707fee", 'PID'],
                  'tankManual': ["#767676", 'Manual'],
                  '2ThrustMPC': ["#f27045", 'MPC'],
                  '2ThrustPID': ["#707fee", 'PID'],
                  '2ThrustManual': ["#767676", 'Manual']
                  }

for controller in ['2ThrustManual', '2ThrustMPC', '2ThrustPID']:
    num = 1
    if controller == '2ThrustManual':
        num = 1

    folder = f'/home/emenezes/oyster_sim/vrx_ws/src/vrx/visualizations/{controller}_Test_C00_{num}'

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



    with plt.style.context(["science", "ieee", 'no-latex']):

        plt.figure(figsize=(6, 10))
        plt.subplot(4, 1, (1,2)) # make this 1 and 2 
        # plt.subplots(3, 1, gridspec_kw={'height_ratios': [1, 1, 3]})
        plt.plot(x_flippy[1:, 0], x_flippy[1:, 1], color=plottingParams[controller][0], label=f'X Flippy, {plottingParams[controller][1]}', linewidth=2)
        plt.plot(x_path[1:, 0], x_path[1:, 1], color = 'black', linestyle='--', label=f'X Path, {plottingParams[controller][1]}', linewidth=2)
        plt.title('X Position under Zero Current for Controller: ' + plottingParams[controller][1], fontsize=12)
        # plt.xlabel('Time [sec]', fontsize=12)
        plt.ylabel('Position [m]', fontsize=12)
        plt.legend(fontsize=12)
        if isSkippy:
            plt.ylim([-1,1])
        else:
            plt.ylim([-524, -514])
        plt.grid()

        plt.subplot(4, 1, 3)
        plt.plot(y_flippy[1:, 0], y_flippy[1:, 1], color=plottingParams[controller][0], label=f'Y Flippy, {plottingParams[controller][1]}', linewidth=2)
        plt.plot(y_path[1:, 0], y_path[1:, 1], color = 'black', linestyle='--', label=f'Y Path, {plottingParams[controller][1]}', linewidth=2)
        plt.title('Y Position', fontsize=12)
        # plt.xlabel('Time [sec]', fontsize=12)
        plt.ylabel('Position [m]', fontsize=12)
        plt.legend(fontsize=12)
        if isSkippy:
            plt.ylim([-1, 1])
        else:
            plt.ylim([164, 174])
        plt.grid()
    
        plt.subplot(4, 1, 4)
        plt.plot(yaw_flippy[1:, 0], yaw_flippy[1:, 1], color=plottingParams[controller][0], label=f'Yaw Flippy, {plottingParams[controller][1]}', linewidth=2)
        plt.plot(yaw_path[1:, 0], yaw_path[1:, 1], color = 'black', linestyle='--', label=f'Yaw Path, {plottingParams[controller][1]}', linewidth=2)
        plt.title('Yaw (Heading)', fontsize=12)
        plt.xlabel('Time [sec]', fontsize=12)
        plt.ylabel('Yaw [rad]', fontsize=12)
        plt.legend(fontsize=12)
        plt.ylim([-np.pi/3, np.pi/3])
        plt.grid()

        plt.tight_layout()
        plt.savefig(f'{folder}/../../plotting/position_{controller}_C00_{num}_2T.png', dpi=300)

        plt.show()


        x_path_full = np.zeros((x_flippy.shape[0], 2))
        y_path_full = np.zeros((y_flippy.shape[0], 2))
        yaw_path_full = np.zeros((yaw_flippy.shape[0], 2))
        x_path_full[:, 0] = x_flippy[:, 0]
        y_path_full[:, 0] = y_flippy[:, 0]
        yaw_path_full[:, 0] = yaw_flippy[:, 0]
        for i in range(x_flippy.shape[0]):
            t = x_flippy[i, 0]
            idx = np.argmin(np.abs(x_path[:, 0] - t))
            x_path_full[i, 1] = x_path[idx, 1]
            y_path_full[i, 1] = y_path[idx, 1]
            yaw_path_full[i, 1] = yaw_path[idx, 1]
        x_path = x_path_full
        y_path = y_path_full
        yaw_path = yaw_path_full
        # print('Before alignment:', x_flippy.shape, x_path.shape)
        x_flippy_min_time = x_flippy[0, 0]
        x_path_min_time = x_path[0, 0]
        if x_flippy_min_time < x_path_min_time:
            x_flippy = x_flippy[x_flippy[:, 0] >= x_path_min_time]
            y_flippy = y_flippy[y_flippy[:, 0] >= x_path_min_time]
            yaw_flippy = yaw_flippy[yaw_flippy[:, 0] >= x_path_min_time]
        else:
            x_path = x_path[x_path[:, 0] >= x_flippy_min_time]
            y_path = y_path[y_path[:, 0] >= x_flippy_min_time]
            yaw_path = yaw_path[yaw_path[:, 0] >= x_flippy_min_time]

        # print('After alignment:', x_flippy.shape, x_path.shape)
        if x_flippy.shape[0] > x_path.shape[0]:
            x_flippy = x_flippy[:x_path.shape[0], :]
            y_flippy = y_flippy[:y_path.shape[0], :]
            yaw_flippy = yaw_flippy[:yaw_path.shape[0], :]
        else:
            x_path = x_path[:x_flippy.shape[0], :]
            y_path = y_path[:y_flippy.shape[0], :]
            yaw_path = yaw_path[:yaw_flippy.shape[0], :]
        # print('After trimming:', x_flippy.shape, x_path.shape)


        error_x = x_flippy[1:, 1] - x_path[1:, 1]
        error_y = y_flippy[1:, 1] - y_path[1:, 1]
        error_yaw = yaw_flippy[1:, 1] - yaw_path[1:, 1]
        rmse_x = np.sqrt(np.mean(error_x**2))
        rmse_y = np.sqrt(np.mean(error_y**2))
        rmse_yaw = np.sqrt(np.mean(error_yaw**2))

        error_distance = np.sqrt(error_x**2 + error_y**2 + error_yaw**2)

        rmse_distance = np.sqrt(np.mean(error_distance**2))
        print(f'Controller: {controller}, RMSE Distance: {rmse_distance}')

        # plt.figure(figsize=(6, 6))
        # plt.plot(x_flippy[1:, 0], error_distance, color=plottingParams[controller][0], label=plottingParams[controller][1], linewidth=2)
        # plt.title('Error under Zero Current for Controller: ' + plottingParams[controller][1], fontsize=15)
        # plt.xlabel('Time [sec]', fontsize=12)
        # plt.ylabel('Error [m]', fontsize=12)
        # plt.legend(fontsize=12)
        # plt.ylim([-0.1, 1.55])
        # plt.grid()

        # # plt.tight_layout()
        # plt.savefig(f'{folder}/../../plotting/error_{controller}_C00_{num}.png', dpi=300)

        plt.show()

# %%
