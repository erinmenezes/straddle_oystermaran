
#%% 

import numpy as np
import matplotlib.pyplot as plt
import os
import scienceplots

from plottingUtils import *

# folder = '/Users/erinmenezes/oyster_sim/vrx_ws/src/vrx/visualizations/mpc_test_C01_1'
folder = '/home/emenezes/oyster_sim/vrx_ws/src/vrx/visualizations/manual_Test_C00_1'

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

        # plt.figure(figsize=(6, 10))
        # plt.subplot(2,1,1)
        # plt.plot(contacts_left[:,0], contacts_left[:,1], color=plottingParams[controller][0], label=plottingParams[controller][1], linewidth=2)
        # plt.title('Left Hull Collision Force under Zero Current for Controller: ' + plottingParams[controller][1], fontsize=15)
        # plt.xlabel('Time [sec]', fontsize=12)
        # plt.ylabel('Collision Force [N]', fontsize=12)
        # plt.legend(fontsize=15, loc='upper right')
        # plt.grid()
        # plt.ylim([-10, 1800])

        # plt.subplot(2,1,2)
        # plt.plot(contacts_right[:,0], contacts_right[:,1], color=plottingParams[controller][0], linewidth=2)
        # plt.title('Right Hull Collision Force', fontsize=15)
        # plt.xlabel('Time [sec]', fontsize=12)
        # plt.ylabel('Collision Force [N]', fontsize=12)
        # plt.grid()
        # plt.ylim([-50, 1800])

        # plt.tight_layout()
        # plt.savefig(f'{folder}/../../plotting/collision_{controller}_C00_{num}.png', dpi=300)

        # plt.show()

        if contacts_left.shape[0] > contacts_right.shape[0]:
            contacts_right = np.pad(contacts_right, ((0, contacts_left.shape[0] - contacts_right.shape[0]), (0,0)), 'edge')
            contact_times = contacts_left[:, 0]
        else:
            contacts_left = np.pad(contacts_left, ((0, contacts_right.shape[0] - contacts_left.shape[0]), (0,0)), 'edge')
            contact_times = contacts_right[:, 0]

        # # total contact force

        contacts = contacts_left[:, 1] + contacts_right[:, 1]

        # total_collision_energy = np.trapz(contacts, x=contact_times)

        
        plt.figure(figsize=(6, 4))
        plt.plot(contact_times, contacts, color = plottingParams[controller][0], label=plottingParams[controller][1], linewidth=2)
        plt.title('Total Collision Force under Zero Current for Controller: ' + plottingParams[controller][1], fontsize=15)
        plt.xlabel('Time [sec]', fontsize=12)
        plt.ylabel('Total Collision Force [N]', fontsize=12)
        plt.legend(fontsize=15)    
        plt.grid()
        plt.ylim([-50, 2100])
        plt.tight_layout()
        plt.savefig(f'{folder}/../../plotting/total_collision_{controller}_C00_{num}_2T.png', dpi=300)
        plt.show()

# %%
