

#%% 
import numpy as np
import matplotlib.pyplot as plt
# import scienceplots
import os 

from plottingUtils import *


#%% 

metrics = {}
# internalFolder = '/Users/erinmenezes/oyster_sim/vrx_ws/src/vrx/visualizations'
internalFolder = '/home/emenezes/oyster_sim/vrx_ws/src/vrx/visualizations'


loadCropped = False
for controller in ['2ThrustManual', '2ThrustMPC', '2ThrustPID']:
    for current in [0, 1, 2]:

        TotalTime = 0
        TotalThrust = 0
        TotalContact = 0
        TotalRMSE = 0

        trials = [1, 2]
        for trial in trials:
            # if controller in ['2ThrustManual'] and trial > 1:
            #     continue
            try:
                metrics[f'{controller}_C0{current}_{trial}'] = {}
                folder = f'{internalFolder}/{controller}_Test_C0{current}_{trial}'
                # check for clipped files, use those 
                if os.path.exists(f'{folder}/baskets_over_time_cropped.npy'):
                    loadCropped = True
                else:            
                    loadCropped = False
                baskets_over_time, x_flippy, y_flippy, yaw_flippy, x_path, y_path, yaw_path, back_right, back_left, front_right, front_left, contacts_left, contacts_right = loadData(folder, crop=loadCropped)

                print(
                    f'Loaded data for Controller: {controller}, Current: {current}, Trial: {trial} with {len(x_flippy)} flippy points, {len(x_path)} path points, {len(contacts_left)} left contacts, and {len(front_left)} front left thruster outputs.'
                )
            except Exception as e:
                print(f'Error loading data for Controller: {controller}, Current: {current}, Trial: {trial}: {e}')
                continue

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

            back_left[:, 1] -= 1500
            back_right[:, 1] -= 1500
            front_left[:, 1] -= 1500
            front_right[:, 1] -= 1500

            print(f'\tlen(x_o): {len(x_flippy)}, len(path): {len(x_path)}, len(contacts): {len(contacts_left)}, len(thrust): {len(front_left)}, baskets: {baskets_over_time.shape}')
            bool_plot = False

            # plot_basket_positions_over_time(baskets_over_time, x_flippy, y_flippy, yaw_flippy, x_path, y_path, yaw_path)
            # plot_basket_positions_and_metrics_over_time(baskets_over_time, x_flippy, y_flippy, yaw_flippy, x_path, y_path, yaw_path, contacts_left, contacts_right, back_left, back_right, front_left, front_right)
            rmse_x, rmse_y, rmse_yaw, rmse_distance = analyze_flippy_vs_path(x_flippy, y_flippy, yaw_flippy, x_path, y_path, yaw_path, plot=bool_plot)
            total_thrust, avg_thrust, total_time, total_thrust_energy = analyze_thruster_outputs(front_left, front_right, back_left, back_right, plot=bool_plot)
            total_force, total_collision_energy, _, _ = analyze_contacts(contacts_left, contacts_right, plot=bool_plot)

            print('\n')
            # print(f'Controller: {controller}, Current {current}, Trial {trial}')
            # print('RMSE X:', rmse_x)
            # print('RMSE Y:', rmse_y)
            # print('RMSE Yaw:', rmse_yaw)
            # print('RMSE Distance:', rmse_distance)
            # print('average thrust:', avg_thrust)
            # print('total thrust:', np.sum(total_thrust))
            # print('total time', total_time)
            # print('total contact force:', total_force)
            # print('total contact energy:', total_collision_energy)
            # print('total thrust energy:', total_thrust_energy)

            # metrics[f'{controller}_C0{current}_{trial}']['rmse_x'] = rmse_x
            # metrics[f'{controller}_C0{current}_{trial}']['rmse_y'] = rmse_y
            # metrics[f'{controller}_C0{current}_{trial}']['rmse_yaw'] = rmse_yaw
            metrics[f'{controller}_C0{current}_{trial}']['rmse_distance'] = rmse_distance
            # metrics[f'{controller}_C0{current}_{trial}']['avg_thrust'] = avg_thrust
            # metrics[f'{controller}_C0{current}_{trial}']['total_thrust'] = np.sum(total_thrust)
            metrics[f'{controller}_C0{current}_{trial}']['total_time'] = total_time
            metrics[f'{controller}_C0{current}_{trial}']['total_contact_force'] = total_force
            metrics[f'{controller}_C0{current}_{trial}']['total_contact_energy'] = total_collision_energy
            metrics[f'{controller}_C0{current}_{trial}']['total_thrust_energy'] = total_thrust_energy


            TotalTime += total_time
            TotalThrust += total_thrust_energy
            TotalContact += total_collision_energy
            TotalRMSE += rmse_distance

        # print('-----------------------------------')    
        # print(f'Average Metrics for Current {current}:')
        # print('Average RMSE Distance:', TotalRMSE/len(trials))
        # print('Average Total Time:', TotalTime/len(trials))
        # print('Average Total Thrust Energy:', TotalThrust/len(trials))
        # print('Average Total Contact Energy:', TotalContact/len(trials))
        # print('-----------------------------------\n')
# plt.show()



#%%
np.save(f'{internalFolder}/../plotting/metrics_2thrust.npy', metrics)


#%%

metrics = np.load(f'{internalFolder}/../plotting/metrics_2thrust.npy', allow_pickle=True).item()

# plot bar charts for each metric across currents and trials, but group the trials
import scienceplots

with plt.style.context(["science", "ieee", 'no-latex']):

    for metric in ['total_thrust_energy']:#, 'rmse_distance','total_contact_energy', 'total_thrust_energy']:
        # make a plot for each metric. the plot should have bars colored by current and grouped by controller (pid or mpc), a bar for every trial
        
        plt.figure(figsize=(5, 5))
        width = 0.07
        currents = [0, 1, 2]

        colores = ["#f27045", "#707fee", "#7147a4", '#4396e9','grey']
        
        params = {'2ThrustPID': ["#707fee", 0, 'PID'], '2ThrustMPC': ["#f27045", width, 'MPC'], '2ThrustManual': ['grey', -width, 'Manual']}
        x = np.arange(len(currents))
        x = np.array(x)/2
        for controller in [ '2ThrustManual', '2ThrustPID', '2ThrustMPC']:
            currents = [0, 1, 2]
            for current in currents:
                print(f'-- {controller} {current} --')
                if controller == '2ThrustPID' and current > 0:
                    continue
                elif controller == '2ThrustMPC' and current == 2:
                    values = metrics[f'{controller}_C0{current}_1'][metric]
                    print(f'{controller} {current}: {values}')
                    plt.bar(x[current] + params[controller][1], values, width, label=params[controller][2] if current == 0 else "", edgecolor = params[controller][0], hatch='///', facecolor='white') # stripes
                
                elif controller in ['2ThrustManual']:
                    values = metrics[f'{controller}_C0{current}_1'][metric]
                    print(f'{controller} {current}: {values}')
                    plt.bar(x[current] + params[controller][1], values, width, label=params[controller][2] if current == 0 else "", edgecolor = params[controller][0], hatch='///', facecolor='white') # stripes
                else:
                # print(f'{controller}_C0{current}_{trial}')
                # print(metrics[f'{controller}_C0{current}_{trial}'])
                # if len(metrics[f'{controller}_C0{current}_{trial}'].keys()) > 0:
                    # print(f'{controller} {current}:')
                    values = np.mean([metrics[f'{controller}_C0{current}_{trial}'][metric] for trial in trials])
                    std = np.std([metrics[f'{controller}_C0{current}_{trial}'][metric] for trial in trials])
                    print(f'{controller} {current}: {values} ± {std}')
                    plt.bar(x[current] + params[controller][1], values, width, label=params[controller][2] if current == 0 else "", edgecolor = params[controller][0], hatch='///', facecolor='white')
                    plt.errorbar(x[current] + params[controller][1], values, yerr=2.776*std/np.sqrt(len(trials)), fmt='none', color = 'black', capsize=5)
        plt.title(f'Comparing Total Thrust', fontsize=15)
        # add a 10^4 on y axis
        # plt.ticklabel_format(style='scientific', axis='y', scilimits=(0,0))
        # plt.gca().yaxis.get_offset_text().set_fontsize(12)
        plt.xticks(x, [0, 0.05, 0.1], fontsize=12)
        plt.yticks(fontsize=12)
        plt.xlabel('Water Current [m/s]', fontsize=12)
        plt.ylabel('Total Thrust "Energy" [Nsec]', fontsize=12)
        plt.legend(fontsize=12)
        plt.savefig(f'bar_chart_{metric}_2T.png', dpi=300)
        plt.show()


# %%











