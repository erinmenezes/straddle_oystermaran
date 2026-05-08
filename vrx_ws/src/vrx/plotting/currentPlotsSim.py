
#%% 
import numpy as np
import matplotlib.pyplot as plt
import scienceplots
import os 



#%% 
# pull in data from two txt files that have two columns, plot one column against the other

folder = '/Users/erinmenezes/oyster_sim/vrx_ws/'
folder = '/home/emenezes/oyster_sim/vrx_ws/src/vrx/plotting'
basketCurrent = np.loadtxt(f'{folder}/basketCurrent.txt')
flippyCurrent = np.loadtxt(f'{folder}/flippyCurrent.txt')

print(basketCurrent.shape, flippyCurrent.shape)

from scipy.optimize import curve_fit

# fit a sqrt function to the data
def sqrt_func(x, a, b):
    return a * np.sqrt(x) + b

popt_basket, _ = curve_fit(sqrt_func, basketCurrent[:,0], basketCurrent[:,1])
popt_flippy, _ = curve_fit(sqrt_func, flippyCurrent[:,0]*2, flippyCurrent[:,1])

# with plt.style.context(["science", "ieee", "no-latex"]):
#     fig, ax = plt.subplots()
#     plt.plot(basketCurrent[:,0], basketCurrent[:,1], '.', label='Single Basket', color = 'blue')
#     plt.plot(flippyCurrent[:,0]*2, flippyCurrent[:,1], '.', label='Oystermaran', color = 'red')

#     # plot the fitted curves
#     plt.plot(np.linspace(0.25, 55, 100), sqrt_func(np.linspace(0.25, 55, 100), *popt_basket), '-', label='Single Basket Fit', color = 'blue')
#     plt.plot(np.linspace(0.25, 55, 100), sqrt_func(np.linspace(0.25, 55, 100), *popt_flippy), '-', label='Oystermaran Fit', color = 'red')

#     ax.legend()
#     ax.autoscale(tight=True)
#     plt.xlabel('Constant Water Current Force (N)')
#     plt.ylabel('Water Current Speed (m/s)')
#     plt.title('Mapping from Current Force to Speed')
#     plt.grid()

#     plt.ylim([0, 0.55])
#     plt.xlim([-1, 55])

#     plt.show()

    
    # fig.savefig("currentSim.jpg", dpi=300)

    # plt.ylim([0, 0.2])
    # plt.xlim([-1, 10])

    # fig.savefig("currentSim_zoomed.jpg", dpi=300)
    # plt.close()


# plt.style.use(['science','ieee'])
 
# plt.figure(figsize=(10,10))
# plt.plot(basketCurrent[:,0], basketCurrent[:,1], '.-', label='basket current')
# plt.plot(flippyCurrent[:,0]/2, flippyCurrent[:,1], '.-', label='flippy current')
# plt.plot(t, sq, 'k--', label='sqrt curve'   )

# plt.grid()
plt.show()









#%% PLOTTING NOAA DATA 


# # pull in water current data from txt file with date time, speed, direction 

internal_folder = '/home/emenezes/oyster_sim/vrx_ws/src/vrx/plotting/'
cape = f'{internal_folder}/currentDataNOAA_cape.txt'
castle = f'{internal_folder}/currentDataNOAA_castle.txt'

capeData = np.loadtxt(cape, skiprows=1, dtype=str)
castleData = np.loadtxt(castle, skiprows=1, dtype=str)
# with open(noaaFile, 'r', encoding='utf-8') as file:
#     content = file.read()
#     print(content)

print(capeData.shape)
print(castleData.shape)

# create a datetime object from the first and second columns, and convert the third and fourth columns to floats for speed and direction
from datetime import datetime
dates_cape = [datetime.strptime(date_str, '%Y-%m-%d') for date_str in capeData[:,0]]
times_cape = [datetime.strptime(time_str, '%H:%M:%S') for time_str in capeData[:,1]]
datetimes_cape = [datetime.combine(date.date(), time.time()) for date, time in zip(dates_cape, times_cape)]
speeds_cape = capeData[:,2].astype(float)/100. # convert from cm/s to m/s
directions_cape = capeData[:,3].astype(float)

dates_castle = [datetime.strptime(date_str, '%Y-%m-%d') for date_str in castleData[:,0]]
times_castle = [datetime.strptime(time_str, '%H:%M:%S') for time_str in castleData[:,1]]
datetimes_castle = [datetime.combine(date.date(), time.time()) for date, time in zip(dates_castle, times_castle)]
speeds_castle = castleData[:,2].astype(float)/100. # convert from cm/s to m/s
directions_castle = castleData[:,3].astype(float)   


#%%




# #%% 
# from windrose import WindroseAxes
# ax = WindroseAxes.from_ax()

# max_speed = max(np.max(speeds_cape), np.max(speeds_castle))

# r_ticks = np.linspace(0, 50, num=6) #bins=np.arange(0, max_speed, max_speed//5)
# ax.grid(True, linewidth=2, zorder=0, color='black')
# ax.bar(directions_cape, speeds_cape, normed=True, opening=0.8, edgecolor="black", bins=np.linspace(0, max_speed-0.4, num=4), lw=3, zorder=1)
# # ax.set_legend(bbox_to_anchor= (0.9,1), loc='upper left')
# ax.set_rmax(max_speed)
# ax.set_rticks(r_ticks)
# ax.set_yticklabels([f"{t:.0f}%" for t in r_ticks])

# plt.savefig("windrose_cape.png", dpi=300, transparent=True)
# plt.show()


# ax = WindroseAxes.from_ax()
# r_ticks = np.linspace(0, 50, num=6) #bins=np.arange(0, max_speed, max_speed//5)
# ax.grid(True, linewidth=2, zorder=0, color='black')
# ax.bar(directions_castle, speeds_castle, normed=True, opening=0.8, edgecolor="black", bins=np.linspace(0, max_speed-0.4, num=4), lw=3, zorder=1)
# # ax.set_legend(bbox_to_anchor= (0.9,1), loc='upper left')
# ax.set_rmax(max_speed)
# ax.set_rticks(r_ticks)
# ax.set_yticklabels([f"{t:.0f}%" for t in r_ticks])

# plt.savefig("windrose_castle.png", dpi=300, transparent=True)
# plt.show()


# #%%

# max_speed = max(np.max(speeds_cape), np.max(speeds_castle))

# for place in ['cape', 'castle']:
#     if place == 'cape':
#         dirs = np.mod(directions_cape.astype(float), 360.0)
#         speeds = speeds_cape.astype(float)
#         maxSpeed = 2.5
#     else:
#         dirs = np.mod(directions_castle.astype(float), 360.0)
#         speeds = speeds_castle.astype(float)
#         maxSpeed = 0.5

#     n_theta = 20
#     n_r = 20
#     theta_edges = np.linspace(0.0, 360.0, n_theta + 1)   # degrees
#     r_edges = np.linspace(0.0, maxSpeed, n_r + 1)

#     h, theta_edges_out, r_edges_out = np.histogram2d(dirs, speeds,
#                                                     bins=[theta_edges, r_edges],
#                                                     density=True)
#     theta_edges_rad = np.deg2rad(theta_edges)

#     # Build edge grids for pcolormesh: shapes (ntheta_edges, nr_edges)
#     Theta_edges, R_edges = np.meshgrid(theta_edges_rad, r_edges, indexing='ij')

#     # 3. Setup Polar Plot
#     fig = plt.figure(figsize=(8, 8))
#     ax = fig.add_subplot(111, projection='polar')

#     # 4. Plot Density using pcolormesh (works with edge grids)
#     mesh = ax.pcolormesh(Theta_edges, R_edges, h, cmap='Blues', shading='auto')
#     cb = fig.colorbar(mesh, ax=ax)
#     cb.set_label( label='Probability Density Function', size=20)

#     # Tidy up polar axes
#     # ax.set_title("Joint PDF (direction vs speed)")
#     ax.set_rmax(np.nanmax(r_edges))
#     ax.grid(True, linewidth=1, zorder=0, color='black')
#     # ax.set_axisbelow(True)

#     ax.set_theta_zero_location("N")
#     ax.set_theta_direction(-1)  # clockwise
#     # increase size of axis ticks
#     ax.tick_params(axis='both', which='both', labelsize=18)
#     plt.tight_layout()
#     plt.savefig(f"windrose_{place}.png", dpi=300)
#     plt.show()



# #%%
# print(f'shape of datetimes: {len(datetimes_cape)}, shape of speeds: {len(speeds_cape)}, shape of directions: {len(directions_cape)}')
# with plt.style.context(["science", "ieee", 'no-latex']):

#     # plot histogram of current speeds
#     plt.figure()
#     plt.hist(speeds_cape, bins=20)
#     plt.xlabel('Current Speed (m/s)')
#     plt.ylabel('Frequency')
#     plt.suptitle('Histogram of Water Current Speeds')
#     plt.title('Data from NOAA, Cape Cod Canal, MA (02/22/2026 - 04/23/2026)', fontsize=5)
#     mean_speed = np.mean(speeds_cape)
#     plt.axvline(mean_speed, color='r', linestyle='--', label=f'Mean Speed: \n{mean_speed:.2f} m/s')
#     # label the mean speed on the plot
#     # plt.text(mean_speed + 0.01, plt.ylim()[1]*0.9, f'{mean_speed:.2f} m/s', color='r', ha='left', va='top')
#     plt.legend()
#     # plt.xlim(0, 2.8)
#     plt.grid()
#     plt.savefig("histogram_cape.png", dpi=300, transparent=True)
#     plt.show()

#     # plot histogram of current speeds
#     plt.figure()
#     plt.hist(speeds_castle, bins=20)
#     plt.xlabel('Current Speed (m/s)')
#     plt.ylabel('Frequency')
#     plt.suptitle('Histogram of Water Current Speeds')
#     plt.title('Data from NOAA, Castle Island, Boston Harbor, MA (02/22/2026 - 04/23/2026)', fontsize=5)
#     mean_speed = np.mean(speeds_castle)
#     plt.axvline(mean_speed, color='r', linestyle='--', label=f'Mean Speed: {mean_speed:.2f} m/s')
#     # label the mean speed on the plot
#     # plt.text(mean_speed + 0.01, plt.ylim()[1]*0.9, f'{mean_speed:.2f} m/s', color='r', ha='left', va='top')
#     plt.legend()
#     # plt.xlim(0, 2.8)
#     plt.grid()
#     plt.tight_layout()
#     plt.savefig("histogram_castle.png", dpi=300)
#     plt.show()

#%% TIME SERIES


with plt.style.context(["science", "ieee", 'no-latex']):

    # plot histogram of current speeds
    plt.figure()
    plt.plot(datetimes_castle[13200:], speeds_castle[13200:], '.-', color='red', markersize=1)
    plt.suptitle('Time Series of Water Current Speeds')
    plt.title('Data from NOAA, Castle Island, Boston Harbor, MA (02/22/2026 - 04/23/2026)', fontsize=5)
    # mean_speed = np.mean(speeds_castle)
    # plt.axvline(mean_speed, color='r', linestyle='--', label=f'Mean Speed: \n{mean_speed:.2f} m/s')
    # label the mean speed on the plot
    # plt.text(mean_speed + 0.01, plt.ylim()[1]*0.9, f'{mean_speed:.2f} m/s', color='r', ha='left', va='top')
    plt.legend()
    # plt.xlim(0, 2.8)
    plt.grid()
    # plt.savefig("histogram_cape.png", dpi=300, transparent=True)
    plt.show()
# %%
# get median of speeds_castle

median_speed = np.median(speeds_castle)
mean_speed = np.mean(speeds_castle)
print(f'Median Speed: {median_speed:.2f} m/s')
print(f'Mean Speed: {mean_speed:.2f} m/s')

median_speed = np.median(speeds_cape)
mean_speed = np.mean(speeds_cape)
print(f'Median Speed: {median_speed:.2f} m/s')
print(f'Mean Speed: {mean_speed:.2f} m/s')
# %%
