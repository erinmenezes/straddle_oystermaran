
import numpy as np
import matplotlib.pyplot as plt
import os


def normalize_angle(angle):
	"""Normalize angle to be within [-pi, pi]."""
	return (angle + np.pi) % (2 * np.pi) - np.pi


# def loadData(folder, crop=False):
#     if crop:
#         ending = '_cropped'
#     else:        
#         ending = ''

#     x_flippy = np.load(f'{folder}/pose_x{ending}.npy')
#     y_flippy = np.load(f'{folder}/pose_y{ending}.npy')
#     yaw_flippy = np.load(f'{folder}/pose_yaw{ending}.npy')

#     x_path = np.load(f'{folder}/path_x{ending}.npy')
#     y_path = np.load(f'{folder}/path_y{ending}.npy')
#     yaw_path = np.load(f'{folder}/path_yaw{ending}.npy')

#     return (x_flippy, y_flippy, yaw_flippy,
#             x_path, y_path, yaw_path) 



# foldersToCompare = [['/Users/erinmenezes/oyster_sim/vrx_ws/src/vrx/visualizations/pidSurgeTest6', 6],
#                     # ['/Users/erinmenezes/oyster_sim/vrx_ws/src/vrx/visualizations/pidSurgeTest3', 3],
#                     ['/Users/erinmenezes/oyster_sim/vrx_ws/src/vrx/visualizations/pidSurgeTest1', 1]]

# outputDict = {}
# # check for clipped files, use those 
# for folder, test_id in foldersToCompare:
#     if os.path.exists(f'{folder}/baskets_over_time_cropped.npy'):
#         loadCropped = True
#     else:            
#         loadCropped = False

#     x_flippy, y_flippy, yaw_flippy, x_path, y_path, yaw_path = loadData(folder, crop=loadCropped)

#     # normalize all times to start at 0
#     x_path[:, 0] -= x_flippy[0, 0]
#     y_path[:, 0] -= y_flippy[0, 0]
#     yaw_path[:, 0] -= yaw_flippy[0, 0]
#     x_flippy[:, 0] -= x_flippy[0, 0]
#     y_flippy[:, 0] -= y_flippy[0, 0]
#     yaw_flippy[:, 0] -= yaw_flippy[0, 0]

#     yaw_flippy[:, 1] = normalize_angle(yaw_flippy[:, 1])
#     yaw_path[:, 1] = normalize_angle(yaw_path[:, 1])

#     print(len(x_flippy), len(x_path))


#     outputDict[test_id] = (x_flippy, y_flippy, yaw_flippy, x_path, y_path, yaw_path)

# colors = ['#0285ca', '#9467bd', '#8c564b', '#e377c2', '#2ca02c', '#d62728', '#7f7f7f', '#bcbd22', '#17becf']

# plt.figure(figsize=(10, 6))
# for test_id, (x_flippy, y_flippy, yaw_flippy, x_path, y_path, yaw_path) in outputDict.items():
#     plt.plot(x_flippy[:, 0], x_flippy[:, 1], label=f'X Position', color=colors[test_id-1], linewidth=3)
#     plt.plot(x_path[:, 0], x_path[:, 1], label=f'Path X', linestyle='--', color=colors[test_id-1], linewidth=2)
# plt.title('X Position', fontsize=16)
# plt.xlabel('Time (seconds)')
# plt.ylabel('X Position')
# plt.legend()
# plt.grid()
# plt.ylim([-527, -509])

# plt.tight_layout()
# # plt.savefig(f'{folder}/pidTuning.png', dpi=300, bbox_inches='tight')
# plt.show()




folder = '/Users/erinmenezes/oyster_sim/vrx_ws/yawPID'

path_x = np.load(f'{folder}/path_x.npy')
path_y = np.load(f'{folder}/path_y.npy')
path_yaw = np.load(f'{folder}/path_yaw.npy')

pose_x = np.load(f'{folder}/pose_x.npy')
pose_y = np.load(f'{folder}/pose_y.npy')
pose_yaw = np.load(f'{folder}/pose_yaw.npy')


path_x[:, 0] -= pose_x[0, 0]
path_y[:, 0] -= pose_y[0, 0]
path_yaw[:, 0] -= pose_yaw[0, 0]
pose_x[:, 0] -= pose_x[0, 0]
pose_y[:, 0] -= pose_y[0, 0]
pose_yaw[:, 0] -= pose_yaw[0, 0]

pose_yaw[:, 1] = normalize_angle(pose_yaw[:, 1])
path_yaw[:, 1] = normalize_angle(path_yaw[:, 1])

plt.figure(figsize=(6, 6))
plt.subplot(3, 1, 1)
plt.plot(pose_x[:, 0], pose_x[:, 1], label='X Position', color='#0285ca', linewidth=3)
plt.plot(path_x[:, 0], path_x[:, 1], label='X Desired', linestyle='--', color='black')
plt.title('X Position', fontsize=16)
plt.xlabel('Time (seconds)')
plt.ylabel('X Position')
plt.legend()
plt.grid()
plt.ylim([-527, -508])

plt.subplot(3, 1, 2)
plt.plot(pose_y[:, 0], pose_y[:, 1], label='Y Position', color='#0285ca', linewidth=3)
plt.plot(path_y[:, 0], path_y[:, 1], label='Y Desired', linestyle='--', color='black')
plt.title('Y Position', fontsize=16)
plt.xlabel('Time (seconds)')
plt.ylabel('Y Position')
plt.legend()
plt.grid()
plt.ylim([165, 177])

plt.subplot(3, 1, 3)
plt.plot(pose_yaw[:, 0], pose_yaw[:, 1], label='Yaw Position', color='#0285ca', linewidth=3)
plt.plot(path_yaw[:, 0], path_yaw[:, 1], label='Yaw Desired', linestyle='--', color='black')
plt.title('Yaw Position', fontsize=16)
plt.xlabel('Time (seconds)')
plt.ylabel('Yaw Position')
plt.ylim([-np.pi, np.pi])
plt.legend()
plt.grid()

plt.legend()
plt.grid()
plt.tight_layout()
plt.savefig(f'{folder}/pose_plot.png', dpi=300, bbox_inches='tight')
plt.show()

