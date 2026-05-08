
import numpy as np
import matplotlib.pyplot as plt
import os 

from posePlotting import loadData


plt.figure()
current = 0
folder = f'array_C{current}_mpc_2'
baskets_over_time, x_flippy, y_flippy, yaw_flippy, x_path, y_path, yaw_path, back_right, back_left, front_right, front_left, contacts_left, contacts_right = loadData(folder)

x_flippy_cropped = x_flippy[:15500, :]
x_flippy_cropped_time = x_flippy_cropped[-1, 0]
y_flippy_cropped = y_flippy[y_flippy[:, 0] <= x_flippy_cropped_time, :]
yaw_flippy_cropped = yaw_flippy[yaw_flippy[:, 0] <= x_flippy_cropped_time, :]
x_path_cropped = x_path[x_path[:, 0] <= x_flippy_cropped_time, :]
y_path_cropped = y_path[y_path[:, 0] <= x_flippy_cropped_time, :]
yaw_path_cropped = yaw_path[yaw_path[:, 0] <= x_flippy_cropped_time, :]
back_left_cropped = back_left[back_left[:, 0] <= x_flippy_cropped_time, :]
back_right_cropped = back_right[back_right[:, 0] <= x_flippy_cropped_time, :]
front_left_cropped = front_left[front_left[:, 0] <= x_flippy_cropped_time, :]
front_right_cropped = front_right[front_right[:, 0] <= x_flippy_cropped_time, :]
contacts_left_cropped = contacts_left[contacts_left[:, 0] <= x_flippy_cropped_time, :]
contacts_right_cropped = contacts_right[contacts_right[:, 0] <= x_flippy_cropped_time, :]
baskets_over_time_cropped = baskets_over_time[:x_flippy_cropped.shape[0], :, :, :]
plt.plot(x_flippy_cropped[:, 0], x_flippy_cropped[:, 1], '.', label='X Flippy Cropped')
plt.plot(x_flippy[:, 0], x_flippy[:, 1], label='X Flippy Original')
plt.plot(x_path[:, 0], x_path[:, 1], label='X Path Original')

plt.show()

print('Pre-crop Flippy shape:', x_flippy.shape, 'Post-crop Flippy shape:', x_flippy_cropped.shape)
print('Pre-crop Y Flippy shape:', y_flippy.shape, 'Post-crop Y Flippy shape:', y_flippy_cropped.shape)
print('Pre-crop Yaw Flippy shape:', yaw_flippy.shape, 'Post-crop Yaw Flippy shape:', yaw_flippy_cropped.shape)
print('Pre-crop Path shape:', x_path.shape, 'Post-crop Path shape:', x_path_cropped.shape)
print('Pre-crop Y Path shape:', y_path.shape, 'Post-crop Y Path shape:', y_path_cropped.shape)
print('Pre-crop Yaw Path shape:', yaw_path.shape, 'Post-crop Yaw Path shape:', yaw_path_cropped.shape)
print('Pre-crop Back Left shape:', back_left.shape, 'Post-crop Back Left shape:', back_left_cropped.shape)
print('Pre-crop Back Right shape:', back_right.shape, 'Post-crop Back Right shape:', back_right_cropped.shape)
print('Pre-crop Front Left shape:', front_left.shape, 'Post-crop Front Left shape:', front_left_cropped.shape)
print('Pre-crop Front Right shape:', front_right.shape, 'Post-crop Front Right shape:', front_right_cropped.shape)
print('Pre-crop Contacts Left shape:', contacts_left.shape, 'Post-crop Contacts Left shape:', contacts_left_cropped.shape)
print('Pre-crop Contacts Right shape:', contacts_right.shape, 'Post-crop Contacts Right shape:', contacts_right_cropped.shape)
print('Pre-crop Baskets shape:', baskets_over_time.shape, 'Post-crop Baskets shape:', baskets_over_time_cropped.shape)

np.save(f'{folder}/pose_x_cropped.npy', x_flippy_cropped)
np.save(f'{folder}/pose_y_cropped.npy', y_flippy_cropped)
np.save(f'{folder}/pose_yaw_cropped.npy', yaw_flippy_cropped)
np.save(f'{folder}/path_x_cropped.npy', x_path_cropped)
np.save(f'{folder}/path_y_cropped.npy', y_path_cropped)
np.save(f'{folder}/path_yaw_cropped.npy', yaw_path_cropped)
np.save(f'{folder}/thrust_back_left_cropped.npy', back_left_cropped)
np.save(f'{folder}/thrust_back_right_cropped.npy', back_right_cropped)
np.save(f'{folder}/thrust_front_left_cropped.npy', front_left_cropped)
np.save(f'{folder}/thrust_front_right_cropped.npy', front_right_cropped)
np.save(f'{folder}/contacts_left_cropped.npy', contacts_left_cropped)
np.save(f'{folder}/contacts_right_cropped.npy', contacts_right_cropped)
np.save(f'{folder}/baskets_over_time_cropped.npy', baskets_over_time_cropped)


