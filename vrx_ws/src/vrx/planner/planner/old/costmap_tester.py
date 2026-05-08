

import numpy as np
import matplotlib.pyplot as plt

def updateCostMapWBaskets(costmap, points, scale=1, printer=True):
    """Update the cost map based on current basket positions"""         
    
    # only change the cost map where values have changed
    
    for point in points:
        corners_of_basket = np.array([
            [0.425, 0.3],
            [0.425, -0.3],
            [-0.425, -0.3],
            [-0.425, 0.3]
        ]) # in local frame in meters
        corners_of_basket *= scale
        rotation_matrix = np.array([
            [np.cos(point[2]), -np.sin(point[2])],
            [np.sin(point[2]), np.cos(point[2])]
        ])
        rotated_corners = (rotation_matrix @ corners_of_basket.T).T 
        translated_corners = rotated_corners + point[:2] # in world frame in meters

        costmap_indices = np.clip(translated_corners, [0,0], [costmap.shape[0]-1, costmap.shape[1]-1])
        # mke costmap indices integers
        costmap_indices = costmap_indices.astype(int)

        costmap[costmap_indices[:,1], costmap_indices[:,0]] = 1
        # make everything between the corners occupied as well
        min_x = np.min(costmap_indices[:,0])
        max_x = np.max(costmap_indices[:,0])
        min_y = np.min(costmap_indices[:,1])
        max_y = np.max(costmap_indices[:,1])
        costmap[min_y:max_y+1, min_x:max_x+1] = 1
        
    return costmap


def plotGrid(costmap):
    plt.imshow(costmap, cmap='gray', origin='lower')
    plt.title('Cost Map')
    plt.xlabel('X')
    plt.ylabel('Y')
    plt.colorbar(label='Cost')
    plt.show()


def plot_costmap_over_time(costmaps):
    plt.ion()  # Turn on interactive mode
    fig, ax = plt.subplots()
    count = 0
    for costmap in costmaps:
        ax.clear()
        ax.imshow(costmap, cmap='gray', origin='lower')
        ax.set_title(f'Cost Map Over Time - Frame {count}')
        ax.set_xlabel('X')
        ax.set_ylabel('Y')
        plt.pause(0.1)  # Pause to create animation effect
        count += 1
    plt.ioff()  # Turn off interactive mode
    plt.show()


def loadData(folder):
    baskets_over_time = np.load(f'{folder}/baskets_over_time.npy', allow_pickle=True)

    x_flippy = np.load(f'{folder}/pose_x.npy')
    y_flippy = np.load(f'{folder}/pose_y.npy')
    yaw_flippy = np.load(f'{folder}/pose_yaw.npy')

    x_path = np.load(f'{folder}/path_x.npy')
    y_path = np.load(f'{folder}/path_y.npy')
    yaw_path = np.load(f'{folder}/path_yaw.npy')

    back_right = np.load(f'{folder}/thrust_back_right.npy')
    back_left = np.load(f'{folder}/thrust_back_left.npy')
    front_right = np.load(f'{folder}/thrust_front_right.npy')
    front_left = np.load(f'{folder}/thrust_front_left.npy')

    contacts_left = np.load(f'{folder}/contacts_left.npy', allow_pickle=True)[1:, :]
    contacts_right = np.load(f'{folder}/contacts_right.npy', allow_pickle=True)[1:, :]

    return (baskets_over_time, x_flippy, y_flippy, yaw_flippy,
            x_path, y_path, yaw_path,
            back_right, back_left, front_right, front_left,
            contacts_left, contacts_right)

if __name__ == "__main__":
    # Example cost map
    costmap_size_x = 1000
    costmap_size_y = 500
    scale = 100 # scale factor to convert meters to costmap units
    # costmap = np.zeros((costmap_size_y, costmap_size_x))
    # # Example basket positions: [x, y, yaw]

    # points = np.array([
    #     [10, 10, 0],
    #     [20, 15, np.pi/4],
    #     [30, 25, np.pi/2]
    # ]) 
    #  # scale positions to match costmap resolution
    # points[:, :2] *= scale
    # costmap = updateCostMap(costmap, points, scale=scale)
    # plotGrid(costmap)


    costmaps = []
    counter = 0
    current = 0
    trial = 1
    folder = '../../../../array_C' + str(current) + '_contacts_' + str(trial)
    baskets_over_time, x_flippy, y_flippy, yaw_flippy, x_path, y_path, yaw_path, back_right, back_left, front_right, front_left, contacts_left, contacts_right = loadData(folder)
    for t in range(baskets_over_time.shape[0]):
        costmap = np.zeros((costmap_size_y, costmap_size_x))
        points = baskets_over_time[t]
        if counter == 2:
            print('points')
            print(points, points.shape)
        points[:, :, :2] -= np.array([-520, 170]) # shift to make flippy at origin
        if counter == 2:
            print('points')
            print(points, points.shape)
        points[:, :, :2] *= scale
         # make positions relative to flippy
        points = points.reshape((-1, 3))
        if counter == 2:
            print('points')
            print(points, points.shape)

        # cost map should contain 3 levels: free (0), occupied by basket (1), or occupied by boat (2)
        costmap = updateCostMapWBaskets(costmap, points, scale=scale)
        # costmap = updateCostMapWBoat(costmap, points, scale=scale)
        # plotGrid(costmap)

        # invert points on costmap
        
        costmaps.append(costmap)
        counter += 1
    plot_costmap_over_time(costmaps)