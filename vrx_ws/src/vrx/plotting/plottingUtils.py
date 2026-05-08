
import numpy as np
import matplotlib.pyplot as plt
import os 

def plot_basket_positions_fixed_screenshots(
    baskets_over_time,
    x_flippy,
    y_flippy,
    yaw_flippy,
    x_path,
    y_path,
    yaw_path,
    width_px=1280,
    height_px=720,
    dpi=600,
    margin=1.0,
    save_frames_dir=None,
    save_each_frame=False,
    pause=0.01,
):
    """Plot baskets with a fixed figure size and fixed axis limits so
    screenshots are identical between runs.

    This function creates matplotlib artists once and updates them each
    frame (faster and stable). If save_frames_dir is provided and
    save_each_frame=True, each frame is written to that directory using
    exact pixel dimensions determined by (width_px, height_px) and dpi.
    """
    import os
    from matplotlib.patches import Polygon

    plt.ion()
    fig, ax = plt.subplots()

    # Set exact pixel-based figure size
    fig.set_size_inches(width_px / dpi, height_px / dpi)
    fig.set_dpi(dpi)

    rows = int(baskets_over_time.shape[1])
    cols = int(baskets_over_time.shape[2])

    # Precompute global bounds over all frames
    all_x = []
    all_y = []
    for t in range(baskets_over_time.shape[0]):
        for r in range(rows):
            for c in range(cols):
                b = baskets_over_time[t, r, c]
                all_x.append(float(b[0]))
                all_y.append(float(b[1]))

    if all_x and all_y:
        x_min, x_max = min(all_x) - margin - 2, max(all_x) + margin
        y_min, y_max = min(all_y) - margin + 0.5, max(all_y) + margin - 0.5
    # else:
    #     x_min, x_max = -10, 10
    #     y_min, y_max = -10, 10

    ax.set_xlim(x_min, x_max)
    ax.set_ylim(y_min, y_max)
    ax.set_aspect('equal', adjustable='box')
    # ax.grid(True)
    ax.set_facecolor('#0285CA26')

    # Helper to compute rectangle corners given center (x,y) and yaw
    def _rect_corners(center_x, center_y, yaw, length, width):
        cos_y = np.cos(yaw)
        sin_y = np.sin(yaw)
        corners = np.array([
            [-length / 2, -width / 2],
            [-length / 2, width / 2],
            [length / 2, width / 2],
            [length / 2, -width / 2],
        ])
        R = np.array([[cos_y, -sin_y], [sin_y, cos_y]])
        rotated = corners @ R.T
        translated = rotated + np.array([center_x, center_y])
        return translated

    # Create polygon artists for baskets
    basket_polys = []
    basket_length = 0.85
    basket_width = 0.55
    for r in range(rows):
        row_polys = []
        for c in range(cols):
            # start with a degenerate polygon; we'll set correct coords below
            poly = Polygon([[0, 0], [0, 0], [0, 0]], closed=True,
                           facecolor="#CCCCCCFF", edgecolor='k')
            ax.add_patch(poly)
            row_polys.append(poly)
        basket_polys.append(row_polys)

    # Flippy hull polygons (left and right hulls)
    flippy_left = Polygon([[0, 0]], closed=True, facecolor='#FCEA7EFF', edgecolor='k')
    flippy_right = Polygon([[0, 0]], closed=True, facecolor='#FCEA7EFF', edgecolor='k')
    ax.add_patch(flippy_left)
    ax.add_patch(flippy_right)

    # Path current marker and final point
    path_marker, = ax.plot([], [], 'o', color='#9900FF')
    path_final_marker, = ax.plot([], [], 'o', color='#6AA84F')

    # Flippy center marker
    flippy_marker, = ax.plot([], [], 'ko')

    # Prepare save directory
    if save_frames_dir:
        os.makedirs(save_frames_dir, exist_ok=True)

    nframes = baskets_over_time.shape[0]
    for t in range(nframes):
        # Update basket polygons
        for r in range(rows):
            for c in range(cols):
                basket = baskets_over_time[t, r, c]
                corners = _rect_corners(basket[0], basket[1], basket[2],
                                        basket_length, basket_width)
                basket_polys[r][c].set_xy(corners)

        # Update path markers (use same indexing logic as original)
        idx = int(min((t * 27.75), x_path.shape[0] - 1))
        path_marker.set_data([x_path[idx, 1]], [y_path[idx, 1]])
        path_final_marker.set_data([x_path[-1, 1]], [y_path[-1, 1]])

        # Update flippy marker and hulls
        idx_f = int(min((t * 27.75), x_flippy.shape[0] - 1))
        fx = x_flippy[idx_f, 1]
        fy = y_flippy[idx_f, 1]
        fyaw = yaw_flippy[idx_f, 1]
        flippy_marker.set_data([fx], [fy])

        # left/right hull corners (offsets as in original)
        flippy_length = 2
        flippy_width = 0.25
        offset = 0.4572
        left_corners = np.array([
            [-flippy_length / 2, -flippy_width / 2],
            [-flippy_length / 2, flippy_width / 2],
            [flippy_length / 2, flippy_width / 2],
            [flippy_length / 2 + 0.1, 0],
            [flippy_length / 2, -flippy_width / 2],
        ]) - np.array([0, offset])
        right_corners = left_corners + np.array([0, 2 * offset])
        Rf = np.array([[np.cos(fyaw), -np.sin(fyaw)], [np.sin(fyaw), np.cos(fyaw)]])
        rotated_left = left_corners @ Rf.T
        rotated_right = right_corners @ Rf.T
        translated_left = rotated_left + np.array([fx, fy])
        translated_right = rotated_right + np.array([fx, fy])
        flippy_left.set_xy(translated_left)
        flippy_right.set_xy(translated_right)

        ax.set_title(f'Basket Positions, {t}')

        fig.canvas.draw()

        if save_frames_dir and save_each_frame and t % 5 == 0 and t < 100:
            fname = os.path.join(save_frames_dir, f'frame_{t:04d}.png')
            # Exact pixel output: bbox_inches=None to avoid tight cropping
            fig.savefig(fname, dpi=dpi, bbox_inches=None)

        plt.pause(pause)

    plt.ioff()
    plt.show()


def plot_basket_positions_over_time(baskets_over_time, x_flippy, y_flippy, yaw_flippy, x_path, y_path, yaw_path, isSkippy=False):
    plt.ion()                            # interactive mode on
    fig, ax = plt.subplots(figsize=(8, 6))
    ax.set_aspect('equal') # 
    ax.grid(True)
    # Optional: precompute reasonable plot limits from data
    all_x = []
    all_y = []
    for t in range(baskets_over_time.shape[0]):
        for r in range(baskets_over_time.shape[1]):
            for c in range(baskets_over_time.shape[2]):
                b = baskets_over_time[t, r, c]
                all_x.append(b[0])
                if isSkippy:
                    all_y.append(b[1] + 0.075)  # offset to center of basket
                else:
                    all_y.append(b[1] + 0.3)  # offset to center of basket
    if all_x and all_y:
        margin = 1.0
        ax.set_xlim(min(all_x) - margin, max(all_x) + margin)
        ax.set_ylim(min(all_y) - margin, max(all_y) + margin)

    # draw and update the same figure
    for t in range(baskets_over_time.shape[0]):
        ax.cla()                        # clear axes but keep same figure
        # ax.set_aspect('equal', adjustable='box')
        # ax.grid(True)
        # color the background light blue to represent water
        ax.set_facecolor('#0285CA26')  # light blue color
        for row in range(baskets_over_time.shape[1]):
            for col in range(baskets_over_time.shape[2]):
                basket = baskets_over_time[t, row, col]

                plt.plot(basket[0], basket[1], 'o', color='#CC0000')  # orange dot for basket center
                if isSkippy:
                    basket_length = 0.21
                    basket_width = 0.15
                else:
                    basket_length = 0.85  # meters
                    basket_width = 0.6  # meters
                cos_yaw = np.cos(basket[2])
                sin_yaw = np.sin(basket[2])
                # Calculate rectangle corners
                corners = np.array([
                    [-basket_length/2, -basket_width/2],
                    [-basket_length/2, basket_width/2],
                    [basket_length/2, basket_width/2],
                    [basket_length/2, -basket_width/2],
                    [-basket_length/2, -basket_width/2]  # Close the rectangle
                ])
                # Rotate and translate corners
                rotation_matrix = np.array([[cos_yaw, -sin_yaw],
                                            [sin_yaw, cos_yaw]])
                rotated_corners = corners @ rotation_matrix.T
                translated_corners = rotated_corners + basket[0:2]
                # create a shape and plot gray boxes
                ax.fill(translated_corners[:, 0], translated_corners[:, 1], color="#CCCCCCFF")
                ax.plot(translated_corners[:, 0], translated_corners[:, 1], 'k-')	
                # ax.plot([x, x_end], [y, y_end], 'r-')  # red line for orientation

        # plot the path as an arrowed line
        # ax.plot(x_path[int(t*27.75), 1], y_path[int(t*27.75), 1], 'o', color='#9900FF')  # dashed black line for path,
                # x_path[int(t*27.75)+1, 1] - x_path[int(t*27.75), 1],
                # y_path[int(t*27.75)+1, 1] - y_path[int(t*27.75), 1],
                # head_width=0.1, head_length=0.1, fc='green', ec='green', length_includes_head=True)

        # ax.plot(x_path[-1, 1], y_path[-1, 1], 'o', color='#6AA84F')  # green dot for final path position
            
        if t*27.75 < x_flippy.shape[0]:  # check index bounds
            ax.plot(x_flippy[int(t*27.75), 1], y_flippy[int(t*27.75), 1], 'ko')
        # plot two yellow rectangles for Flippy - catamaran shape
            flippy_length = 2  # meters
            flippy_width = 0.2  # meters
            cos_yaw_f = np.cos(yaw_flippy[int(t*27.75), 1] - np.pi/2)
            sin_yaw_f = np.sin(yaw_flippy[int(t*27.75), 1] - np.pi/2)
            # flippy_left_hull_corners = np.array([
            #     [-flippy_length/2, -flippy_width/2],
            #     [-flippy_length/2, flippy_width/2],
            #     [flippy_length/2, flippy_width/2],
            #     [flippy_length/2 + 0.1, 0],  # slight extension at front
            #     [flippy_length/2, -flippy_width/2], 
            #     [-flippy_length/2, -flippy_width/2]  # Close the rectangle
            # ]) - np.array([0, 0.4572])  # offset by 1 meter in Y

            left_hull_form = np.array([[0.1, 1], [0.15, 0.4], [0.15, -0.7], [0.1, -0.9], [0, -1], [-0.1, -0.9], [-0.17, -0.4], [-0.17, 0.4], [-0.1, 0.75], [0.1, 1]]) # left side 
            right_hull_form = np.array([[-left_hull_form[i][0], left_hull_form[i][1]] for i in range(len(left_hull_form))]) # right side (mirror of left)
            if isSkippy:
                left_hull_form = left_hull_form * 0.25
                right_hull_form = right_hull_form * 0.25
            shifter = 0.4572
            if isSkippy:
                shifter = shifter/4
            flippy_left_hull_corners= left_hull_form + np.array([-shifter, 0])
            flippy_right_hull_corners= right_hull_form + np.array([shifter, 0])

            # flippy_right_hull_corners = flippy_left_hull_corners + np.array([0, 2*0.4572])  # offset by 1 meter in Y  
            rotation_matrix_f = np.array([[cos_yaw_f, -sin_yaw_f],
                                        [sin_yaw_f, cos_yaw_f]])
            rotated_left_hull_corners_f = flippy_left_hull_corners @ rotation_matrix_f.T
            rotated_right_hull_corners_f = flippy_right_hull_corners @ rotation_matrix_f.T
            translated_right_hull_corners_f = rotated_right_hull_corners_f + np.array([x_flippy[int(t*27.75), 1], y_flippy[int(t*27.75), 1]])
            
            translated_left_hull_corners_f = rotated_left_hull_corners_f + np.array([x_flippy[int(t*27.75), 1], y_flippy[int(t*27.75), 1]])
            ax.fill(translated_left_hull_corners_f[:, 0], translated_left_hull_corners_f[:, 1], color='#FCEA7EFF')
            ax.plot(translated_left_hull_corners_f[:, 0], translated_left_hull_corners_f[:, 1], 'k-')	    
            ax.fill(translated_right_hull_corners_f[:, 0], translated_right_hull_corners_f[:, 1], color='#FCEA7EFF')
            ax.plot(translated_right_hull_corners_f[:, 0], translated_right_hull_corners_f[:, 1], 'k-')
            
            # Flippy path in blue
            ax.set_title(f'Basket Positions, {t}')
            ax.set_xlabel('X Position (meters)')
            ax.set_ylabel('Y Position (meters)')
            fig.canvas.draw()
            plt.pause(0.01)                  # small pause to update the GUI

    plt.ioff()
    plt.show()


def plot_basket_positions_and_metrics_over_time(baskets_over_time, x_flippy, y_flippy, yaw_flippy, x_path, y_path, yaw_path, contacts_left, contacts_right, back_left, back_right, front_left, front_right):

    # crop contacts to same time as baskets
    _, _, c_times, cs = analyze_contacts(contacts_left, contacts_right, plot=False)

    plt.ion() # interactive mode on
    fig, axs = plt.subplots(3, 1, figsize=(12, 12)) # three subplots, one for baskets, one for contacts over time and one fro thrust over time with four lines for each thruster
    #make axs[0] bigger than 1 and 2
    # gs = axs[0].get_gridspec()
    # for ax in axs:
    #     ax.remove()
    # ax0 = fig.add_subplot(gs[0, 0])
    # ax1 = fig.add_subplot(gs[1, 0])
    # ax2 = fig.add_subplot(gs[2, 0])

    ax = axs[0]
    ax.set_aspect('equal') # 
    ax.grid(True)
    # Optional: precompute reasonable plot limits from data
    all_x = []
    all_y = []
    for t in range(baskets_over_time.shape[0]):
        for r in range(baskets_over_time.shape[1]):
            for c in range(baskets_over_time.shape[2]):
                b = baskets_over_time[t, r, c]
                all_x.append(b[0])
                all_y.append(b[1] + 0.3)  # offset to center of basket
    if all_x and all_y:
        margin = 1.0
        ax.set_xlim(min(all_x) - margin, max(all_x) + margin)
        ax.set_ylim(min(all_y) - margin, max(all_y) + margin)

    # draw and update the same figure
    for t in range(baskets_over_time.shape[0]):
        ax.cla()                        # clear axes but keep same figure
        # ax.set_aspect('equal', adjustable='box')
        # ax.grid(True)
        # color the background light blue to represent water
        ax.set_facecolor('#0285CA26')  # light blue color
        for row in range(baskets_over_time.shape[1]):
            for col in range(baskets_over_time.shape[2]):
                basket = baskets_over_time[t, row, col]

                plt.plot(basket[0], basket[1], 'o', color='#CC0000')  # orange dot for basket center
                basket_length = 0.85  # meters
                basket_width = 0.6  # meters
                cos_yaw = np.cos(basket[2])
                sin_yaw = np.sin(basket[2])
                # Calculate rectangle corners
                corners = np.array([
                    [-basket_length/2, -basket_width/2],
                    [-basket_length/2, basket_width/2],
                    [basket_length/2, basket_width/2],
                    [basket_length/2, -basket_width/2],
                    [-basket_length/2, -basket_width/2]  # Close the rectangle
                ])
                # Rotate and translate corners
                rotation_matrix = np.array([[cos_yaw, -sin_yaw],
                                            [sin_yaw, cos_yaw]])
                rotated_corners = corners @ rotation_matrix.T
                translated_corners = rotated_corners + basket[0:2]
                # create a shape and plot gray boxes
                ax.fill(translated_corners[:, 0], translated_corners[:, 1], color="#CCCCCCFF")
                ax.plot(translated_corners[:, 0], translated_corners[:, 1], 'k-')	
                # ax.plot([x, x_end], [y, y_end], 'r-')  # red line for orientation

        # plot the path as an arrowed line
        # ax.plot(x_path[int(t*27.75), 1], y_path[int(t*27.75), 1], 'o', color='#9900FF')  # dashed black line for path,
                # x_path[int(t*27.75)+1, 1] - x_path[int(t*27.75), 1],
                # y_path[int(t*27.75)+1, 1] - y_path[int(t*27.75), 1],
                # head_width=0.1, head_length=0.1, fc='green', ec='green', length_includes_head=True)

        ax.plot(x_path[-1, 1], y_path[-1, 1], 'o', color='#6AA84F')  # green dot for final path position
            
        ax.plot(x_flippy[int(t*27.75), 1], y_flippy[int(t*27.75), 1], 'ko')
        # plot two yellow rectangles for Flippy - catamaran shape
        flippy_length = 2  # meters
        flippy_width = 0.2  # meters
        cos_yaw_f = np.cos(yaw_flippy[int(t*27.75), 1])
        sin_yaw_f = np.sin(yaw_flippy[int(t*27.75), 1])
        flippy_left_hull_corners = np.array([
            [-flippy_length/2, -flippy_width/2],
            [-flippy_length/2, flippy_width/2],
            [flippy_length/2, flippy_width/2],
            [flippy_length/2 + 0.1, 0],  # slight extension at front
            [flippy_length/2, -flippy_width/2], 
            [-flippy_length/2, -flippy_width/2]  # Close the rectangle
        ]) - np.array([0, 0.4572])  # offset by 1 meter in Y
        flippy_right_hull_corners = flippy_left_hull_corners + np.array([0, 2*0.4572])  # offset by 1 meter in Y  
        rotation_matrix_f = np.array([[cos_yaw_f, -sin_yaw_f],
                                    [sin_yaw_f, cos_yaw_f]])
        rotated_left_hull_corners_f = flippy_left_hull_corners @ rotation_matrix_f.T
        rotated_right_hull_corners_f = flippy_right_hull_corners @ rotation_matrix_f.T
        translated_right_hull_corners_f = rotated_right_hull_corners_f + np.array([x_flippy[int(t*27.75), 1], y_flippy[int(t*27.75), 1]])
        
        translated_left_hull_corners_f = rotated_left_hull_corners_f + np.array([x_flippy[int(t*27.75), 1], y_flippy[int(t*27.75), 1]])
        ax.fill(translated_left_hull_corners_f[:, 0], translated_left_hull_corners_f[:, 1], color='#FCEA7EFF')
        ax.plot(translated_left_hull_corners_f[:, 0], translated_left_hull_corners_f[:, 1], 'k-')	    
        ax.fill(translated_right_hull_corners_f[:, 0], translated_right_hull_corners_f[:, 1], color='#FCEA7EFF')
        ax.plot(translated_right_hull_corners_f[:, 0], translated_right_hull_corners_f[:, 1], 'k-')
        
        # Flippy path in blue
        ax.set_title(f'Basket Positions, {t}')
        ax.set_xlabel('X Position (meters)')
        ax.set_ylabel('Y Position (meters)')
        fig.canvas.draw()

        diff = x_flippy.shape[0] - len(cs)
        # padd the contact energy with zeros at the front if it's shorter than baskets_over_time
        zero_pad = np.zeros([abs(diff)])
        print(zero_pad.shape, cs.shape)
        cs_padded = np.concatenate((zero_pad, cs))
        print(cs_padded.shape)

        axs[1].cla()
        axs[1].plot(cs_padded[:int(t*27.75)], label='Contact Energy', color='red') 
        axs[1].set_title('Contact Energy Over Time')
        axs[1].set_xlabel('Time (seconds)')
        axs[1].set_ylabel('Contact Energy')
        axs[1].legend()
        axs[1].grid()

        axs[2].cla()
        axs[2].plot(front_left[:int(t*27.75), 1], label='Front Left', color='blue')
        axs[2].plot(front_right[:int(t*27.75), 1], label='Front Right', color='cyan')
        axs[2].plot(back_left[:int(t*27.75), 1], label='Back Left', color='magenta')
        axs[2].plot(back_right[:int(t*27.75), 1], label='Back Right', color='orange')
        axs[2].set_title('Thrust Over Time')
        axs[2].set_xlabel('Time (seconds)')
        axs[2].set_ylabel('Thrust (Newtons)')
        axs[2].legend()
        axs[2].grid()

        plt.pause(0.01)                  # small pause to update the GUI

    plt.ioff()
    plt.show()

def analyze_flippy_vs_path(x_flippy, y_flippy, yaw_flippy, x_path, y_path, yaw_path, plot=True):
    if plot:
        plt.figure()
        plt.subplot(3, 1, 1)
        plt.plot(x_flippy[1:, 0], x_flippy[1:, 1], label='X Flippy')
        plt.plot(x_path[1:, 0], x_path[1:, 1], label='X Path')
        plt.title('X Position Over Time')
        plt.xlabel('Time (seconds)')
        plt.ylabel('Position (meters)')
        plt.legend()
        plt.grid()
        plt.subplot(3, 1, 2)
        plt.plot(y_flippy[1:, 0], y_flippy[1:, 1], label='Y Flippy')
        plt.plot(y_path[1:, 0], y_path[1:, 1], label='Y Path')
        plt.title('Y Position Over Time')
        plt.xlabel('Time (seconds)')
        plt.ylabel('Position (meters)')
        plt.legend()
        plt.grid()
        plt.subplot(3, 1, 3)
        plt.plot(yaw_flippy[1:, 0], yaw_flippy[1:, 1], label='Yaw Flippy')
        plt.plot(yaw_path[1:, 0], yaw_path[1:, 1], label='Yaw Path')
        plt.title('Yaw Over Time')
        plt.xlabel('Time (seconds)')
        plt.ylabel('Yaw (radians)')
        plt.legend()
        plt.grid()
        # plt.show()

    # print('Before alignment:', x_flippy.shape, x_path.shape)
    # print(x_flippy[0, 0], x_path[0, 0], x_flippy[-1, 0], x_path[-1, 0])
    # align flippy and path with time
    # print(x_flippy[0, 0], x_path[0, 0], x_flippy[-1, 0], x_path[-1, 0])
    # print('Before alignment:', x_flippy.shape, x_path.shape )
    # fill in x_path and y_path with same value for time if they are missing time values (e.g. if path is at 10Hz and flippy is at 30Hz)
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
    # x_flippy = x_flippy[np.isin(x_flippy[:, 0], x_path[:, 0])]
    # y_flippy = y_flippy[np.isin(y_flippy[:, 0], y_path[:, 0])]
    # yaw_flippy = yaw_flippy[np.isin(yaw_flippy[:, 0], yaw_path[:, 0])]
    # x_path = x_path[np.isin(x_path[:, 0], x_flippy[:, 0])]
    # y_path = y_path[np.isin(y_path[:, 0], y_flippy[:, 0])]
    # yaw_path = yaw_path[np.isin(yaw_path[:, 0], yaw_flippy[:, 0])]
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

    # print(x_flippy.shape, x_path.shape)
    # print(x_flippy[0, 0], x_path[0, 0], x_flippy[-1, 0], x_path[-1, 0])

    error_x = x_flippy[1:, 1] - x_path[1:, 1]
    error_y = y_flippy[1:, 1] - y_path[1:, 1]
    error_yaw = yaw_flippy[1:, 1] - yaw_path[1:, 1]
    rmse_x = np.sqrt(np.mean(error_x**2))
    rmse_y = np.sqrt(np.mean(error_y**2))
    rmse_yaw = np.sqrt(np.mean(error_yaw**2))

    error_distance = np.sqrt(error_x**2 + error_y**2 + error_yaw**2)
    rmse_distance = np.sqrt(np.mean(error_distance**2))

    return rmse_x, rmse_y, rmse_yaw, rmse_distance

def analyze_thruster_outputs(front_left, front_right, back_left, back_right, plot=True):
    if plot:
        plt.figure()
        plt.subplot(2,2,1)
        plt.plot(front_left[:,0], front_left[:,1], label='Front Left Thruster')
        plt.title('Front Left Thruster Output Over Time')
        plt.xlabel('Time (seconds)')
        plt.ylabel('Thrust Output')
        plt.legend()
        plt.grid()
        plt.subplot(2,2,2)
        plt.plot(front_right[:,0], front_right[:,1], label='Front Right Thruster')
        plt.title('Front Right Thruster Output Over Time')
        plt.xlabel('Time (seconds)')
        plt.ylabel('Thrust Output')	
        plt.legend()
        plt.grid()
        plt.subplot(2,2,3)
        plt.plot(back_left[:,0], back_left[:,1], label='Back Left Thruster')
        plt.title('Back Left Thruster Output Over Time')
        plt.xlabel('Time (seconds)')
        plt.ylabel('Thrust Output')
        plt.legend()
        plt.grid()
        plt.subplot(2,2,4)
        plt.plot(back_right[:,0], back_right[:,1], label='Back Right Thruster')
        plt.title('Back Right Thruster Output Over Time')
        plt.xlabel('Time (seconds)')
        plt.ylabel('Thrust Output')
        plt.legend()
        plt.grid()
        # plt.show()
    
    # total thrust over time
    # print('before trimming', front_left.shape, front_right.shape, back_left.shape, back_right.shape)
    min_thruster = np.argmin([front_left.shape[0], front_right.shape[0], back_left.shape[0], back_right.shape[0]])
    if min_thruster == 0:
        front_right = front_right[:front_left.shape[0], :]
        back_left = back_left[:front_left.shape[0], :]
        back_right = back_right[:front_left.shape[0], :]
    elif min_thruster == 1:
        front_left = front_left[:front_right.shape[0], :]
        back_left = back_left[:front_right.shape[0], :]
        back_right = back_right[:front_right.shape[0], :]
    elif min_thruster == 2:
        front_left = front_left[:back_left.shape[0], :]
        front_right = front_right[:back_left.shape[0], :]
        back_right = back_right[:back_left.shape[0], :]
    else:
        front_left = front_left[:back_right.shape[0], :]
        front_right = front_right[:back_right.shape[0], :]
        back_left = back_left[:back_right.shape[0], :]
    # print('after trimming:', front_left.shape, front_right.shape, back_left.shape, back_right.shape)
    # print('initial time', front_left[0, 0], front_right[0, 0], back_left[0, 0], back_right[0, 0])
    # print('end time', front_left[-1, 0], front_right[-1, 0], back_left[-1, 0], back_right[-1, 0])
    total_thrust = np.abs(front_left[:,1]) + np.abs(front_right[:,1]) + np.abs(back_left[:,1]) + np.abs(back_right[:,1]) 
    total_time = front_left[-1,0]
    avg_thrust = np.mean(total_thrust) 

    total_thrust_energy = np.trapz(total_thrust, x=front_left[:,0])


    return total_thrust, avg_thrust, total_time, total_thrust_energy

def analyze_contacts(contacts_left, contacts_right, plot=True):

    # if plot:
    #     plt.figure()
    #     plt.subplot(2,1,1)
    #     plt.plot(contacts_left[:,0], contacts_left[:,1], label='Left Contact Force')
    #     plt.title('Left Contact Force Over Time')
    #     plt.xlabel('Time (arbitrary units)')
    #     plt.ylabel('Contact Force (N)')
    #     plt.legend()
    #     plt.grid()
    #     plt.subplot(2,1,2)
    #     plt.plot(contacts_right[:,0], contacts_right[:,1], label='Right Contact Force')
    #     plt.title('Right Contact Force Over Time')
    #     plt.xlabel('Time (arbitrary units)')
    #     plt.ylabel('Contact Force (N)')
    #     plt.legend()
    #     plt.grid()

    #     plt.show()

    # pad the shorter array with its last value to match lengths
    if contacts_left.shape[0] > contacts_right.shape[0]:
        contacts_right = np.pad(contacts_right, ((0, contacts_left.shape[0] - contacts_right.shape[0]), (0,0)), 'edge')
        contact_times = contacts_left[:, 0]
    else:
        contacts_left = np.pad(contacts_left, ((0, contacts_right.shape[0] - contacts_left.shape[0]), (0,0)), 'edge')
        contact_times = contacts_right[:, 0]

    # # total contact force

    contacts = contacts_left[:, 1] + contacts_right[:, 1]

    total_collision_energy = np.trapz(contacts, x=contact_times)

    # total_collision_energy = 0
    # for i in range(contacts.shape[0]):
    #     if i == 0:
    #         continue
    #     dt = contact_times[i] - contact_times[i-1]
    #     # print(dt)
    #     total_collision_energy += dt * contact_times[i] + 0.5 * dt * (contacts[i] - contacts[i-1]) # trapezoidal rule
        # total_collision_energy += 0.5 * contacts[i]**2 * dt**2 / 8.6  # approximate collision energy as proportional to force squared
    total_force = np.sum(contacts)


    if plot:
        plt.figure()
        plt.plot(contact_times, contacts, label='Total Contact Force')
        plt.title('Total Contact Force Over Time')
        plt.xlabel('Time (arbitrary units)')
        plt.ylabel('Contact Force (N)')
        plt.legend()
        plt.grid()

        # plt.show()

    return total_force, total_collision_energy, contact_times, contacts 


# def createPath(baskets_over_time, x_flippy, y_flippy, yaw_flippy):
#     baskets_of_interest = baskets_over_time[:, :, 1, :]
#     print(baskets_of_interest.shape)

#     basketsTravelled = 0
#     path = []
#     for t in range(len(x_flippy)):
#         if (27.5 * t) < baskets_over_time.shape[0]:
#             tb = int(27.5 * t)
#         else:
#             tb = baskets_over_time.shape[0] - 1

#         flippy_pose = (x_flippy[t], y_flippy[t], yaw_flippy[t])

#         for row in baskets_over_time[tb]:
#             basket_pose = baskets_over_time[t][row][1]
#             while np.linalg.norm(np.array(flippy_pose[:2]) - np.array(basket_pose[:2])) < 0.1:  # adjust threshold as needed
#                 basketsTravelled += 1

#     return basketsTravelled

def loadData(folder, crop=False):
    if crop:
        ending = '_cropped'
    else:        
        ending = ''

    baskets_over_time = np.load(f'{folder}/baskets_over_time{ending}.npy', allow_pickle=True)
 
    x_flippy = np.load(f'{folder}/pose_x{ending}.npy')
    y_flippy = np.load(f'{folder}/pose_y{ending}.npy')
    yaw_flippy = np.load(f'{folder}/pose_yaw{ending}.npy')
    x_path = np.load(f'{folder}/path_x{ending}.npy')
    y_path = np.load(f'{folder}/path_y{ending}.npy')
    yaw_path = np.load(f'{folder}/path_yaw{ending}.npy')

    back_right = np.load(f'{folder}/thrust_back_right{ending}.npy')
    back_left = np.load(f'{folder}/thrust_back_left{ending}.npy')
    front_right = np.load(f'{folder}/thrust_front_right{ending}.npy')
    front_left = np.load(f'{folder}/thrust_front_left{ending}.npy')

    contacts_left = np.load(f'{folder}/contacts_left{ending}.npy', allow_pickle=True)[1:, :]
    contacts_right = np.load(f'{folder}/contacts_right{ending}.npy', allow_pickle=True)[1:, :]

    return (baskets_over_time, x_flippy, y_flippy, yaw_flippy,
           x_path, y_path, yaw_path,
            back_right, back_left, front_right, front_left,
            contacts_left, contacts_right)
