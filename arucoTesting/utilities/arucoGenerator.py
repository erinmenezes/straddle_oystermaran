# https://www.geeksforgeeks.org/detecting-aruco-markers-with-opencv-and-python-1/ 

import cv2
import numpy as np
import matplotlib.pyplot as plt

# Define the dictionary we want to use
aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_6X6_250)

# Generate a marker
internal_folder = '/Users/erinmenezes/Desktop/'
# marker_id = 42

# generate random integesr between 1 and 99
marker_ids = np.random.randint(1, 100, size=50)
marker_ids = [3, 6, 23, 26, 40, 43, 51, 54, 60, 63, 32, 35, 13, 16]
for marker_id in marker_ids:  # Generate markers with IDs from 0 to 9
    marker_size = 200  # Size in pixels
    marker_image = cv2.aruco.generateImageMarker(aruco_dict, marker_id, marker_size)
    cv2.imwrite(f'{internal_folder}marker_{marker_id}.png', marker_image)
# plt.imshow(marker_image, cmap='gray', interpolation='nearest')
# plt.axis('off')  # Hide axes
# plt.title(f'ArUco Marker {marker_id}')
# plt.show()