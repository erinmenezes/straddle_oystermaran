import numpy as np
import cv2


## EMM 3/16
# points in this file as of 3/16 are from grad room floor test


# from top left of image,
# first # is left to right pixel coord
# second # is top to bottom
# PTS_IMAGE_PLANE = [[604, 459], 
#                    [192, 449],
#                    [391, 344],
#                    [63 , 330],
#                    [249, 298],
#                    [458, 261],
#                    [265, 237],
#                    [192, 184],
#                    [376, 172]]  # from ground test in grad room


PTS_IMAGE_PLANE = [[75, 378], 
                   [393, 367],
                   [578, 366],
                   [217, 277],
                   [517, 256]] 



# in meters
# camera is at (0, 0)
# + x axis is positive in front of camera
# + y axis is left of camera
# however, points are listed as (y, x) in this array
# PTS_GROUND_PLANE = [[-0.21, 0.33],
#                     [0.17, 0.35],
#                     [-0.03, 0.51],
#                     [0.40, 0.54],
#                     [0.16, 0.63],
#                     [-0.18, 0.76],
#                     [0.18, 0.87],
#                     [0.45, 1.30],
#                     [-0.07, 1.39]] # from ground test in grad room

PTS_GROUND_PLANE = [[33, 37],
                    [-3, 37],
                    [-24, 37],
                    [24, 58],
                    [-25, 64]]


inch2meter = 0.0254


# creating homography matrix
np_pts_ground = np.array(PTS_GROUND_PLANE)
np_pts_ground = np_pts_ground * inch2meter
np_pts_ground = np.float32(np_pts_ground[:, np.newaxis, :])

np_pts_image = np.array(PTS_IMAGE_PLANE)
np_pts_image = np.float32(np_pts_image[:, np.newaxis, :])

h, err = cv2.findHomography(np_pts_image, np_pts_ground)


def transformUvToXy(u, v):
    """
    u and v are pixel coordinates.
    The top left pixel is the origin, u axis increases to right, and v axis
    increases down.

    Returns a normal non-np 1x2 matrix of xy displacement vector from the
    camera to the point on the ground plane.
    Camera points along positive x axis and y axis increases to the left of
    the camera.

    Units are in meters.
    """
    homogeneous_point = np.array([[u], [v], [1]])
    xy = np.dot(h, homogeneous_point)
    scaling_factor = 1.0 / xy[2, 0]
    homogeneous_xy = xy * scaling_factor
    x = homogeneous_xy[0, 0]
    y = homogeneous_xy[1, 0]
    return x, y



# testPoints = [[411, 471],
#               [180, 360],
#               [461, 293],
#               [184, 248],
#               [421, 213],
#               [290, 194],
#               [424, 170]]

# for i in testPoints:
#     print(transformUvToXy(i[0], i[1]))