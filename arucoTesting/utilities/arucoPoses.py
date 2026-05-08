




# EMM 3/17/25
# from https://automaticaddison.com/how-to-perform-pose-estimation-using-an-aruco-marker/ 




#!/usr/bin/env python

from __future__ import print_function # Python 2/3 compatibility
import cv2 # Import the OpenCV library
import numpy as np # Import Numpy library
from scipy.spatial.transform import Rotation as R
import math # Math library
import os

 

def euler_from_quaternion(x, y, z, w):
  """
  Convert a quaternion into euler angles (roll, pitch, yaw)
  roll is rotation around x in radians (counterclockwise)
  pitch is rotation around y in radians (counterclockwise)
  yaw is rotation around z in radians (counterclockwise)
  """
  t0 = +2.0 * (w * x + y * z)
  t1 = +1.0 - 2.0 * (x * x + y * y)
  roll_x = math.atan2(t0, t1)
      
  t2 = +2.0 * (w * y - z * x)
  t2 = +1.0 if t2 > +1.0 else t2
  t2 = -1.0 if t2 < -1.0 else t2
  pitch_y = math.asin(t2)
      
  t3 = +2.0 * (w * z + x * y)
  t4 = +1.0 - 2.0 * (y * y + z * z)
  yaw_z = math.atan2(t3, t4)
      
  return roll_x, pitch_y, yaw_z # in radians


def getPoses(corners, aruco_marker_side_length, mtx, dst):

    # Get the rotation and translation vectors
    rvecs, tvecs, obj_points = cv2.aruco.estimatePoseSingleMarkers(
            corners,
            aruco_marker_side_length,
            mtx,
            dst)
        
    # Print the pose for the ArUco marker
    # The pose of the marker is with respect to the camera lens frame.
    # Imagine you are looking through the camera viewfinder, 
    # the camera lens frame's:
    # x-axis points to the right
    # y-axis points straight down towards your toes
    # z-axis points straight ahead away from your eye, out of the camera
    # Store the translation (i.e. position) information
    transform_translation_x = tvecs[0][0][0]
    transform_translation_y = tvecs[0][0][1]
    transform_translation_z = tvecs[0][0][2]

    # Store the rotation information
    rotation_matrix = np.eye(4)
    rotation_matrix[0:3, 0:3] = cv2.Rodrigues(np.array(rvecs[0][0]))[0]
    r = R.from_matrix(rotation_matrix[0:3, 0:3])
    quat = r.as_quat()   
        
    # Quaternion format     
    transform_rotation_x = quat[0] 
    transform_rotation_y = quat[1] 
    transform_rotation_z = quat[2] 
    transform_rotation_w = quat[3] 
        
    # Euler angle format in radians
    roll_x, pitch_y, yaw_z = euler_from_quaternion(transform_rotation_x, 
                                                    transform_rotation_y, 
                                                    transform_rotation_z, 
                                                    transform_rotation_w)
        
    roll_x = math.degrees(roll_x)
    pitch_y = math.degrees(pitch_y)
    yaw_z = math.degrees(yaw_z)
    # print("transform_translation_x: {}".format(transform_translation_x))
    # print("transform_translation_y: {}".format(transform_translation_y))
    # print("transform_translation_z: {}".format(transform_translation_z))
    # print("roll_x: {}".format(roll_x))
    # print("pitch_y: {}".format(pitch_y))
    # print("yaw_z: {}".format(yaw_z))
    # print()

    return transform_translation_x, transform_translation_y, transform_translation_z, roll_x, pitch_y, yaw_z
     
    
  
   