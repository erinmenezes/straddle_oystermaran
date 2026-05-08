
## K of spring ~ 157 

import cv2
import numpy as np
import pickle
import time
import os
import matplotlib.pyplot as plt

from utilities.arucoPoses import getPoses


def getParameters(video_filepath, showVideo = True):

    BREAK_TIME = 10
    count = 0

    tracker_dict = {}

    set_prev_world = False

    start_time = time.time()
    prev_time = start_time

    prev_vel_x = 0
    prev_vel_y = 0

    posXList = []
    posYList = []
    velXList = []
    velYList = []
    accXList = []
    accYList = []
    times = []

    yaws = []

    dts = []

    video_bounds = {"01": [350, 600],
                    "02": [280, 500],
                    "03": [190, 400],
                    "04": [180, 320],
                    "05": [170, 300]}



    # Side length of the ArUco marker in meters 
    aruco_marker_side_length = 0.0762 * 2 # ----------------------------------------------> EDIT THIS
    
    # Calibration parameters yaml file
    camera_calibration_parameters_filename = '/home/emenezes/oyster_sim/arucoTesting/checkboardImages/calibration_chessboard.yaml'
    cv_file = cv2.FileStorage(camera_calibration_parameters_filename, cv2.FILE_STORAGE_READ) 
    mtx = cv_file.getNode('K').mat()
    dst = cv_file.getNode('D').mat()
    cv_file.release()


    video_path = video_filepath
    video_capture = cv2.VideoCapture(video_path)

    frame_count = 0

    while True:
   
        success, image = video_capture.read()

        if not success:
            break
        
        frame_count += 1
        # if frame_count < video_bounds[video_path[-6:-4]][0] or frame_count > video_bounds[video_path[-6:-4]][1]:
        #     continue
        
        
        t = time.time() - start_time
        
        count += 1
        dt = t - prev_time
        dts.append(dt)
        prev_time = t

        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        dictionary = cv2.aruco.Dictionary_get(cv2.aruco.DICT_6X6_250)
        parameters = cv2.aruco.DetectorParameters_create()
        corners, ids, rejectedCandidates = cv2.aruco.detectMarkers(gray, dictionary, parameters=parameters,cameraMatrix=mtx, distCoeff=dst)

        if ids is not None:
            
            cv2.aruco.drawDetectedMarkers(image, corners, ids)

            for tag in range(len(ids)):

                corner = np.array(corners[tag])
                top_left, top_right, bottom_right, bottom_left = corner.reshape((4, 2))
                top_right = (int(top_right[0]), int(top_right[1]))
                bottom_right = (int(bottom_right[0]), int(bottom_right[1]))
                bottom_left = (int(bottom_left[0]), int(bottom_left[1]))
                top_left = (int(top_left[0]), int(top_left[1]))

                center = (int(np.average((top_left[0], top_right[0], bottom_left[0], bottom_right[0]))), int(np.average((top_left[1], top_right[1], bottom_left[1], bottom_right[1]))))
                cv2.circle(image, center, 2, color=(0, 150, 250), thickness = -1)

                

                # add to tracker dict
                id = int(ids[tag])
                center_count = [center[0], center[1], count]
                if id in tracker_dict.keys():
                    if count - tracker_dict[id][-1][2] < BREAK_TIME: 
                        tracker_dict[id].append(center_count)   
                    else:
                        tracker_dict[id] = [center_count]
                else:
                    tracker_dict[id] = [center_count]

                for i in range(len(tracker_dict[id])-1):
                    cv2.line(image, tracker_dict[id][i][:2], tracker_dict[id][i+1][:2], color=(0, 255, 0), thickness = 3)

                if int(ids[tag]) in [5, 45]:
                    # determine pose/vel/acc
                    world_x, world_y, world_z, roll, pitch, yaw = getPoses(corners[tag], aruco_marker_side_length, mtx, dst)
                    posXList.append(world_x)
                    posYList.append(world_y)
                    yaws.append(yaw)

                    if not set_prev_world:
                        prev_world_y = world_y
                        prev_world_x = world_x
                        set_prev_world = True

                    else:

                        times.append(t)
                        
                        vel_x = (world_x - prev_world_x)/dt
                        vel_y = (world_y - prev_world_y)/dt

                        velXList.append(vel_x)
                        velYList.append(vel_y)

                        acc_x = (vel_x - prev_vel_x)/dt
                        acc_y = (vel_y - prev_vel_y)/dt

                        accXList.append(acc_x)
                        accYList.append(acc_y)  

                        prev_world_y = world_y
                        prev_world_x = world_x

                        prev_vel_x = vel_x
                        prev_vel_y = vel_y



        # cv2.imshow('Imagetest',image)

        k = cv2.waitKey(1)
        if k != -1:
            break

    video_capture.release()

    cv2.destroyAllWindows()

    return times, posXList, posYList, velXList, velYList, accXList, accYList, dts, yaws


videos = ["/home/emenezes/oyster_sim/arucoTesting/BasketSpringTest12.mp4", 
          "/home/emenezes/oyster_sim/arucoTesting/BasketSpringTest13.mp4",
          "/home/emenezes/oyster_sim/arucoTesting/BasketSpringTest14.mp4",
          "/home/emenezes/oyster_sim/arucoTesting/BasketSpringTest15.mp4",
          "/home/emenezes/oyster_sim/arucoTesting/BasketSpringTest16.mp4", 
          "/home/emenezes/oyster_sim/arucoTesting/BasketSpringTest17.mp4", 
          "/home/emenezes/oyster_sim/arucoTesting/BasketSpringTest18.mp4",
          "/home/emenezes/oyster_sim/arucoTesting/BasketSpringTest19.mp4",
          "/home/emenezes/oyster_sim/arucoTesting/BasketSpringTest20.mp4"]

videos = ["/home/emenezes/oyster_sim/arucoTesting/BasketSpringTest12.mp4"]


for video in range(len(videos)):
    # if video == 1:
    #     break
    
    times, posX, posY, velX, velY, accX, accY, dts, yaws = getParameters(videos[video], True)

    posX = posX[1:]
    posY = posY[1:]
    yaws = yaws[1:]

    # aligning inital peaks
    # top = max(posY)
    # top_index = posY.index(top)
    # top_time = times[top_index]
    # print(top, top_index)
    # print(len(posY), len(times))

    # times_shifted = []
    # posY_shifted = []
    # for i in range(len(posY)):
    #     times[i] = times[i] - top_time
    #     # posY[i] = posY[i] - top 

    # print(times)

    # eps = 0.1
    # for i in range(len(posY)):
    #     if abs(velY[i]) < eps:
    #         print('here')
    #         plt.scatter(times[i], posY[i], color="red", s=20)


    # running averages of positions
    avgXpos = []
    avgYpos = []
    avgtpos = []
    avgYaw  = []
    avgYvel = []
    avgSize = 10
    for i in range(len(posX)-avgSize):
        avgtpos.append(times[i])
        avgXpos.append(np.mean(posX[i:i+avgSize]))
        avgYpos.append(np.mean(posY[i:i+avgSize]))
        avgYaw.append(np.mean(yaws[i:i+avgSize]))
        avgYvel.append(np.mean(velY[i:i+avgSize]))

    plt.plot(times, posY, '-o', label=video)
    # plt.plot(avgtpos, avgYpos, '-o', label=video)
    # plt.plot(times, yaws, '-o', label=video)
    # plt.plot(avgtpos, avgYaw, '-o', label=video)

# plt.plot(avgtpos, avgYvel, '-o')

expTop = []
expBot = []
for i in times:
    expTop.append(0.468*np.exp(-0.959*i) + 0.12471)
    expBot.append(-1.71*np.exp(-1.33*i) + 0.12471)

plt.plot(times, expTop)

plt.plot(times, expBot)

plt.title("Plot")
plt.legend()
plt.show()


# plt.plot(dts)
# plt.show()
