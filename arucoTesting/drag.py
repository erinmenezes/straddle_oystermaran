
## K of spring ~ 157 

import cv2
import numpy as np
import pickle
import time
import os
import matplotlib.pyplot as plt

from utilities.arucoPoses import getPoses


BREAK_TIME = 10

plotting = ["basketline", "tracking", "saving"]
plotting = ["tracking"]

tracker_dict = {}
full_tracker_dict = {}
count = 0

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

video_bounds = {"01": [350, 600],
                "02": [280, 500],
                "03": [190, 400],
                "04": [180, 320],
                "05": [170, 300]}



# Side length of the ArUco marker in meters 
aruco_marker_side_length = 0.0762 # ----------------------------------------------> EDIT THIS
 
# Calibration parameters yaml file
camera_calibration_parameters_filename = '/home/emenezes/oyster_sim/arucoTesting/checkboardImages/calibration_chessboard.yaml'
cv_file = cv2.FileStorage(camera_calibration_parameters_filename, cv2.FILE_STORAGE_READ) 
mtx = cv_file.getNode('K').mat()
dst = cv_file.getNode('D').mat()
cv_file.release()


video_path = "/home/emenezes/oyster_sim/arucoTesting/BasketSpringTest01.mp4"
video_capture = cv2.VideoCapture(video_path)




# sort images from image folder --------------------------------------------_
# def key_fn(filename): # sorts files in folder based on count
#     splits = filename.split("_")
#     if splits[0][:5] == "image":
#         image_count = int(splits[0][5:])
#         return image_count 
#     return -1

# images_folder = "BasketPushTest1"
# os.chdir("/home/emenezes/oyster_sim/arucoTesting/test_images/")

# files = os.listdir(images_folder)
# sortedFiles = sorted(files, key=key_fn)
# print("loaded files")

frame_count = 0

while True:
# for filename in sortedFiles[730:1530]:
    # image = cv2.imread(os.path.join(images_folder,filename))
    success, image = video_capture.read()

    if not success:
        break
    
    frame_count += 1
    if frame_count < video_bounds[video_path[-6:-4]][0] or frame_count > video_bounds[video_path[-6:-4]][1]:
        continue
    
    
    t = time.time() - start_time
    
    count += 1
    dt = t - prev_time
    prev_time = t

    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    dictionary = cv2.aruco.Dictionary_get(cv2.aruco.DICT_6X6_250)
    parameters = cv2.aruco.DetectorParameters_create()
    corners, ids, rejectedCandidates = cv2.aruco.detectMarkers(gray, dictionary, parameters=parameters,cameraMatrix=mtx, distCoeff=dst)

    if "tracking" in plotting and ids is not None:
        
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
                full_tracker_dict[id].append(center_count)
                if count - tracker_dict[id][-1][2] < BREAK_TIME: 
                    tracker_dict[id].append(center_count)   
                else:
                    tracker_dict[id] = [center_count]
            else:
                full_tracker_dict[id] = [center_count]
                tracker_dict[id] = [center_count]

            for i in range(len(tracker_dict[id])-1):
                cv2.line(image, tracker_dict[id][i][:2], tracker_dict[id][i+1][:2], color=(0, 255, 0), thickness = 3)

            if int(ids[tag]) == 5:
                # determine pose/vel/acc
                world_x, world_y, world_z, roll, pitch, yaw = getPoses(corners[tag], aruco_marker_side_length, mtx, dst)
                posXList.append(world_x)
                posYList.append(world_y)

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
                    

                    if count % 10 == 0:
                        # print("position: (", str(world_x), ", ", str(world_y), ")")
                        # print("velocity: (", str(vel_x), ", ", str(vel_y), ")")
                        # print("accelera: (", str(acc_x), ", ", str(acc_y), ")")
                        print()

                    prev_world_y = world_y
                    prev_world_x = world_x

                    prev_vel_x = vel_x
                    prev_vel_y = vel_y



    cv2.imshow('Imagetest',image)

    k = cv2.waitKey(1)
    if k != -1:
        break

video_capture.release()

cv2.destroyAllWindows()


# x vs y
# plt.figure()

# for y in range(len(posYList)):
#     posYList[y] = -posYList[y] 
# plt.plot(posXList, posYList, '-')
# plt.scatter(posXList[0], posYList[0], c="red", s=10)

# running averages of positions
avgXpos = []
avgYpos = []
avgtpos = []
avgSize = 10
for i in range(len(posXList)-avgSize):
    avgtpos.append(times[i])
    avgXpos.append(np.mean(posXList[i:i+avgSize]))
    avgYpos.append(np.mean(posYList[i:i+avgSize]))

# plt.figure()
# plt.plot(avgXpos, avgYpos, '-')
# plt.title("Position avgX vs avgY")

plt.figure()
plt.plot(times, posXList[1:], '-o')
plt.title("Raw X")

plt.figure()
plt.plot(times, posYList[1:], '-o')
plt.title("Raw Y")


plt.figure()
plt.plot(avgtpos, avgXpos, '-o')
plt.title("Avg X")

plt.figure()
plt.plot(avgtpos, avgYpos, '-o')
plt.title("Avg Y")

plt.show()

# raw velocities
# plt.figure()
# plt.plot(times, velXList, "r-o", markersize = 3)
# plt.plot(times, velYList, "b-o", markersize = 3)


# running avg of velocities
# plt.figure()
# avgX = []
# avgY = []
# avgt = []
# avgSize = 20
# for i in range(len(velXList)-avgSize):
#     avgt.append(times[i])
#     avgX.append(np.mean(velXList[i:i+avgSize]))
#     avgY.append(np.mean(velYList[i:i+avgSize]))

# plt.plot(avgt, avgX, "r-o", markersize = 3)
# plt.plot(avgt, avgY, "b-o", markersize = 3)
# plt.title("Avg velocities")

# plt.show()




mass = 4 #kg
density = 1000
Ax = 0.05 * 0.85
Ay = 0.05 * 0.6
Cdxs = []
Cdys = []
times_cdxs = []
times_cdys = []
for i in range(len(times)):
    if velXList[i] == 0 or velYList[i] == 0:
        continue
    else:
        
        Cdx = (mass * accXList[i])/(0.5*density*Ax*velXList[i]*velXList[i])
        Cdy = (mass * accYList[i])/(0.5*density*Ay*velYList[i]*velYList[i])
        # Cdtheta = (inertia * angAcc)/(0.5*density*Ax*

        if abs(Cdx) < 10^5:
            Cdxs.append(Cdx)
            times_cdxs.append(times[i])
        if abs(Cdy) < 10^5:
            Cdys.append(Cdy)
            times_cdys.append(times[i])

print(np.mean(Cdxs), np.mean(Cdys))

# plt.figure()
# plt.plot(times_cdxs, Cdxs, "ro", markersize = 1)
# plt.plot(times_cdys, Cdys, "bo", markersize = 1)

# plt.show()










