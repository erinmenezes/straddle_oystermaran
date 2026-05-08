import cv2
import numpy as np
import pickle
import time
import os
import matplotlib.pyplot as plt

from utilities.homography import transformUvToXy
from utilities.generateVideoOrImages import extract_frames, createVideo

cam = cv2.VideoCapture(4) #HP cam is 0, webcam from right USB port is 4

BREAK_TIME = 10

testName = "BasketPushTest3" # ----------------------------------------------> CHECK THIS!!! 


os.chdir("/home/emenezes/oyster_sim/arucoTesting/test_images/")
os.mkdir(testName)
os.chdir(testName + "/")

plotting = ["basketline", "tracking", "saving"]
plotting = ["tracking"]

tracker_dict = {}
full_tracker_dict = {}
count = 0
start_time = time.time()
prev_time = start_time
set_prev_world = False
velXList = []
velYList = []
times = []


while True:
    ret, image = cam.read() # ~29Hz 
    t = time.time() - start_time
    
    image_filename = "image" + str(count) + "_time_" + str(t) + ".jpg"
    cv2.imwrite(image_filename, image)
    count += 1
    dt = t - prev_time
    prev_time = t

    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    dictionary = cv2.aruco.Dictionary_get(cv2.aruco.DICT_6X6_250)
    parameters = cv2.aruco.DetectorParameters_create()
    corners, ids, rejectedCandidates = cv2.aruco.detectMarkers(gray, dictionary, parameters=parameters)

    if "tracking" in plotting and ids is not None:
        
        cv2.aruco.drawDetectedMarkers(image, corners, ids)
        # print(ids)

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

            # # determine pose/vel
            # world_y, world_x = transformUvToXy(center[0], center[1])
            # if not set_prev_world:
            #     prev_world_y = world_y
            #     prev_world_x = world_x
            #     set_prev_world = True
            # else:
                
            #     vel_x = (world_x - prev_world_x)/dt
            #     vel_y = (world_y - prev_world_y)/dt

            #     velXList.append(vel_x)
            #     velYList.append(vel_y)
            #     times.append(t)

            #     if count % 10 == 0:
            #         print("position: (", str(world_x), ", ", str(world_y), ")")
            #         print("velocity: (", str(vel_x), ", ", str(vel_y), ")")
            #         print()

            #     prev_world_y = world_y
            #     prev_world_x = world_x

            
    

    
    if "basketline" in plotting and ids is not None and ids.shape[0] == 2:
        cv2.aruco.drawDetectedMarkers(image, corners, ids)
        print(ids)
        
        centers = []
        for tag in range(len(ids)):

            corner = np.array(corners[tag])
            top_left, top_right, bottom_right, bottom_left = corner.reshape((4, 2))
            top_right = (int(top_right[0]), int(top_right[1]))
            bottom_right = (int(bottom_right[0]), int(bottom_right[1]))
            bottom_left = (int(bottom_left[0]), int(bottom_left[1]))
            top_left = (int(top_left[0]), int(top_left[1]))

            center = (int(np.average((top_left[0], top_right[0], bottom_left[0], bottom_right[0]))), int(np.average((top_left[1], top_right[1], bottom_left[1], bottom_right[1]))))
            cv2.circle(image, center, 2, color=(0, 150, 250), thickness = -1)
            centers.append(center)

       
        if (centers[1][0] - centers[0][0]) != 0:
            slope = (centers[1][1] - centers[0][1])/(centers[1][0] - centers[0][0])
            b = centers[1][1] - slope*centers[1][0]

            x = np.array([centers[0][0] - 200, centers[0][0] + 200, centers[1][0] - 200, centers[1][0] + 200])
            y = slope * x + b

            cv2.circle(image, (x[0], int(y[0])), 5, color=(0, 150, 250), thickness = -1)
            cv2.circle(image, (x[1], int(y[1])), 5, color=(0, 150, 250), thickness = -1)
            cv2.circle(image, (x[2], int(y[2])), 5, color=(0, 150, 250), thickness = -1)
            cv2.circle(image, (x[3], int(y[3])), 5, color=(0, 150, 250), thickness = -1)

            cv2.line(image, (x[0], int(y[0])), (x[1], int(y[1])), color=(0, 255, 0), thickness = 3)
            cv2.line(image, (x[1], int(y[1])), (x[2], int(y[2])), color=(0, 255, 0), thickness = 3)
            cv2.line(image, (x[2], int(y[2])), (x[3], int(y[3])), color=(0, 255, 0), thickness = 3)



        cv2.line(image, centers[0], centers[1], color=(0, 255, 0), thickness = 3)

    cv2.imshow('Imagetest',image)

    k = cv2.waitKey(1)
    if k != -1:
        break

cam.release()
cv2.destroyAllWindows()

# plt.figure()
# plt.plot(times, velXList, "r-o", markersize = 3)
# plt.plot(times, velYList, "b-o", markersize = 3)


# plt.figure()
# # running avg of velocities
# avgX = []
# avgY = []
# avgt = []
# avgSize = 100
# for i in range(len(velXList)-avgSize):
#     avgt.append(times[i])
#     avgX.append(np.mean(velXList[i:i+avgSize]))
#     avgY.append(np.mean(velYList[i:i+avgSize]))

# plt.plot(avgt, avgX, "r-o", markersize = 3)
# plt.plot(avgt, avgY, "b-o", markersize = 3)

# plt.show()




# print(full_tracker_dict)
# print(tracker_dict)



# filename_full = "full_tracker_dict.pkl"
# filename = "tracker_dict.pkl"

# # Save the dictionary to a file
# with open(filename, 'wb') as file:
#     pickle.dump(tracker_dict, file)

# with open(filename_full, 'wb') as file:
#     pickle.dump(full_tracker_dict, file)


# # Load the dictionary from the file
# with open(filename_full, 'rb') as file:
#     full_dict = pickle.load(file)

# with open(filename, 'rb') as file:
#     tracks = pickle.load(file)

# print(full_dict)
# print(tracks)


