

import cv2
import numpy as np
import time
import os

cam = cv2.VideoCapture(5, cv2.CAP_V4L2) #HP cam is 0, webcam from right USB port is 4

# cv2.namedWindow("ScreenSizeWindow", cv2.WINDOW_NORMAL)
# cv2.setWindowProperty("ScreenSizeWindow", cv2.WND_PROP_FULLSCREEN, cv2.WINDOW_FULLSCREEN)


cam.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))

cam.set(cv2.CAP_PROP_FRAME_WIDTH, 3840) # 4k/high_res
cam.set(cv2.CAP_PROP_FRAME_HEIGHT, 2160) # 4k/high_res
width = cam.get(cv2.CAP_PROP_FRAME_WIDTH)
height = cam.get(cv2.CAP_PROP_FRAME_HEIGHT)
print(width, height)



count = 0
start_time = time.time()

while True:
    ret, image = cam.read() # ~29Hz 
    t = time.time() - start_time
    
    image_filename = "/home/emenezes/oyster_sim/arucoTesting/checkerboard_4k_tank/CHECKERBOARD_image" + str(count) + "_time_" + str(t) + ".jpg"
    if count%10 == 0: 
        print("image taken", count)
        cv2.imwrite(image_filename, image)
    count += 1

    imS = cv2.resize(image, (960, 540)) 
    cv2.imshow('image', imS)

    k = cv2.waitKey(1)
    if k != -1:
        break

cam.release()
cv2.destroyAllWindows()






