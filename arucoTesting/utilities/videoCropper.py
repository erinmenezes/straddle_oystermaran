

import cv2
import numpy as np
import pickle
import time
import os
import matplotlib.pyplot as plt

# BasketSpringTest1 --> 350 - 600
# BasketSpringTest2 --> 280 - 500
# BasketSpringTest3 --> 190 - 400
# BasketSpringTest4 --> 180 - 320
# BasketSpringTest5 --> 170 - 300








video_path = "/home/emenezes/oyster_sim/arucoTesting/BasketSpringTest12.mp4"
video_capture = cv2.VideoCapture(video_path)

frame = 0
while True:
    success, image = video_capture.read()
    if not success:
        break
    
        
    if frame < 180 or frame > 600:
        frame += 1
        continue

    if frame % 10 == 0:
        print(frame)
    
    frame += 1
    time.sleep(0.01)
    

    cv2.imshow("image", image)


    k = cv2.waitKey(1)
    if k != -1:
        break


video_capture.release()
cv2.destroyAllWindows()
