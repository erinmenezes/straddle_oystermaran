



import cv2
import numpy as np
import time
import os

takeVideo = True


cam = cv2.VideoCapture(4) #HP cam is 0, webcam from right USB port is 4

video_name = "CollisionTest03"
video_filename = "/home/emenezes/oyster_sim/arucoTesting/" + video_name + ".mp4"  # ----------------------------------------------> CHECK THIS!!! 
fourcc = cv2.VideoWriter_fourcc(*"mp4v")
fps = 29
frame_size = (640, 480)
if takeVideo:
    out = cv2.VideoWriter(video_filename, fourcc, fps, frame_size)

while True:
    ret, image = cam.read() # ~29Hz 

    cv2.imshow('image',image)
    if takeVideo:
        out.write(image)

    k = cv2.waitKey(1)
    if k != -1:
        break

if takeVideo:
    out.release()
    print("video ", video_filename, "created")

cam.release()
cv2.destroyAllWindows()
    






