import cv2
import numpy as np

cam = cv2.VideoCapture(0)

while True:
	ret, image = cam.read()
	cv2.imshow('Imagetest',image)
	k = cv2.waitKey(1)
	if k != -1:
		break
cam.release()
cv2.destroyAllWindows()

gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
# aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_6X6_250)
# parameters = cv2.aruco.DetectorParameters_create()

# # Create the ArUco detector
# # detector = cv2.aruco.ArucoDetector(aruco_dict, parameters)
# # Detect the markers
# corners, ids, rejected = cv2.aruco.detectMarkers(gray, aruco_dict, parameters)
# # Print the detected markers
# print("Detected markers:", ids)
# if ids is not None:
#     cv2.aruco.drawDetectedMarkers(image, corners, ids)
#     cv2.imshow('Detected Markers', image)
#     cv2.waitKey(0)
#     cv2.destroyAllWindows()
	

# Load the ArUco dictionary
dictionary = cv2.aruco.Dictionary_get(cv2.aruco.DICT_6X6_250)

# Create the detector parameters
parameters = cv2.aruco.DetectorParameters_create()

# Load the image
# image = cv2.imread('path/to/your/image.jpg')

# Detect the markers
corners, ids, rejectedCandidates = cv2.aruco.detectMarkers(gray, dictionary, parameters=parameters)

# Draw the detected markers
if ids is not None:
    cv2.aruco.drawDetectedMarkers(image, corners, ids)

# Display the image
cv2.imshow('Image', image)
cv2.waitKey(0)
cv2.destroyAllWindows()