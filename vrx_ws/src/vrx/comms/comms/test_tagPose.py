
#%% 

import cv2
from cv_bridge import CvBridge
import numpy as np
import math
import yaml
import matplotlib.pyplot as plt



def rotation_matrix_to_quaternion(R):
	"""Convert a rotation matrix to a quaternion."""
	trace = np.trace(R)
	if trace > 0:
		s = 0.5 / math.sqrt(trace + 1.0)
		w = 0.25 / s
		x = (R[2, 1] - R[1, 2]) * s
		y = (R[0, 2] - R[2, 0]) * s
		z = (R[1, 0] - R[0, 1]) * s
	else:
		if R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
			s = 2.0 * math.sqrt(1.0 + R[0, 0] - trace)
			w = (R[2, 1] - R[1, 2]) / s
			x = 0.25 * s
			y = (R[0, 1] + R[1, 0]) / s
			z = (R[0, 2] + R[2, 0]) / s
		elif R[1, 1] > R[2, 2]:
			s = 2.0 * math.sqrt(1.0 + R[1, 1] - trace)
			w = (R[0, 2] - R[2, 0]) / s
			x = (R[0, 1] + R[1, 0]) / s
			y = 0.25 * s
			z = (R[1, 2] + R[2, 1]) / s
		else:
			s = 2.0 * math.sqrt(1.0 + R[2, 2] - trace)
			w = (R[1, 0] - R[0, 1]) / s
			x = (R[0, 2] + R[2, 0]) / s
			y = (R[1, 2] + R[2, 1]) / s
			z = 0.25 * s
	return w, x, y, z

def euler_to_quaternion(roll, pitch, yaw):
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)

    w = cr * cp * cy + sr * sp * sy
    x = sr * cp * cy - cr * sp * sy
    y = cr * sp * cy + sr * cp * sy
    z = cr * cp * sy - sr * sp * cy

    return [w, x, y, z]

def quaternion_to_euler(w, x, y, z):
    """Standard quaternion to roll, pitch, yaw conversion."""
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (w * y - z * x)
    if abs(sinp) >= 1.0:
        pitch = math.copysign(math.pi / 2.0, sinp)
    else:
        pitch = math.asin(sinp)

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)

    return [roll, pitch, yaw]

#%%  ARUCO DETECTION
	
aruco_dict = cv2.aruco.Dictionary_get(cv2.aruco.DICT_6X6_250)
aruco_parameters = cv2.aruco.DetectorParameters_create()

# add calibration parameters
fname = '/home/emenezes/oyster_sim/vrx_ws/src/vrx/comms/comms/calibration_chessboard_tank.yaml'
fs = cv2.FileStorage(fname, cv2.FILE_STORAGE_READ)
if not fs.isOpened():
    raise RuntimeError(f"Failed to open {fname}")

K = fs.getNode("K").mat()    # (3,3)
D = fs.getNode("D").mat()    # (1,5) or (5,1)
fs.release()

camera_matrix = np.asarray(K, dtype=float)
dist_coeffs = np.asarray(D, dtype=float).reshape(-1)  # shape (5,)
print(camera_matrix.shape, dist_coeffs.shape)

cam = cv2.VideoCapture(4)
cv_bridge = CvBridge()

ids_poses = {} # id: [x_pixel, y_pixel, yaw]

while True:	
    ret, image = cam.read()

    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    corners, ids, rejectedCandidates = cv2.aruco.detectMarkers(
        gray, aruco_dict, parameters=aruco_parameters)

    if ids is not None:
        print(f"corners: {corners}, ids: {ids}")

        center_pixel = []
        cx = 0
        cy = 0
        for corner in corners[0][0]:
            cx += corner[0]
            cy += corner[1]
        cx = int(cx / 4)
        cy = int(cy / 4)
        
        print(f"Center pixel: {(cx, cy)}")
        ids_poses[ids[0][0]] = (cx, cy)

    # stop if 'q' is pressed
    if 16 in ids_poses:
        cv2.circle(image, (int(ids_poses[16][0]), int(ids_poses[16][1])), 5, (0, 255, 0), -1)
        print(corners[0][0][0][0], corners[0][0][0][1])
        cv2.circle(image, (int(corners[0][0][0][0]), int(corners[0][0][0][1])), 5, (255, 0, 0), -1) #red
        cv2.circle(image, (int(corners[0][0][1][0]), int(corners[0][0][1][1])), 5, (0, 0, 0), -1) #black
        cv2.circle(image, (int(corners[0][0][2][0]), int(corners[0][0][2][1])), 5, (0, 0, 255), -1) #blue
        cv2.circle(image, (int(corners[0][0][3][0]), int(corners[0][0][3][1])), 5, (255, 255, 255), -1) #white    
    cv2.imshow("Image", image)
    if cv2.waitKey(1) & 0xFF == ord('q'):
        break

cv2.destroyAllWindows()


#%%  PLOTTING Pose


tracks = np.load('/home/emenezes/oyster_sim/vrx_ws/src/vrx/comms/comms/tag_tracks.npy', allow_pickle=True).item()
# tracks = {tag_id: [[(x_pixel, y_pixel), rvec, tvec], ...], ...}

for tag_id in tracks:

    center = [entry[0] for entry in tracks[tag_id]]
    x_vals = [pos[0] for pos in center]
    y_vals = [pos[1] for pos in center]

    poses = []
    for entry in tracks[tag_id]:
        rotation_matrix, _ = cv2.Rodrigues(entry[1])
        w, x, y, z = rotation_matrix_to_quaternion(rotation_matrix)
        yaw = quaternion_to_euler(w, x, y, z)[2]
        poses.append(np.concatenate((entry[2][0][:2], [yaw])))  # x, y, yaw
    poses = np.array(poses)

    # find mapping between pixel coordinates and meters using x_vals and y_vals and poses

    scale_x = (max(poses[:, 0]) - min(poses[:, 0])) / (max(x_vals) - min(x_vals))
    scale_y = (max(poses[:, 1]) - min(poses[:, 1])) / (max(y_vals) - min(y_vals))
    shift_x = min(poses[:, 0]) - min(x_vals) * scale_x
    shift_y = min(poses[:, 1]) - min(y_vals) * scale_y
    print(f"Tag {tag_id}: scale_x: {scale_x}, scale_y: {scale_y}, shift_x: {shift_x}, shift_y: {shift_y}")
    plt.plot(np.array(x_vals) * scale_x + shift_x, np.array(y_vals) * scale_y + shift_y, marker='o', label=f'Tag {tag_id}, Pixel Position scaled to meters')
    # plt.xlabel('X Position')
    # plt.ylabel('Y Position')
    # plt.title('Tag Positions')
    # plt.legend()
    # plt.axis('equal')
    # plt.grid(True)
    # plt.show()

    plt.plot(poses[:, 0], poses[:, 1], marker='o', label=f'Tag {tag_id} Pose (m)')
    

    # add arrow to indicate direction
    poses[:, 2] = poses[:, 2] - np.pi/2  # yaw in radians
    plt.quiver(poses[:, 0], poses[:, 1], np.cos(poses[:, 2]), np.sin(poses[:, 2]), scale=10, width=0.005)
  
  
    plt.xlabel('X Position (m)')
    plt.ylabel('Y Position (m)')
    plt.title(f'Tag {tag_id} Position Over Time')
    plt.grid(True)
    plt.legend()
    plt.show()
    # plt.plot(poses[:, 2])
    # plt.xlabel('Time Step')
    # plt.ylabel('Yaw (radians)')
    # plt.title(f'Tag {tag_id} Yaw Over Time')
    # plt.grid(True)
    # plt.show()


    # plt.plot(tracks[tag_id][1])

# %%
