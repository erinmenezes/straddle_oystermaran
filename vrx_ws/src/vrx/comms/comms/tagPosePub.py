import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import Image
import cv2
from cv_bridge import CvBridge
import numpy as np
from tf2_msgs.msg import TFMessage
from geometry_msgs.msg import TransformStamped, PoseStamped, PoseArray
import math
import yaml
import matplotlib.pyplot as plt

class TagPosePublisher(Node):
	"""
		Node that takes in positions of tags from tag identifier and creates tracks of each tag 

		Publishes 
		- pose of flippy based on TAG 5
		- pose of each basket based on grouping of tags in the basket and their positions relative to each other
		- annotated video with tag axes and tracks drawn on it
	"""
	def __init__(self):

		super().__init__('tag_pose_publisher')

		qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            depth=10
        )

		## PARAMETERS
		self.declare_parameter('num_basket_rows', 6)
		self.num_basket_rows = self.get_parameter('num_basket_rows').get_parameter_value().integer_value
		self.declare_parameter('num_basket_cols', 3)
		self.num_basket_cols = self.get_parameter('num_basket_cols').get_parameter_value().integer_value

		## SUBSCRIBERS
		self.create_subscription(Image, "/video", self.image_callback, qos_profile_sensor_data)

		## PUBLISHERS
		self.pub_annotated_video = self.create_publisher(Image, "/video_annotated", qos_profile_sensor_data)
		self.pubFlippy = self.create_publisher(TFMessage, "/model/flippy/pose", qos_profile_sensor_data)
		self.pubArray = self.create_publisher(PoseStamped, "/model/basket_array/pose", qos_profile)

		self.basket_publishers = np.array([[None] * self.num_basket_cols for _ in range(self.num_basket_rows)]) # 2D array of publishers for each basket
		self.num_baskets = self.num_basket_rows * self.num_basket_cols  # total number of baskets
		for r in range(self.num_basket_rows):
			for c in range(self.num_basket_cols):
				self.basket_publishers[r][c] = self.create_publisher(TFMessage, f"/model/basket_array/model/basket_{r+1}_{c+1}/pose", qos_profile)

	
		# CAM SETUP
		self.cv_bridge = CvBridge()
		self.aruco_dict = cv2.aruco.Dictionary_get(cv2.aruco.DICT_6X6_250)
		self.aruco_parameters = cv2.aruco.DetectorParameters_create()

		fname = '/home/emenezes/oyster_sim/vrx_ws/src/vrx/comms/comms/calibration_chessboard_4k_tank.yaml' # CHANGE PATH TO CALIBRATION FILE
		fs = cv2.FileStorage(fname, cv2.FILE_STORAGE_READ)
		if not fs.isOpened():
			raise RuntimeError(f"Failed to open {fname}")

		K = fs.getNode("K").mat()    # (3,3)
		D = fs.getNode("D").mat()    # (1,5) or (5,1)
		fs.release()

		self.camera_matrix = np.asarray(K, dtype=float)
		self.dist_coeffs = np.asarray(D, dtype=float).reshape(-1)  # shape (5,)

		## INIT VARS 
		self.prev_tags = {}
		self.basket_positions = np.array([[None] * self.num_basket_cols for _ in range(self.num_basket_rows)]) 
		self.get_logger().info(f"Initialized basket_positions with shape {self.basket_positions.shape}")
		self.map_tag_to_basket = {
									1: (36, 39), # aruco tag ids on baskets (spaced by 3 for convenience) 
									4: (95, 98),
									7: (75, 78),
									10: (60, 63),
									13: (41, 44),
									16: (50, 53),

									0: (31, 34),
									3: (22, 25),
									6: (64, 67),
									9: (7, 10),
									12: (68, 71),
									15: (15, 18),

									2: (40, 43), 
									5: (82, 85), 
									8: (56, 59),
									11: (42, 45),
									14: (51, 54),
									17: (70, 73)
								 }
		self.array_pose = None
		self.array_tags = [31, 34] # bottom left corner basket is (0,0) in the array, all x axes point right

		self.printCount = 0

		self.prev_tvec = None
		self.prev_rvec = None
		self.dt = 0.1  # time interval between frames
		self.prev_timestamp = None

		self.vels = []

		self.get_logger().info("TagPosePublisher initialized")


	def image_callback(self, img_msg):
		self.printCount += 1
		image = self.cv_bridge.imgmsg_to_cv2(img_msg, "bgr8")
		# self.get_logger().info(f"Received image of shape {image.shape}")
		gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
		corners, ids, rejectedCandidates = cv2.aruco.detectMarkers(
			gray, self.aruco_dict, parameters=self.aruco_parameters)

		if ids is not None:
			center_pixel = []
			# get center pixel of each tag
			for c in range(len(corners)):
				for corner in corners[c]:
					cx = int(np.mean(corner[:, 0]))
					cy = int(np.mean(corner[:, 1]))
					center_pixel.append((cx, cy))

			self.basket_bools = np.zeros((self.num_basket_rows*self.num_basket_cols, 1), dtype=bool) # reset basket bools each frame
			self.array_bool = False # bool for whether to publish array pose based on if we have already seen the center or not 
			
			#  get pixel of middle 
			rvecs, tvecs, _ = cv2.aruco.estimatePoseSingleMarkers(corners, 0.035, self.camera_matrix, self.dist_coeffs) # 0.075
			for i, tag_id in enumerate(ids.flatten()):
				rvec = rvecs[i]
				tvec = tvecs[i]

				# draw line from center to top on image and publish annotated image
				cv2.aruco.drawAxis(image, self.camera_matrix, self.dist_coeffs, rvec, tvec, 0.1)

				# draw dot in center of tag
				cv2.circle(image, center_pixel[i], 5, (0, 255, 0), -1)

				# draw green line of track of single tag
				if tag_id in self.prev_tags:
					for c in range(50):  # draw last 50 points
						idx = len(self.prev_tags[tag_id]) - 1 - c
						if idx < 0:
							break
						cv2.line(image, self.prev_tags[tag_id][idx][0], self.prev_tags[tag_id][idx-1][0], (0, 255, 0), 2)

					self.prev_tags[tag_id].append([center_pixel[i], rvec, tvec])
				else:
					self.prev_tags[tag_id] = [[center_pixel[i], rvec, tvec]]

				if tag_id == 5:
					pose_for_image = self.publish_skippy_pose(tag_id, rvec, tvec) # /model/flippy/pose
					# draw axis with pose
					cv2.aruco.drawAxis(image, self.camera_matrix, self.dist_coeffs, pose_for_image[0], pose_for_image[1], 0.1)
					continue
				if tag_id in self.array_tags:
					self.array_pose = (rvec, tvec)
					self.array_bool = True
				
				# from grouping of tags, determine which basket
				basket_idx = next((idx for idx, tags in self.map_tag_to_basket.items() if tag_id in tags), None) # get basket index from tag id
				if basket_idx is None:
					continue
				if self.map_tag_to_basket[basket_idx][0] == tag_id: # if center tag, use its pose as basket pose
					basket_pose = (rvec, tvec)
					# if tag_id in self.array_tags: 
					# 	self.array_pose = (rvec, tvec)
					# 	self.array_bool = True
					self.basket_bools[basket_idx] = True
					self.basket_positions[basket_idx//self.num_basket_cols][basket_idx%self.num_basket_cols] = basket_pose
					continue
				elif self.map_tag_to_basket[basket_idx][1] == tag_id and self.map_tag_to_basket[basket_idx][0] not in ids: #not self.basket_bools[basket_idx]: # if edge tag, use its pose relative to center tag to get basket pose
					edge_rvec, edge_tvec = rvec, tvec

					# center is -0.05m in the positive x axis of edge
					center_rvec = edge_rvec
					# center_tvec[0, 0] = center_tvec[0, 0] + (-np.sin(yaw) * 0.08)  # adjust x position
					# center_tvec[0, 1] = center_tvec[0, 1] + (np.cos(yaw) * 0.08)  # adjust y position
					center_tvec = edge_tvec + np.array([[-0.050, 0, 0]]) # adjust for tag size and position on basket 
					basket_pose = (center_rvec, center_tvec)

					self.get_logger().info(f"USING SECOND TAG for {basket_idx}")
					# cv2.circle(image, center_tvec[0, :2], 20, (255, 0, 0), -1)

					self.basket_positions[basket_idx//self.num_basket_cols][basket_idx%self.num_basket_cols] = basket_pose

		# if self.printCount % 10 == 0:	
		# 	self.get_logger().info(f"pre pub array tvec {np.round(self.array_pose[1], 3)}") if self.array_pose is not None else None
		self.publish_array_pose(self.array_pose[0], self.array_pose[1]) if self.array_pose is not None else None
		for r in range(self.basket_positions.shape[0]):
			for c in range(self.basket_positions.shape[1]):
				if self.basket_positions[r][c] is not None:
					self.publish_baskets(r * self.basket_positions.shape[1] + c, self.basket_positions[r][c], self.array_pose)
					# self.get_logger().info(f"Published basket {r * self.basket_positions.shape[1] + c} pose, {self.printCount}")
		# publish annotated image		
		self.pub_annotated_video.publish(self.cv_bridge.cv2_to_imgmsg(image, "bgr8"))
	
			
	def publish_skippy_pose(self, tag_id, rvec, tvec):
		# self.get_logger().info(f"Publishing flippy pose from tag {tag_id} with tvec {np.round(tvec, 3)}")
		# Convert rotation vector to quaternion
		rotation_matrix, _ = cv2.Rodrigues(rvec)
		# rotate vector around x axis by 180 degrees 
		rotation_matrix = rotation_matrix @ np.array([[1, 0, 0], [0, -1, 0], [0, 0, -1]]) # flip y and z axes to match world CCW coordinate system
		w, x, y, z = rotation_matrix_to_quaternion(rotation_matrix)
		r, p, yaw = quaternion_to_euler(w, x, y, z)
		

		w, x, y, z = euler_to_quaternion(r, p, -yaw) # convert back to quaternion to ensure it's normalized and in correct format after flipping

		## GET DT
		self.dt = self.get_clock().now().to_msg().nanosec - self.prev_timestamp.nanosec if self.prev_timestamp is not None else 0.1
		self.prev_timestamp = self.get_clock().now().to_msg()

		## GET VELOCITY IN WORLD FRAME
		if self.prev_tvec is not None:
			# self.get_logger().info(f"Prev tvec: {np.round(self.prev_tvec, 3)}, Current: {np.round(tvec, 3)}, dt = {np.round(self.dt, 3)}")
			# Calculate velocity in world frame
			velocity = (tvec[0, :2] - self.prev_tvec[0, :2]) / (np.abs(self.dt)*1e-9)
			speed = np.linalg.norm(velocity)
			self.vels.append(speed)
			self.get_logger().info(f"Flippy velocity from tag {tag_id}: {np.round(velocity, 3)}, \t Speed: {np.round(speed, 3)}, \t  dt = {np.round(np.abs(self.dt)*1e-9, 3)}")

		self.prev_tvec = tvec.copy()
		self.prev_rvec = rvec.copy()

		# reform rvec and tvec
		# rvec, _ = cv2.Rodrigues(rotation_matrix)
		# tvec = np.array([[tvec[0,0], -tvec[0,1], tvec[0,2]]])

		# # center is actually 10cm down the y axis of the tag in the tags frame
		tvec[0, 0] = tvec[0, 0] + (-np.sin(yaw) * 0.12)  # adjust x position # EMM changed from 0.08 to0.1 5/20/26
		tvec[0, 1] = tvec[0, 1] + (np.cos(yaw) * 0.12)  # adjust y position

		# if self.printCount % 20 == 0:
		# 	self.get_logger().info(f"Final flippy pose from tag {tag_id} with tvec {np.round(tvec, 3)}")


		# Create and publish TFMessage
		tf_msg = TFMessage()
		tf_msg.transforms = [TransformStamped()]
		transform = tf_msg.transforms[0]
		transform.header.stamp = self.get_clock().now().to_msg()
		transform.header.frame_id = "world"
		transform.child_frame_id = f"tag_{tag_id}"
		transform.transform.translation.x = tvec[0][0]
		transform.transform.translation.y = -tvec[0][1]
		transform.transform.translation.z = tvec[0][2]
		transform.transform.rotation.w = w
		transform.transform.rotation.x = x
		transform.transform.rotation.y = y
		transform.transform.rotation.z = z
		self.pubFlippy.publish(tf_msg)


		return (rvec, tvec)

	def publish_baskets(self, basket_idx, basket_pose, array_pose):
		if self.array_pose is None:
			self.get_logger().warn(f"Cannot publish basket {basket_idx} pose because array pose is not yet available")
			return
		
		rvec_basket_world, tvec_basket_world = basket_pose
		basket_rotation_matrix = cv2.Rodrigues(rvec_basket_world)[0]
		basket_rotation_matrix = basket_rotation_matrix @ np.array([[1, 0, 0], [0, -1, 0], [0, 0, -1]]) # flip y and z axes to match world CCW coordinate system
		basket_w, basket_x, basket_y, basket_z = rotation_matrix_to_quaternion(basket_rotation_matrix)
		r, p, yaw_basket = quaternion_to_euler(basket_w, basket_x, basket_y, basket_z)
		basket_w, basket_x, basket_y, basket_z = euler_to_quaternion(r, p, -yaw_basket) # flip
		b_tvec = np.array([[tvec_basket_world[0][0], -tvec_basket_world[0][1], tvec_basket_world[0][2]]]) # 3x1
		
		array_rvec, array_tvec = array_pose
		array_rotation_matrix = cv2.Rodrigues(array_rvec)[0]
		array_rotation_matrix = array_rotation_matrix @ np.array([[1, 0, 0], [0, -1, 0], [0, 0, -1]]) # flip y and z axes to match world CCW coordinate system
		array_w, array_x, array_y, array_z = rotation_matrix_to_quaternion(array_rotation_matrix)
		r, p, yaw_array = quaternion_to_euler(array_w, array_x, array_y, array_z)
		array_w, array_x, array_y, array_z = euler_to_quaternion(r, p, -yaw_array) # flip
		a_tvec = np.array([[array_tvec[0][0], -array_tvec[0][1], array_tvec[0][2]]]) # 3x1

		# array and basket are in same z, both are in the same frame here, but we are transferring the basket into the array fram
		rotation_mat = array_rotation_matrix.T @ basket_rotation_matrix # rotation from basket frame to array frame
		tvec_in_array = array_rotation_matrix @ (b_tvec[0] - a_tvec[0]) # translation from basket frame to array frame
		basket_in_array_w, basket_in_array_x, basket_in_array_y, basket_in_array_z = rotation_matrix_to_quaternion(rotation_mat)
		r, p, yaw = quaternion_to_euler(basket_in_array_w, basket_in_array_x, basket_in_array_y, basket_in_array_z)
		basket_in_array_w, basket_in_array_x, basket_in_array_y, basket_in_array_z = euler_to_quaternion(r, p, -yaw) # flip
		basket_in_array_tvec = tvec_in_array.reshape(1, 3)

		# basket_in_array_tvec[0][1] = -basket_in_array_tvec[0][1] # flip z axis of basket in array frame to match world CCW coordinate system

		yaw = quaternion_to_euler(basket_in_array_w, basket_in_array_x, basket_in_array_y, basket_in_array_z)[2]
		# if self.printCount % 20 == 0 and basket_idx == 1:
		# 	self.get_logger().info(f"Basket {basket_idx} in world frame: tvec {np.round(b_tvec, 3)}, yaw {np.round(-yaw_basket, 3)}")
		# 	self.get_logger().info(f"Array in world frame: \t tvec {np.round(a_tvec, 3)}, yaw {np.round(-yaw_array, 3)}")
		# 	self.get_logger().info(f"Basket {basket_idx} in array frame: tvec {np.round(basket_in_array_tvec, 3)}, yaw {np.round(yaw, 3)}")
		# 	self.get_logger().info('----')

		# convert transformation matrix to TF message
		tf_msg = TFMessage()
		tf_msg.transforms = [TransformStamped()]
		transform = tf_msg.transforms[0]
		transform.header.stamp = self.get_clock().now().to_msg()
		transform.header.frame_id = "world"
		transform.child_frame_id = f"basket_{basket_idx//self.num_basket_cols+1}_{basket_idx%self.num_basket_cols+1}"
		transform.transform.translation.x = basket_in_array_tvec[0][0]
		transform.transform.translation.y = basket_in_array_tvec[0][1]
		transform.transform.translation.z = basket_in_array_tvec[0][2]
		transform.transform.rotation.w = basket_in_array_w
		transform.transform.rotation.x = basket_in_array_x
		transform.transform.rotation.y = basket_in_array_y
		transform.transform.rotation.z = basket_in_array_z

		self.basket_publishers[basket_idx//self.num_basket_cols][basket_idx%self.num_basket_cols].publish(tf_msg)

	def publish_array_pose(self, rvec_array, tvec_array):
		rotation_matrix, _ = cv2.Rodrigues(rvec_array)
		rotation_matrix = rotation_matrix @ np.array([[1, 0, 0], [0, -1, 0], [0, 0, -1]]) # flip y and z axes to match world CCW coordinate system
		w, x, y, z = rotation_matrix_to_quaternion(rotation_matrix)
		r, p, yaw = quaternion_to_euler(w, x, y, z)
		w, x, y, z = euler_to_quaternion(r, p, -yaw)

		array_t = np.array([[tvec_array[0][0], -tvec_array[0][1], tvec_array[0][2]]]) # flip y axis of array to match world CCW coordinate system

		# tvec_array[0][1] = -tvec_array[0][1] # flip z axis of array to match world CCW coordinate system

		if self.printCount % 20 == 0:
			self.get_logger().info(f"Array pose: tvec {np.round(array_t, 3)}, yaw {np.round(-yaw, 3)}")

		pose_array_msg = PoseStamped()
		pose_array_msg.header.stamp = self.get_clock().now().to_msg()
		pose_array_msg.header.frame_id = "world"
		pose_array_msg.pose.position.x = array_t[0][0]
		pose_array_msg.pose.position.y = array_t[0][1]
		pose_array_msg.pose.position.z = array_t[0][2]
		pose_array_msg.pose.orientation.w = w
		pose_array_msg.pose.orientation.x = x
		pose_array_msg.pose.orientation.y = y
		pose_array_msg.pose.orientation.z = z

		# pose_array_msg.poses.append(pose_msg.pose)

		self.pubArray.publish(pose_array_msg)



	def saveValues(self):
		# save prev_tags to yaml file
		np.save('/home/emenezes/oyster_sim/vrx_ws/src/vrx/comms/comms/tag_tracks.npy', self.prev_tags)
		self.get_logger().info(f"Saved tag tracks")



	def plotSpeed(self):

		## Running average of speeds
		running_avg = []
		window_size = 8
		for i in range(len(self.vels)):
			if i < window_size:
				running_avg.append(np.mean(self.vels[:i+1]))
			else:
				running_avg.append(np.mean(self.vels[i-window_size+1:i+1]))

		slower_running_avg = []
		slower_window_size = 16
		for i in range(len(self.vels)):
			if i < slower_window_size:
				slower_running_avg.append(np.mean(self.vels[:i+1]))
			else:
				slower_running_avg.append(np.mean(self.vels[i-slower_window_size+1:i+1]))

		plt.figure()
		plt.plot(self.vels, label='Instantaneous Speed')
		plt.plot(running_avg, label='Running Average')
		plt.plot(slower_running_avg, label='Slower Running Average')
		plt.xlabel('Time')
		plt.ylabel('Speed')
		plt.title('Flippy Speed Over Time')
		plt.legend()
		plt.grid(True)
		plt.savefig('flippy_speed.png')
		plt.show()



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


def main(args=None):
	rclpy.init(args=args)
	node = TagPosePublisher()
	node.get_logger().info("TagPosePublisher started")

	try:
		rclpy.spin(node)
	except KeyboardInterrupt:
		node.get_logger().info("KeyboardInterrupt")
	except Exception as e:
		node.get_logger().error(f'Unhandled exception: {e}')
	finally:
		node.get_logger().info("TagPosePublisher shutting down")
		# node.saveValues()
		node.plotSpeed()
		node.destroy_node()
		if rclpy.ok():
			
			rclpy.shutdown()

if __name__ == "__main__":
	main()