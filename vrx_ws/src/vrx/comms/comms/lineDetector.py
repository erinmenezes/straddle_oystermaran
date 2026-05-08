import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
import cv2
from cv_bridge import CvBridge
import numpy as np
from tf2_msgs.msg import TFMessage
from geometry_msgs.msg import TransformStamped
import math
import yaml

# from vrx_ws.src.vrx.vrx_gz.src.vrx_gz.payload_bridges import image

class LineDetector(Node):
	"""
		Node that takes in positions of tags from tag identifier and creates tracks of each tag 

	"""
	def __init__(self):

		super().__init__('line_detector')

		# Subscriber
		self.create_subscription(Image, "/video", self.image_callback, qos_profile_sensor_data)

		# Publisher
		# self.pubFlippy = self.create_publisher(TFMessage, "/model/flippy/pose", qos_profile_sensor_data)
		# self.pub_baskets = self.create_publisher(TFMessage, "/model/basket_array/pose", qos_profile_sensor_data)
		self.pub_annotated_video = self.create_publisher(Image, "/video_annotated", qos_profile_sensor_data)

		self.cv_bridge = CvBridge()

		# self.aruco_dict = cv2.aruco.Dictionary_get(cv2.aruco.DICT_6X6_250)
		# self.aruco_parameters = cv2.aruco.DetectorParameters_create()

		# add calibration parameters
		# fname = '/home/emenezes/oyster_sim/vrx_ws/src/vrx/comms/comms/calibration_chessboard_tank_try2.yaml' # the tank doesn't work well
		# fs = cv2.FileStorage(fname, cv2.FILE_STORAGE_READ)
		# if not fs.isOpened():
		# 	raise RuntimeError(f"Failed to open {fname}")

		# K = fs.getNode("K").mat()    # (3,3)
		# D = fs.getNode("D").mat()    # (1,5) or (5,1)
		# fs.release()

		# self.camera_matrix = np.asarray(K, dtype=float)
		# self.dist_coeffs = np.asarray(D, dtype=float).reshape(-1)  # shape (5,)

		self.prev_tags = {}

		# print(self.camera_matrix.shape, self.dist_coeffs.shape)

	def image_callback(self, img_msg):
		image = self.cv_bridge.imgmsg_to_cv2(img_msg)

		# create mask for red
		lower_red = np.array([0, 0, 200], dtype="uint8")
		upper_red = np.array([100, 100, 255], dtype="uint8")
		mask = cv2.inRange(image, lower_red, upper_red)

		edges = cv2.Canny(mask, 50, 150, apertureSize=3) 

		# create box for each red piece of tape

		lines = cv2.HoughLinesP(edges, 1, np.pi/180, threshold=70, minLineLength=20, maxLineGap=7)

		if lines is not None:
			for line in lines:
				x1, y1, x2, y2 = line[0]
				# Draw a red line on the original image
				cv2.line(image, (x1, y1), (x2, y2), (255, 255, 255), 2)

		# publish annotated image		
		self.pub_annotated_video.publish(self.cv_bridge.cv2_to_imgmsg(image, "bgr8"))
				
				
			
	def publish_pose(self, tag_id, rvec, tvec):
		# Convert rotation vector to quaternion
		rotation_matrix, _ = cv2.Rodrigues(rvec)
		# rotate vector around x axis by 180 degrees 
		rotation_matrix = rotation_matrix @ np.array([[1, 0, 0], [0, -1, 0], [0, 0, -1]]) # flip y and z axes to match world CCW coordinate system
		w, x, y, z = rotation_matrix_to_quaternion(rotation_matrix)
		r, p, yaw = quaternion_to_euler(w, x, y, z)
		w, x, y, z = euler_to_quaternion(r, p, -yaw) # convert back to quaternion to ensure it's normalized and in correct format after flipping

		# Create and publish TFMessage
		tf_msg = TFMessage()
		tf_msg.transforms = [TransformStamped()]
		transform = tf_msg.transforms[0]
		transform.header.stamp = self.get_clock().now().to_msg()
		transform.header.frame_id = "camera_frame"
		transform.child_frame_id = f"tag_{tag_id}"
		transform.transform.translation.x = tvec[0][0]
		transform.transform.translation.y = -tvec[0][1]
		transform.transform.translation.z = tvec[0][2]
		transform.transform.rotation.w = w
		transform.transform.rotation.x = x
		transform.transform.rotation.y = y
		transform.transform.rotation.z = z
		# Fill in the TFMessage with the tag's pose
		# self.get_logger().info(f"Publishing pose for tag {tag_id}: position ({np.round(tvec[0][0], 3)}, {np.round(-tvec[0][1], 3)}, {np.round(tvec[0][2], 3)}), heading yaw ({np.round(quaternion_to_euler(w, x, y, z)[2], 3)})")
		self.pubFlippy.publish(tf_msg)


	def saveValues(self):
		# save prev_tags to yaml file
		np.save('/home/emenezes/oyster_sim/vrx_ws/src/vrx/comms/comms/tag_tracks.npy', self.prev_tags)
		self.get_logger().info(f"Saved tag tracks")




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
	node = LineDetector()
	node.get_logger().info("LineDetector started")

	try:
		rclpy.spin(node)
	except KeyboardInterrupt:
		node.get_logger().info("KeyboardInterrupt")
	except Exception as e:
		node.get_logger().error(f'Unhandled exception: {e}')
	finally:
		node.get_logger().info("LineDetector shutting down")
		# node.saveValues()
		node.destroy_node()
		if rclpy.ok():
			
			rclpy.shutdown()

if __name__ == "__main__":
	main()