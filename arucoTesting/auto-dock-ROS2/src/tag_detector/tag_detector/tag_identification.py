import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from tag_msgs.msg import ID
import cv2
from cv_bridge import CvBridge
import numpy as np

# from vrx_ws.src.vrx.vrx_gz.src.vrx_gz.payload_bridges import image


class TagIdentifier(Node):
	"""
		Node that takes in image messages from webcam and determines IDs of aruco tags 

		Subscribed to the images from the webcam
		Publishes an aruco tag ids and poses
	"""
	def __init__(self):
	
		super().__init__('tag_id')

		# Subscriber
		self.create_subscription(Image, "/video_feed", self.image_callback, qos_profile_sensor_data)
		self.count = 0

		# Publisher
		self.pub_id = self.create_publisher(ID, "/tag_id", qos_profile_sensor_data) # id no. center point

		self.cv_bridge = CvBridge()

		self.aruco_dict = cv2.aruco.Dictionary_get(cv2.aruco.DICT_6X6_250)
		self.aruco_parameters = cv2.aruco.DetectorParameters_create()
	
	def image_callback(self, img_msg):
		image = self.cv_bridge.imgmsg_to_cv2(img_msg)
		# self.count += 1
		# if self.count % 50 == 0:
		# 	self.get_logger().info(f"Processing frame {self.count}")
		# if self.count == 200:
		# 	cv2.imwrite("tag_id_frame.jpg", image)
		gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
		corners, ids, rejectedCandidates = cv2.aruco.detectMarkers(gray, self.aruco_dict, parameters=self.aruco_parameters)
		# self.get_logger().info(cv2.aruco.detectMarkers(gray, self.aruco_dict, parameters = self.aruco_parameters))
		# corners, ids, rejected = cv2.aruco.detectMarkers(gray, self.aruco_dict, self.aruco_parameters)
		# # self.aruco_detector.detectMarkers(gray)
		if ids is not None:
			# self.get_logger().info(f"corners: {corners}, ids: {ids}")
			
			for tag in range(len(ids)):
				# msg = ID()
				id = ids[tag]
				# self.get_logger().info(f"id: {id[0]}")
				# msg.id = ids[tag[0]]
				# self.get_logger().info(f"tag: {tag}")
				# self.get_logger().info(f"corners: {corners[tag][0]}")
				# self.get_logger().info(f"average corner x: {np.average(corners[tag][0, :])}")
				corners = np.array(corners) # top left, top right, bottom right, bottom left
				# self.get_logger().info(f"corners array shape: {corners.shape}")
				center = (np.average(corners[tag, 0, :, 0]), np.average(corners[tag, 0, :, 1]))
				# self.get_logger().info(f"center: {center}")

				cv2.circle(image, (int(center[0]), int(center[1])), 5, (0, 255, 0), -1)

				# find middle point between top left and top right
				middle_top = ((corners[tag, 0, 0, 0] + corners[tag, 0, 1, 0]) / 2, (corners[tag, 0, 0, 1] + corners[tag, 0, 1, 1]) / 2)
				# draw line from center to middle_top
				cv2.line(image, (int(center[0]), int(center[1])), (int(middle_top[0]), int(middle_top[1])), (255, 0, 0), 2)

				# get angle of tag
				dx = middle_top[0] - center[0]
				dy = middle_top[1] - center[1]
				angle = -1*np.arctan2(dy, dx)
				self.get_logger().info(f"angle: {angle}")
				

				msg = ID()
				msg.id = int(id[0])
				msg.tag.pose.position.x = float(center[0])
				msg.tag.pose.position.y = float(center[1])
				msg.tag.pose.position.z = 0.0
				w, x, y, z = euler_to_quaternion(0, 0, angle)
				msg.tag.pose.orientation.x = float(x)
				msg.tag.pose.orientation.y = float(y)
				msg.tag.pose.orientation.z = float(z)
				msg.tag.pose.orientation.w = float(w)
				self.pub_id.publish(msg)
				self.get_logger().info(f"Published tag ID: {msg.id}, center: ({msg.tag.pose.position.x}, {msg.tag.pose.position.y})")

		cv2.imshow("Tag Identification", image)
		cv2.waitKey(1)

def euler_to_quaternion(roll, pitch, yaw):

    cr = np.cos(roll * 0.5)
    sr = np.sin(roll * 0.5)
    cp = np.cos(pitch * 0.5)
    sp = np.sin(pitch * 0.5)
    cy = np.cos(yaw * 0.5)
    sy = np.sin(yaw * 0.5)

    w = cr * cp * cy + sr * sp * sy
    x = sr * cp * cy - cr * sp * sy
    y = cr * sp * cy + sr * cp * sy
    z = cr * cp * sy - sr * sp * cy

    return [w,x,y,z]

def main(args=None):
	rclpy.init(args=args)
	node = TagIdentifier()
	node.get_logger().info("TagIdentifier started")

	try:
		rclpy.spin(node)
	except KeyboardInterrupt:
		node.get_logger().info("KeyboardInterrupt")
	except Exception as e:
		node.get_logger().error(f'Unhandled exception: {e}')
	finally:
		node.get_logger().info("TagIdentifier shutting down")
		node.destroy_node()
		if rclpy.ok():
			
			rclpy.shutdown()

if __name__ == "__main__":
	main()