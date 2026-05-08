import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
import cv2
from cv_bridge import CvBridge
import numpy as np


class TagTracker(Node):
	"""
		Node that takes in positions of tags from tag identifier and creates tracks of each tag 

	"""
	def __init__(self):
	
		super().__init__('tag_tracker')

		# Subscriber
		self.create_subscription(Image, "/video_feed", self.image_callback, qos_profile_sensor_data)

		# Publisher
		self.pub_id = self.create_publisher(Image, "/tag_id", qos_profile_sensor_data)

		self.cv_bridge = CvBridge()

		self.aruco_dict = cv2.aruco.Dictionary_get(cv2.aruco.DICT_6X6_250)
		self.aruco_parameters = cv2.aruco.DetectorParameters_create()
	
	def image_callback(self, img_msg):
		image = self.cv_bridge.imgmsg_to_cv2(img_msg)
		gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
		corners, ids, rejectedCandidates = cv2.aruco.detectMarkers(gray, self.aruco_dict, parameters=self.aruco_parameters)
		# self.get_logger().info(cv2.aruco.detectMarkers(gray, self.aruco_dict, parameters = self.aruco_parameters))
		# corners, ids, rejected = cv2.aruco.detectMarkers(gray, self.aruco_dict, self.aruco_parameters)
		# # self.aruco_detector.detectMarkers(gray)
		if ids is not None:
			self.get_logger().info(f"corners: {corners}, ids: {ids}")


def main(args=None):
	rclpy.init(args=args)
	node = TagTracker()
	node.get_logger().info("TagTracker started")

	try:
		rclpy.spin(node)
	except KeyboardInterrupt:
		node.get_logger().info("KeyboardInterrupt")
	except Exception as e:
		node.get_logger().error(f'Unhandled exception: {e}')
	finally:
		node.get_logger().info("TagTracker shutting down")
		node.destroy_node()
		if rclpy.ok():
			
			rclpy.shutdown()

if __name__ == "__main__":
	main()