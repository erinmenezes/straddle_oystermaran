import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
import cv2
from cv_bridge import CvBridge
import numpy as np


class Video(Node):
	"""
		Node that takes in video feed from a USB webcam

		Publishes an Image message
			Topic: /video
			Type: sensor_msgs/Image
		To View in rqt image view:
			- in terminal: run "rqt" and open rqt image view plugin
			- select /video topic

		To test/check camera in terminal
		- v4l2-ctl --list-devices
		- ffplay /dev/video5
	"""
	def __init__(self):
	
		super().__init__('video')

		## Publisher
		self.pub_feed = self.create_publisher(Image, "/video", qos_profile_sensor_data)
		self.timer = self.create_timer(0.1, self.image_callback)

		## Camera Set Up
		self.cam = cv2.VideoCapture('/dev/video4', cv2.CAP_V4L2) # sometimes video4, sometimes video5? 
		self.cam.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
		self.cam.set(cv2.CAP_PROP_FRAME_WIDTH, 3840) # 4k/high_res
		self.cam.set(cv2.CAP_PROP_FRAME_HEIGHT, 2160) # 4k/high_res
		width = self.cam.get(cv2.CAP_PROP_FRAME_WIDTH)
		height = self.cam.get(cv2.CAP_PROP_FRAME_HEIGHT)
		self.get_logger().info(f"Camera initialized with resolution {width}x{height}")

		self.cv_bridge = CvBridge()
	
	def image_callback(self):
		ret, image = self.cam.read()
		# cv2.imshow('image', image)
		if ret:
			image_msg = self.cv_bridge.cv2_to_imgmsg(image, encoding="bgr8")
			image_msg.header.stamp = self.get_clock().now().to_msg()
			self.pub_feed.publish(image_msg)

			# view image msg in rqt image view

def main(args=None):
	rclpy.init(args=args)
	
	try:
		node = Video()
		node.get_logger().info("Video started")
		rclpy.spin(node)
	except KeyboardInterrupt:
		node.get_logger().info("KeyboardInterrupt")
	except Exception as e:
		node.get_logger().error(f'Unhandled exception: {e}')
	finally:
		node.get_logger().info("Video shutting down")
		node.cam.release()
		node.destroy_node()
		if rclpy.ok():
			
			rclpy.shutdown()

if __name__ == "__main__":
	main()