import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
import cv2
from cv_bridge import CvBridge
import numpy as np


class VideoFeed(Node):
	"""
		Node that takes in video feed from a USB webcam to the RPi

		Publishes an Image message
	"""
	def __init__(self):
	
		super().__init__('video_feed')

		# Publisher
		self.pub_feed = self.create_publisher(Image, "/video_feed", qos_profile_sensor_data)
		self.timer = self.create_timer(0.1, self.image_callback)

		self.cam = cv2.VideoCapture(4)

		self.cv_bridge = CvBridge()

		self.count = 0
	
	def image_callback(self):
		ret, image = self.cam.read()
		if ret:
			image_msg = self.cv_bridge.cv2_to_imgmsg(image, encoding="bgr8")
			image_msg.header.stamp = self.get_clock().now().to_msg()
			# if self.count == 200:
			# 	cv2.imwrite("first_frame.jpg", image)
			# if self.count % 50 == 0:
			# 	self.get_logger().info(f"Published frame {self.count}")
			# self.count += 1
			self.pub_feed.publish(image_msg)

			# view image msg in rqt image view

def main(args=None):
	rclpy.init(args=args)
	
	try:
		node = VideoFeed()
		node.get_logger().info("VideoFeed started")
		rclpy.spin(node)
	except KeyboardInterrupt:
		node.get_logger().info("KeyboardInterrupt")
	except Exception as e:
		node.get_logger().error(f'Unhandled exception: {e}')
	finally:
		node.get_logger().info("VideoFeed shutting down")
		node.cam.release()
		node.destroy_node()
		if rclpy.ok():
			
			rclpy.shutdown()

if __name__ == "__main__":
	main()