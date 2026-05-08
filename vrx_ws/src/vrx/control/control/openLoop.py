

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
import numpy as np
from std_msgs.msg import Float64
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

class OpenLoop(Node):
	def __init__(self):
	
		super().__init__('open_loop')

		qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,  # Or TRANSIENT_LOCAL if needed
            depth=10  # Queue depth
        )
		
		# Publisher
		self.pub_rightBack = self.create_publisher(Float64, "flippy/thrusters/back_right/thrust", qos_profile)
		self.pub_leftBack = self.create_publisher(Float64, "flippy/thrusters/back_left/thrust", qos_profile)
		self.pub_rightFront = self.create_publisher(Float64, "flippy/thrusters/front_right/thrust", qos_profile)
		self.pub_leftFront = self.create_publisher(Float64, "flippy/thrusters/front_left/thrust", qos_profile)	

		right_b_thrust_msg = Float64()
		left_b_thrust_msg = Float64()
		right_f_thrust_msg = Float64()
		left_f_thrust_msg = Float64()

		right_b_thrust_msg.data = 0.0
		left_b_thrust_msg.data = 0.0
		right_f_thrust_msg.data = 0.0
		left_f_thrust_msg.data = 50.0

		self.pub_rightBack.publish(right_b_thrust_msg)
		self.pub_leftBack.publish(left_b_thrust_msg)	
		self.pub_rightFront.publish(right_f_thrust_msg)
		self.pub_leftFront.publish(left_f_thrust_msg)	


def main(args=None):
	rclpy.init(args=args)
	node = OpenLoop()
	node.get_logger().info("OpenLoop started")

	try:
		rclpy.spin(node)
	except KeyboardInterrupt:
		node.get_logger().info("KeyboardInterrupt")
	except Exception as e:
		node.get_logger().error(f'Unhandled exception: {e}')
	finally:
		node.get_logger().info("OpenLoop shutting down")
		node.destroy_node()
		if rclpy.ok():
			
			rclpy.shutdown()

if __name__ == "__main__":
	main()
