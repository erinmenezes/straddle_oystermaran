

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
import numpy as np
from tf2_msgs.msg import TFMessage
from geometry_msgs.msg import TransformStamped, Transform, Vector3, Quaternion
from std_msgs.msg import Float64

import matplotlib.pyplot as plt
from scipy.signal import find_peaks
from scipy.optimize import curve_fit


class PlotThruster(Node):
	def __init__(self):
	
		super().__init__('plot_thruster')

		# Subscriber
		self.create_subscription(Float64, "/flippy/thrusters/back_left/thrust", self.bl_thrust_callback, qos_profile_sensor_data)
		self.create_subscription(Float64, "/flippy/thrusters/back_right/thrust", self.br_thrust_callback, qos_profile_sensor_data)
		self.create_subscription(Float64, "/flippy/thrusters/front_left/thrust", self.fl_thrust_callback, qos_profile_sensor_data)
		self.create_subscription(Float64, "/flippy/thrusters/front_right/thrust", self.fr_thrust_callback, qos_profile_sensor_data)
		self.thrust_data = {
			'back_left': [],
			'back_right': [],
			'front_left': [],
			'front_right': []
		}

	def update_thruster(self, msg, idx):
		# clip value between -100 and 100
		if abs(msg.data) < 1000:
			if msg.data < -100:
				msg.data = -100.0
			elif msg.data > 100:
				msg.data = 100.0
			if idx in [0,1,3]:  # Invert corresponding thrusters to match with physical setup
				msg.data = -msg.data
			return msg.data + 1500  # Assuming msg.data is in range -100 to 100
		return msg.data
		
	def bl_thrust_callback(self, msg):
		self.thrust_data['back_left'].append(self.update_thruster(msg, 0))
	def br_thrust_callback(self, msg):
		self.thrust_data['back_right'].append(self.update_thruster(msg, 1))
	def fl_thrust_callback(self, msg):
		self.thrust_data['front_left'].append(self.update_thruster(msg, 2))
	def fr_thrust_callback(self, msg):
		self.thrust_data['front_right'].append(self.update_thruster(msg, 3))

	def plotting(self):
		plt.figure()
		plt.plot(self.thrust_data['back_left'], label='Back Left Thruster')
		plt.plot(self.thrust_data['back_right'], label='Back Right Thruster')
		plt.plot(self.thrust_data['front_left'], label='Front Left Thruster')
		plt.plot(self.thrust_data['front_right'], label='Front Right Thruster')
		plt.title('Thruster Outputs Over Time')
		plt.xlabel('Time (arbitrary units)')
		plt.ylabel('Thrust Output')
		plt.legend()
		plt.grid()
		plt.show()
		
	

def main(args=None):
	rclpy.init(args=args)
	node = PlotThruster()
	node.get_logger().info("PlotThruster started")

	try:
		rclpy.spin(node)
	except KeyboardInterrupt:
		node.get_logger().info("KeyboardInterrupt")
	except Exception as e:
		node.get_logger().error(f'Unhandled exception: {e}')
	finally:
		node.get_logger().info("PlotThruster shutting down")
		node.plotting()


		node.destroy_node()
		if rclpy.ok():
			
			rclpy.shutdown()

if __name__ == "__main__":
	main()