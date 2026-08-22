

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
import numpy as np
from std_msgs.msg import Float64
import paho.mqtt.client as mqtt
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy


# MQTT setup
MQTT_BROKER = "localhost"  # replace with your broker IP
MQTT_PORT = 1883

class MQTTPublisher(Node):
	'''
	ROS2 node that subscribes to thruster commands and publishes them to an MQTT topic.
	Thruster command topics:
	- flippy/thrusters/front_right/thrust
	- flippy/thrusters/front_left/thrust
	- flippy/thrusters/back_right/thrust
	- flippy/thrusters/back_left/thrust
	
	MQTT topic:
	- thrusters: comma-separated string of thruster values in order FR, FL, BR, BL
	
	Thruster command values are expected to be in the range -100 to 100, where:
	- For front right (FR): positive is to the right, negative is to the left
	- For front left (FL): positive is to the left, negative is to the right
	- For back right (BR): positive is forward, negative is backward
	- For back left (BL): positive is forward, negative is backward
	
	The node also clips thruster command values to the range -100 to 100 and converts them to a PWM range of 1500 +/- 100.
	
	'''
	def __init__(self):

		super().__init__('mqtt_publisher')

		qos_profile = QoSProfile(
			reliability=ReliabilityPolicy.RELIABLE,
			durability=DurabilityPolicy.VOLATILE,  # Or TRANSIENT_LOCAL if needed
			depth=10  # Queue depth
		)
		
		# Subscriber # OLD lambda msg: self.ros_to_mqtt(msg, "front_right")
		self.create_subscription(Float64, "flippy/thrusters/front_right/thrust", lambda msg: self.update_thruster(msg, 0), qos_profile)
		self.create_subscription(Float64, "flippy/thrusters/front_left/thrust", lambda msg: self.update_thruster(msg, 1), qos_profile)
		self.create_subscription(Float64, "flippy/thrusters/back_right/thrust", lambda msg: self.update_thruster(msg, 2), qos_profile)
		self.create_subscription(Float64, "flippy/thrusters/back_left/thrust", lambda msg: self.update_thruster(msg, 3), qos_profile)
		
        # MQTT Client
		self.mqtt_client = mqtt.Client()
		self.mqtt_client.connect(MQTT_BROKER, MQTT_PORT, 60)
		self.mqtt_client.loop_start()
		
		self.thruster_values = [1500.0, 1500.0, 1500.0, 1500.0]  # FR, FL, BR, BL
		
		self.timer = self.create_timer(0.05, self.publish_thrusters) # 20Hz
		
		
	def update_thruster(self, msg, idx):
		'''
		Checks for too large values and clips them, then updates the thruster value in the list.
		Also flips the sign for the left thrusters (idx 1 and 3)
			Positive for back two thrusters is forward
			Positive for FR is to the right
			Positive for FL is to the left
		'''

		# clip value between -100 and 100
		clipVal = 100.0
		if abs(msg.data) < 1000:
			if msg.data < -clipVal:
				msg.data = -clipVal
			elif msg.data > clipVal:
				msg.data = clipVal
			if idx in [0, 1, 3]: 
				msg.data = -msg.data
			self.thruster_values[idx] = 1500 + msg.data  # Assuming msg.data is in range -100 to 100
		else:
			if idx in [0, 1, 3]: 
				msg.data = abs((msg.data-1500) - 1500.0) # flip around 1500
			self.thruster_values[idx] = msg.data 
		
		
	def publish_thrusters(self):
		mqtt_message = ','.join([f'{val}' for val in self.thruster_values])
		self.mqtt_client.publish('thrusters', mqtt_message)


def main(args=None):
	rclpy.init(args=args)
	node = MQTTPublisher()
	node.get_logger().info("MQTTPublisher started")

	try:
		rclpy.spin(node)
	except KeyboardInterrupt:
		node.get_logger().info("KeyboardInterrupt")
	except Exception as e:
		node.get_logger().error(f'Unhandled exception: {e}')
	finally:
		node.get_logger().info("MQTTPublisher shutting down")
		node.mqtt_client.loop_stop()
		node.mqtt_client.disconnect()
		node.destroy_node()
		if rclpy.ok():
			
			rclpy.shutdown()

if __name__ == "__main__":
	main()
