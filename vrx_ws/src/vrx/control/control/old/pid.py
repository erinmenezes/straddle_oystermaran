

from copy import error
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
import numpy as np
from std_msgs.msg import Float64
from tf2_msgs.msg import TFMessage
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

class PID(Node):
	def __init__(self):

		super().__init__('pid')

		qos_profile = QoSProfile(
			reliability=ReliabilityPolicy.RELIABLE,
			durability=DurabilityPolicy.VOLATILE,  # Or TRANSIENT_LOCAL if needed
			depth=10  # Queue depth
		)

		# Subscriber
		self.create_subscription(TFMessage, "/model/flippy/pose", self.pose_callback, qos_profile_sensor_data)
		self.create_subscription(TFMessage, "/reference_pose", self.reference_callback, qos_profile_sensor_data)

		# Publisher
		self.pub_rightBack = self.create_publisher(Float64, "flippy/thrusters/back_right/thrust", qos_profile)
		self.pub_leftBack = self.create_publisher(Float64, "flippy/thrusters/back_left/thrust", qos_profile)
		self.pub_rightFront = self.create_publisher(Float64, "flippy/thrusters/front_right/thrust", qos_profile)
		self.pub_leftFront = self.create_publisher(Float64, "flippy/thrusters/front_left/thrust", qos_profile)

		self.prev_error_yaw = 0.0
		self.prev_error_surge = 0.0
		self.dt = 0
		self.last_t = 0
		# self.speed = 40

		self.kp = 10.0
		self.ki = 0.0
		self.kd = 10.0

		self.poseFound = False

		self.pidPrintCount = 0


		self.l = 0.61  # half the width of the vehicle
		self.d = 0.4572  # half the length of the vehicle
		# self.thruster_allocation = np.array([[0, 0, 1, 1],
		# 							  		[1, -1, 0, 0],
		# 							  		[l, -l, -d, d]])
		
		# self.thruster_allocation = np.array([[1, 1],
		# 							  		[0, 0],
		# 							  		[-self.d, self.d]])
		# self.thruster_allocation_inv = self.thruster_allocation.T @ np.linalg.inv(self.thruster_allocation @ self.thruster_allocation.T)

	def reference_callback(self, msg):
		if self.poseFound:
			translation = msg.transforms[0].transform.translation
			self.ref_x = translation.x
			self.ref_y = translation.y
			self.ref_z = translation.z
			
			quaternion = msg.transforms[0].transform.rotation
			x_quat = quaternion.x
			y_quat = quaternion.y
			z_quat = quaternion.z
			w_quat = quaternion.w
			self.ref_roll, self.ref_pitch, self.ref_yaw = quaternion_to_euler(w_quat, x_quat, y_quat, z_quat)

			# self.get_logger().info(f"\n reference translation: {self.ref_x, self.ref_y, self.ref_z} \n reference rotation: {self.ref_roll, self.ref_pitch, self.ref_yaw}")

			self.u_yaw, self.u_surge = self.pid()
			self.move(self.u_yaw, self.u_surge)


	def pose_callback(self, msg):
		self.poseFound = True
		translation = msg.transforms[0].transform.translation
		self.x = translation.x
		self.y = translation.y
		self.z = translation.z
		
		quaternion = msg.transforms[0].transform.rotation
		x_quat = quaternion.x
		y_quat = quaternion.y
		z_quat = quaternion.z
		w_quat = quaternion.w
		self.roll, self.pitch, self.yaw = quaternion_to_euler(w_quat, x_quat, y_quat, z_quat)
		t  = msg.transforms[0].header.stamp.sec + msg.transforms[0].header.stamp.nanosec * 10**(-9)
		self.dt = t - self.last_t
		self.last_t = t
		
		# self.get_logger().info(f"\n translation: {self.x, self.y, self.z} \n rotation: {self.roll, self.pitch, self.yaw}")

	def pid(self):
		# PID controller for yaw angle
		# error =  np.array([self.ref_x, self.ref_y, self.ref_yaw]) - np.array([self.x, self.y, self.yaw])# desired position is (0,0,0)

		# self.dt = max(self.dt, 1e-6)  # prevent division by zero

		# P = self.kp * error
		# I = self.ki * error * self.dt
		# D = self.kd * (error - self.prev_error) / self.dt

		# control_forces = P + I + D
		# # u = self.thruster_allocation_inv @ control_forces # FL, FR, BL, BR
		# u = np.array([self.d*control_forces[0] - control_forces[2], self.d*control_forces[0] + control_forces[2]])/(2*self.d)  # BR, BL

		# self.pidPrintCount += 1
		# if self.pidPrintCount % 10 == 0:
		# 	self.get_logger().info(f"\n error: {error} \n control forces: {control_forces} \n thruster commands: {u}")

		# self.prev_error = error






		error_yaw = self.ref_yaw - self.yaw
		error_surge = self.ref_x - self.x
		
		self.dt = max(self.dt, 1e-6)  # prevent division by zero

		P_yaw = self.kp * error_yaw
		P_surge = self.kp * error_surge
		I_yaw = self.ki * error_yaw * self.dt
		I_surge = self.ki * error_surge * self.dt
		D_yaw = self.kd * (error_yaw - self.prev_error_yaw) / self.dt
		D_surge = self.kd * (error_surge - self.prev_error_surge) / self.dt

		control_forces_yaw = P_yaw + I_yaw + D_yaw
		control_forces_surge = P_surge + I_surge + D_surge
		# u = self.thruster_allocation_inv @ control_forces # FL, FR, BL, BR
		# u = np.array([self.d*control_forces[0] - control_forces[2], self.d*control_forces[0] + control_forces[2]])/(2*self.d)  # BR, BL
		# u = np.array([control_forces, -control_forces])/(2*self.d)  # BR, BL
		u_yaw = np.array([-control_forces_yaw, control_forces_yaw])/(2*self.l)  # FR, FL
		u_surge = np.array([control_forces_surge/2, control_forces_surge/2])

		if self.pidPrintCount % 10 == 0:
			self.get_logger().info(f"\n error: {error_yaw, error_surge} \n control forces: {control_forces_yaw, control_forces_surge} \n thruster commands: {u_yaw, u_surge}")
		self.pidPrintCount += 1
		self.prev_error_yaw = error_yaw
		self.prev_error_surge = error_surge

		return u_yaw, u_surge

	def move(self, u_yaw, u_surge):
		front_right_speed_msg = Float64()
		front_left_speed_msg = Float64()
		back_right_speed_msg = Float64()
		back_left_speed_msg = Float64()

		front_right_speed_msg.data = float(u_yaw[0])
		front_left_speed_msg.data = float(u_yaw[1])
		back_right_speed_msg.data = float(u_surge[0])
		back_left_speed_msg.data = float(u_surge[1])

		self.pub_rightFront.publish(front_right_speed_msg)
		self.pub_leftFront.publish(front_left_speed_msg)
		self.pub_rightBack.publish(back_right_speed_msg)
		self.pub_leftBack.publish(back_left_speed_msg)
		


# helper function to convert from euler angles to quaternion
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

# helper function to convert from quaternion to euler angles
def quaternion_to_euler(w, x, y, z):

	sinr_cosp = 2 * (w * x + y * z)
	cosr_cosp = 1 - 2 * (x * x + y * y)
	roll = np.arctan2(sinr_cosp, cosr_cosp)

	sinp = np.sqrt(1 + 2 * (w * y - x * z))
	cosp = np.sqrt(1 - 2 * (w * y - x * z))
	pitch = 2 * np.arctan2(sinp, cosp) - np.pi / 2

	siny_cosp = 2 * (w * z + x * y)
	cosy_cosp = 1 - 2 * (y * y + z * z)
	yaw = np.arctan2(siny_cosp, cosy_cosp)

	return [roll, pitch, yaw]


def main(args=None):
	rclpy.init(args=args)
	node = PID()
	node.get_logger().info("PID started")

	try:
		rclpy.spin(node)
	except KeyboardInterrupt:
		node.get_logger().info("KeyboardInterrupt")
	except Exception as e:
		node.get_logger().error(f'Unhandled exception: {e}')
	finally:
		node.get_logger().info("PID shutting down")
		node.destroy_node()
		if rclpy.ok():
			
			rclpy.shutdown()

if __name__ == "__main__":
	main()
