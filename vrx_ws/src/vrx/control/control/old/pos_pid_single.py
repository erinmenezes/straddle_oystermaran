

from copy import error
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped, Twist
import numpy as np
from std_msgs.msg import Float64
from tf2_msgs.msg import TFMessage
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

class Pos_PID(Node):
	def __init__(self):

		super().__init__('pos_pid')

		self.declare_parameter('isFourThruster', True)
		self.isFourThruster = self.get_parameter('isFourThruster').get_parameter_value().bool_value

		qos_profile = QoSProfile(
			reliability=ReliabilityPolicy.RELIABLE,
			durability=DurabilityPolicy.VOLATILE,  # Or TRANSIENT_LOCAL if needed
			depth=10  # Queue depth
		)

		# Subscriber
		self.create_subscription(TFMessage, "/model/flippy/pose", self.pose_callback, qos_profile_sensor_data)
		self.create_subscription(TFMessage, "/model/basket1/pose", self.basket_callback, qos_profile)

		# Publisher
		self.pub_rightBack = self.create_publisher(Float64, "flippy/thrusters/back_right/thrust", qos_profile)
		self.pub_leftBack = self.create_publisher(Float64, "flippy/thrusters/back_left/thrust", qos_profile)
		self.pub_rightFront = self.create_publisher(Float64, "flippy/thrusters/front_right/thrust", qos_profile)
		self.pub_leftFront = self.create_publisher(Float64, "flippy/thrusters/front_left/thrust", qos_profile)

		self.prev_error_yaw = 0.0
		self.prev_error_surge = 0.0
		self.prev_error_sway = 0.0
		self.dt = 0
		self.last_t = 0
		# self.speed = 40

		self.kp_surge = 15.0
		self.ki_surge = 0.5
		self.kd_surge = 20.0

		self.kp_yaw = 5.0
		self.ki_yaw = 0.0
		self.kd_yaw = 1.0

		self.kp_sway = 10.0
		self.ki_sway = 0.0
		self.kd_sway = 5.0

		self.control_forces_surge = 0.0
		self.control_forces_yaw = 0.0

		self.poseFound = False
		self.basketFound = False

		self.pidPrintCount = 0

		self.prev_x = 0.0
		self.prev_yaw = 0.0

		self.l = 0.61  # front thruster moment arm
		self.d = 0.4572  # back thruster moment arm

	def basket_callback(self, msg):
		# self.get_logger().info("Basket detected")
		translation = msg.transforms[0].transform.translation
		quaternion = msg.transforms[0].transform.rotation
		_, _, yaw = quaternion_to_euler(quaternion.w, quaternion.x, quaternion.y, quaternion.z)
		self.basket_pos = (translation.x, translation.y, yaw)
		# self.get_logger().info(f"at {self.basket_pos}")
		self.basketFound = True


	def pose_callback(self, msg):
		self.poseFound = True
		# self.get_logger().info("Flippy pose received")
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
		t = msg.transforms[0].header.stamp.sec + msg.transforms[0].header.stamp.nanosec * 10**(-9)
		self.dt = t - self.last_t
		self.last_t = t

		# self.surge_speed = (self.x - self.prev_x) / self.dt
		# self.prev_x = self.x

		# self.yaw_speed = (self.yaw - self.prev_yaw) / self.dt
		# self.prev_yaw = self.yaw

		self.flippy_pos = (self.x, self.y, self.yaw - np.pi/2)  # offset adjusts for vehicle's extra rotated frame (-pi/2 so x-axis is forward on vehicle )

		self.k_turn()

		# self.control_forces_yaw, self.control_forces_surge = self.pid()
		# self.move(self.control_forces_yaw, self.control_forces_surge)


	def k_turn(self):
		# require both pose and basket to be available
		if not self.basketFound or not self.poseFound:
			return False

		# Vector from robot to basket in world frame
		dx = self.basket_pos[0] - self.flippy_pos[0]
		dy = self.basket_pos[1] - self.flippy_pos[1]

		# Rotate into robot frame using the true world yaw (self.yaw)
		relative_x = dx * np.cos(self.flippy_pos[2]) + dy * np.sin(self.flippy_pos[2])
		relative_y = dx * -1 * np.sin(self.flippy_pos[2]) + dy * np.cos(self.flippy_pos[2])

		distance = np.sqrt(relative_x**2 + relative_y**2)

		# Angle to the basket in robot frame (robot forward is +x)
		angle_to_basket = np.arctan2(relative_y, relative_x)

		# angle error already relative to robot's heading, normalize to [-pi, pi]
		angle_diff = (angle_to_basket + np.pi) % (2 * np.pi) - np.pi

		if self.pidPrintCount % 100 == 0:
			self.get_logger().info(f"Distance to basket: {distance:.3f}, \nAngle to basket: {angle_to_basket:.3f}, Angle diff: {angle_diff:.3f}, \nRobot yaw: {self.flippy_pos[2]:.3f}, \nBasket yaw: {self.basket_pos[2]:.3f}, \nRelative pos: {relative_x:.3f}, {relative_y:.3f}")

		# If the angle error is significant, rotate in place (proportional yaw command)
		angle_threshold = 0.1  # radians
		if np.abs(angle_diff) > angle_threshold:
			# proportional control for turn speed, clipped to reasonable limits
			k_turn = 5.0
			turn_speed = float(np.clip(k_turn * angle_diff, -20.0, 20.0))
			# command yaw only (no forward surge)
			self.move(turn_speed, 0.0)
			return True

		# aligned enough: use PID to approach
		self.control_forces_yaw, self.control_forces_surge = self.pid()
		self.move(self.control_forces_yaw, self.control_forces_surge)
		return False

	def pid(self):
		if not self.basketFound:
			return 0.0, 0.0
		
		# error_yaw = self.basket_pos[2] - self.flippy_pos[2]
		# error_surge = self.basket_pos[0] - self.flippy_pos[0]
		# error_sway = self.basket_pos[1] - self.flippy_pos[1]

		dx = self.basket_pos[0] - self.flippy_pos[0]
		dy = self.basket_pos[1] - self.flippy_pos[1]

		# Rotate into robot frame using the true world yaw (self.yaw)
		relative_x = dx * np.cos(self.flippy_pos[2]) + dy * np.sin(self.flippy_pos[2])
		relative_y = dx * -1 * np.sin(self.flippy_pos[2]) + dy * np.cos(self.flippy_pos[2])

		error_surge = relative_x
		error_sway = relative_y
		error_yaw = normalize_angle(self.basket_pos[2] - self.flippy_pos[2])

		
		self.dt = max(self.dt, 1e-6)  # prevent division by zero

		P_yaw = self.kp_yaw * error_yaw
		P_surge = self.kp_surge * error_surge
		P_sway = self.kp_sway * error_sway
		I_yaw = self.ki_yaw * error_yaw * self.dt
		I_surge = self.ki_surge * error_surge * self.dt
		I_sway = self.ki_sway * error_sway * self.dt
		D_yaw = self.kd_yaw * (error_yaw - self.prev_error_yaw) / self.dt
		D_surge = self.kd_surge * (error_surge - self.prev_error_surge) / self.dt
		D_sway = self.kd_sway * (error_sway - self.prev_error_sway) / self.dt

		control_forces_yaw = P_yaw + I_yaw + D_yaw
		control_forces_surge = P_surge + I_surge + D_surge
	
		# u_yaw = np.array([-control_forces_yaw, control_forces_yaw])/(2*self.l)  # FR, FL
		# u_surge = np.array([control_forces_surge/2, control_forces_surge/2])

		if self.pidPrintCount % 200 == 0:
			self.get_logger().info(f"\n error: {error_yaw, error_surge} \n control forces: {control_forces_yaw, control_forces_surge} \n P: {P_surge} \n I: {I_surge} \n D: {D_surge}")
		self.pidPrintCount += 1
		self.prev_error_yaw = error_yaw
		self.prev_error_surge = error_surge
		self.prev_error_sway = error_sway

		return control_forces_yaw, control_forces_surge

	def move(self, control_forces_yaw, control_forces_surge):

		if self.isFourThruster:
			# self.get_logger().info("Using four thrusters")
			# FR, FL, BR, BL
			u_yaw = np.array([-control_forces_yaw, control_forces_yaw])/(2*self.l)  # FR, FL
			u_surge = np.array([control_forces_surge/2, control_forces_surge/2])  # BR, BL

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
		else:
			# BR, BL
			surge_weight = 0.2
			u_surge = np.array([control_forces_surge/2, control_forces_surge/2]) * surge_weight + np.array([control_forces_yaw/(2*self.d), -control_forces_yaw/(2*self.d)]) * (1 - surge_weight)
			
			back_right_speed_msg = Float64()
			back_left_speed_msg = Float64()

			back_right_speed_msg.data = float(u_surge[0])
			back_left_speed_msg.data = float(u_surge[1])

			self.pub_rightBack.publish(back_right_speed_msg)
			self.pub_leftBack.publish(back_left_speed_msg)
		
		
def normalize_angle(angle):
	"""Normalize angle to be within [-pi, pi]."""
	return (angle + np.pi) % (2 * np.pi) - np.pi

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
# def quaternion_to_euler(w, x, y, z):

# 	sinr_cosp = 2 * (w * x + y * z)
# 	cosr_cosp = 1 - 2 * (x * x + y * y)
# 	roll = np.arctan2(sinr_cosp, cosr_cosp)

# 	sinp = np.sqrt(1 + 2 * (w * y - x * z))
# 	cosp = np.sqrt(1 - 2 * (w * y - x * z))
# 	pitch = 2 * np.arctan2(sinp, cosp) - np.pi / 2

# 	siny_cosp = 2 * (w * z + x * y)
# 	cosy_cosp = 1 - 2 * (y * y + z * z)
# 	yaw = np.arctan2(siny_cosp, cosy_cosp)

# 	return [roll, pitch, yaw]


def quaternion_to_euler(w, x, y, z):
	"""Standard quaternion -> roll, pitch, yaw"""
	sinr_cosp = 2.0 * (w * x + y * z)
	cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
	roll = np.arctan2(sinr_cosp, cosr_cosp)

	sinp = 2.0 * (w * y - z * x)
	if abs(sinp) >= 1.0:
		pitch = np.copysign(np.pi / 2.0, sinp)
	else:
		pitch = np.arcsin(sinp)
	siny_cosp = 2.0 * (w * z + x * y)
	cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
	yaw = np.arctan2(siny_cosp, cosy_cosp)
	return [roll, pitch, yaw]


def main(args=None):
	rclpy.init(args=args)
	node = Pos_PID()
	node.get_logger().info("Pos_PID started")

	try:
		rclpy.spin(node)
	except KeyboardInterrupt:
		node.get_logger().info("KeyboardInterrupt")
	except Exception as e:
		node.get_logger().error(f'Unhandled exception: {e}')
	finally:
		node.get_logger().info("Pos_PID shutting down")
		node.destroy_node()
		if rclpy.ok():
			
			rclpy.shutdown()

if __name__ == "__main__":
	main()
