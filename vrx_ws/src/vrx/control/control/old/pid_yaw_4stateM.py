

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
import numpy as np
from std_msgs.msg import Float64, String
from tf2_msgs.msg import TFMessage
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped, Twist


class PID_Yaw_4SM(Node):
	def __init__(self):

		super().__init__('pid_yaw_4sm')

		qos_profile = QoSProfile(
			reliability=ReliabilityPolicy.RELIABLE,
			durability=DurabilityPolicy.VOLATILE,  # Or TRANSIENT_LOCAL if needed
			depth=10  # Queue depth
		)

		# Subscriber
		self.create_subscription(TFMessage, "/model/flippy/pose", self.pose_callback, qos_profile_sensor_data)
		self.path_sub = self.create_subscription(Path, '/reference_path', self.path_callback, qos_profile_sensor_data)
		self.state_sub = self.create_subscription(String, '/state', self.state_callback, qos_profile_sensor_data)

		# Publisher
		self.pub_rightBack = self.create_publisher(Float64, "flippy/thrusters/back_right/thrust", qos_profile)
		self.pub_leftBack = self.create_publisher(Float64, "flippy/thrusters/back_left/thrust", qos_profile)
		self.pub_rightFront = self.create_publisher(Float64, "flippy/thrusters/front_right/thrust", qos_profile)
		self.pub_leftFront = self.create_publisher(Float64, "flippy/thrusters/front_left/thrust", qos_profile)

		self.pub_goal = self.create_publisher(PoseStamped, '/goal_pose', qos_profile_sensor_data)
		self.pub_yaw = self.create_publisher(Float64, '/yaw_error', qos_profile_sensor_data)


		self.prev_error = 0.0
		self.dt = 0
		self.last_t = 0
		# self.speed = 40

		self.kp = 10.0
		self.ki = 0.0
		self.kd = 10.0

		self.poseFound = False

		self.pidPrintCount = 0

		self.i = 0.0  # integral term


		self.l = 0.61  # half the width of the vehicle
		self.d = 0.4572  # half the length of the vehicle

		self.length_path = 0 # length of the path
		self.points_traveled = 0  # number of points traveled along the path
		self.path = np.array([])

		self.waitingFlag = False  # flag to indicate if waiting at a point
		self.current_state = None

		self.get_logger().info("PID_Yaw_4SM initialized")

	
	def state_callback(self, msg: String):
		if msg.data != self.current_state:
			self.get_logger().info(f"Current state: {self.current_state}")
		self.current_state = msg.data 

	def path_callback(self, msg: Path):
		if msg is None or not msg.poses or len(msg.poses) < 2:
			self.path = None
			return

		pts = []
		for p in msg.poses:
			q = p.pose.orientation
			_, _, yaw = quaternion_to_euler(q.w, q.x, q.y, q.z)
			pts.append([p.pose.position.x, p.pose.position.y, yaw])

		self.path = np.array(pts) 
		yaws = self.path[:, 2]
		yaws_unwrapped = np.unwrap(yaws)
		self.path = np.column_stack((self.path[:, :2], yaws_unwrapped))
		self.length_path = np.shape(pts)[0]


	def pose_callback(self, msg):
		if self.current_state is None or self.current_state != "PRE-ALIGN":
			return
		self.poseFound = True
		translation = msg.transforms[0].transform.translation
		quaternion = msg.transforms[0].transform.rotation
		x_quat = quaternion.x
		y_quat = quaternion.y
		z_quat = quaternion.z
		w_quat = quaternion.w
		self.roll, self.pitch, self.yaw = quaternion_to_euler(w_quat, x_quat, y_quat, z_quat)
		self.flippy_pos = [translation.x, translation.y, self.yaw - np.pi/2]  # offset adjusts for vehicle's extra rotated frame (-pi/2 so x-axis is forward on vehicle )
		t = msg.transforms[0].header.stamp.sec + msg.transforms[0].header.stamp.nanosec * 10**(-9)
		self.dt = t - self.last_t
		self.last_t = t

		self.pidPrintCount += 1

		goal_point = self.path[self.points_traveled] if self.length_path > 0 else None

		if goal_point is not None:
			self.basket_pos = goal_point
			self.basketFound = True

			self.pub_goal.publish(PoseStamped(
				header=msg.transforms[0].header,
				pose=PoseStamped().pose.__class__(
					position=PoseStamped().pose.position.__class__(x=self.basket_pos[0], y=self.basket_pos[1], z=0.0),
					orientation=PoseStamped().pose.orientation.__class__(  # yaw to quaternion
						w=euler_to_quaternion(0, 0, self.basket_pos[2])[0],
						x=euler_to_quaternion(0, 0, self.basket_pos[2])[1],
						y=euler_to_quaternion(0, 0, self.basket_pos[2])[2],
						z=euler_to_quaternion(0, 0, self.basket_pos[2])[3],
					)
				)
			))
			yaw_error = normalize_angle(self.basket_pos[2] - self.flippy_pos[2])
			yaw_error_msg = Float64()
			yaw_error_msg.data = yaw_error
			self.pub_yaw.publish(yaw_error_msg)
						
			# distance_to_goal = np.linalg.norm(np.array([self.basket_pos[0] - self.flippy_pos[0], self.basket_pos[1] - self.flippy_pos[1]]))
			# if self.pidPrintCount % 50 == 0:
			# 	self.get_logger().info(f"Distance to goal point {self.points_traveled}: {np.round(distance_to_goal,3)} meters")

			if abs(yaw_error) < 0.1:  # threshold to consider the point reached
				if not self.waitingFlag: # first time reaching the point
					self.get_logger().info(f"Reached point {self.points_traveled}, stabilizing...")
					self.currentPrintCount = self.pidPrintCount
					self.waitingFlag = True
				if self.pidPrintCount - self.currentPrintCount < 1500: # wait for 3000 cycles (~30 seconds at 100Hz)
					if self.pidPrintCount % 100 == 0:
						self.get_logger().info(f"Waiting at point {self.points_traveled} for stabilization: {self.pidPrintCount - self.currentPrintCount}/3000")
					self.move(0) # hold position
				else: # after waiting, move to next point
					self.points_traveled += 1
					self.waitingFlag = False
					self.get_logger().info(f"Moving to next point: {self.points_traveled}/{self.length_path}")
				
				if self.points_traveled >= self.length_path: # all points traveled
					self.get_logger().info("Reached final point, stopping.")
					self.points_traveled = self.length_path - 1  # stay at last point
			else: # not yet reached the point
				self.waitingFlag = False
				control_forces_yaw = self.pid()
				self.move(control_forces_yaw)
		

	def pid(self):
		# PID controller for yaw angle
		error_yaw = normalize_angle(self.basket_pos[2] - self.flippy_pos[2])
		
		self.dt = max(self.dt, 1e-6)  # prevent division by zero

		self.i += error_yaw * self.dt
		# clamp integrator
		self.i = np.clip(self.i, -10.0, 10.0)
		P = self.kp * error_yaw
		I = self.i * self.ki 
		D = self.kd * (error_yaw - self.prev_error) / self.dt

		control_forces = P + I + D
		
		if self.pidPrintCount % 100 == 0:
			self.get_logger().info(f"\n error: {error_yaw} \n control forces: {control_forces} ")

		self.prev_error = error_yaw

		return control_forces

	def move(self, forces_yaw):
		# front_right_speed_msg = Float64()
		# front_left_speed_msg = Float64()
		back_right_speed_msg = Float64()
		back_left_speed_msg = Float64()

		# front_right_speed_msg.data = float(speeds[0])
		# front_left_speed_msg.data = float(speeds[1])
		back_right_speed_msg.data = float(forces_yaw/2) 
		back_left_speed_msg.data = float(-forces_yaw/2) # opposite direction for yaw control


		# self.pub_rightFront.publish(front_right_speed_msg)
		# self.pub_leftFront.publish(front_left_speed_msg)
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
	node = 	PID_Yaw_4SM()
	node.get_logger().info("PID_Yaw_4SM started")

	try:
		rclpy.spin(node)
	except KeyboardInterrupt:
		node.get_logger().info("KeyboardInterrupt")
	except Exception as e:
		node.get_logger().error(f'Unhandled exception: {e}')
	finally:
		node.get_logger().info("PID_Yaw_4SM shutting down")
		node.destroy_node()
		if rclpy.ok():
			
			rclpy.shutdown()

if __name__ == "__main__":
	main()
