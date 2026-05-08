

import cmd
from copy import error
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped, Twist, PoseArray
import numpy as np
from std_msgs.msg import Float64, String
from tf2_msgs.msg import TFMessage
from nav_msgs.msg import Path
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
import math

class ManualMini(Node):
	def __init__(self):

		super().__init__('mini_manual')

		self.declare_parameter('isFourThruster', True)
		self.isFourThruster = self.get_parameter('isFourThruster').get_parameter_value().bool_value

		qos_profile = QoSProfile(
			reliability=ReliabilityPolicy.RELIABLE,
			durability=DurabilityPolicy.VOLATILE,  # Or TRANSIENT_LOCAL if needed
			depth=10  # Queue depth
		)

		# Subscriber
		self.create_subscription(TFMessage, "/model/flippy/pose", self.pose_callback, qos_profile_sensor_data)
		self.path_sub = self.create_subscription(Path, '/reference_path', self.path_callback, qos_profile_sensor_data)
		# self.baskets_sub = self.create_subscription(Path, '/basket_positions', self.baskets_callback, qos_profile_sensor_data)
		self.baskets_sub = self.create_subscription(PoseArray, '/basket_positions', self.baskets_callback, qos_profile_sensor_data)
	
		self.pub_goal = self.create_publisher(PoseStamped, '/goal_pose', qos_profile)

		self.prev_error_yaw = 0.0
		self.prev_error_surge = 0.0
		self.prev_error_sway = 0.0
		self.dt = 0
		self.last_t = 0
		# self.speed = 40


		self.poseFound = False
		self.basketFound = False

		self.pidPrintCount = 0

		# self.l = 0.61  # front thruster moment arm
		# self.d = 0.4572  # back thruster moment arm


		self.dt_min = 0.1
		self.dt_max = 0.3

		# State
		self.current_pose = None            # numpy [x, y, yaw]
		self.path_xy = None                 # Nx2 array
		self.cum_s = None                   # N array of cumulative arc-lengths
		self.path_yaw_unwrapped = None      # N array of unwrapped yaws
		self.progress_s = 0.0               # monotonic progress along path (arc-length)
		self.current_target = None          # (x,y,yaw)

		self.flippy_vels = np.ones(30)
		self.prev_pose = np.array([0.0, 0.0])
		self.switchingVal = 1
		self.distance_to_target = np.array([0.0, 0.0])
		self.distances = np.ones(50)
		self.prev_distance = np.array([0.0, 0.0])   
		self.start_time = self.get_clock().now()

		self.length_path = 0 # length of the path
		self.points_traveled = 0  # number of points traveled along the path
		self.path = np.array([])
		self.baskets = np.array([])

		self.waitingFlag = False
		self.wait_start = None   # stores clock time when we first reached a goal point
		# self.current_state = "IDLE"

		self.averaging_step = 15
		self.prev_basket_poses = np.zeros((self.averaging_step, 18, 3))
		self.prev_path_poses = None
		self.prev_flippy_poses = np.zeros((self.averaging_step, 3))

		self.wiggle = True

		self.get_logger().info('Position PID Path Following node started')


	def path_callback(self, msg: Path):
		"""Preprocess Path: store XY, cumulative s, and yaw (unwrapped) for interpolation."""
		if msg is None or not msg.poses or len(msg.poses) < 2:
			self.path_xy = None
			self.cum_s = None
			self.path_yaw_unwrapped = None
			self.progress_s = 0.0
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

		if self.prev_path_poses is None:
			self.prev_path_poses = np.zeros((self.averaging_step, self.length_path, 3))

		self.prev_path_poses = np.roll(self.prev_path_poses, 1, axis=0)
		self.prev_path_poses[0] = self.path
		self.path = np.mean(self.prev_path_poses, axis=0) 



	def baskets_callback(self, msg: PoseArray):

		pts = []
		for p in msg.poses:
			q = p.orientation
			_, _, yaw = quaternion_to_euler(q.w, q.x, q.y, q.z)
			pts.append([p.position.x, p.position.y, yaw])

		self.baskets = np.array(pts) 
		yaws = self.baskets[:, 2]
		yaws_unwrapped = np.unwrap(yaws)
		self.baskets = np.column_stack((self.baskets[:, :2], yaws_unwrapped))

		# rolling average of past basket positions
		if self.baskets.size > 0:
			self.prev_basket_poses = np.roll(self.prev_basket_poses, 1, axis=0)
			self.prev_basket_poses[0] = self.baskets
			# Calculate the running average
			self.baskets = np.mean(self.prev_basket_poses, axis=0)


	def pose_callback(self, msg):
		# if self.current_state is None or self.current_state != "CENTERING":
		# 	return
		self.poseFound = True
		self.pidPrintCount += 1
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
		
		t = msg.transforms[0].header.stamp.sec + msg.transforms[0].header.stamp.nanosec * 1e-9
		if self.last_t == 0:
			raw_dt = 0.05
		else:
			raw_dt = t - self.last_t
		self.last_t = t
		self.dt = float(np.clip(raw_dt, self.dt_min, self.dt_max))

		self.flippy_pos = (self.x, self.y, normalize_angle(self.yaw))  # offset adjusts for vehicle's extra rotated frame (-pi/2 so x-axis is forward on vehicle )
		
		self.prev_flippy_poses = np.roll(self.prev_flippy_poses, 1, axis=0)
		self.prev_flippy_poses[0] = self.flippy_pos
		self.flippy_pos = np.mean(self.prev_flippy_poses, axis=0)

		self.flippy_vels = np.roll(self.flippy_vels, -1) # shift left
		self.flippy_vels[-1] = math.hypot(self.x - self.prev_pose[0], self.y - self.prev_pose[1])/((self.get_clock().now() - self.start_time).nanoseconds * 1e-9) # update last element
		self.prev_pose = np.array([self.x, self.y])
		self.start_time = self.get_clock().now()


		goal_point = self.path[self.points_traveled] if self.length_path > 0 else None

		if goal_point is not None:
			self.basket_pos = goal_point
			self.basketFound = True

			# self.get_logger().info("Found goal point")
			

			# create new time stamped PoseStamped message for goal
			goal = PoseStamped()
			# keep original frame_id, but set a fresh timestamp
			goal.header.frame_id = msg.transforms[0].header.frame_id
			goal.header.stamp = self.get_clock().now().to_msg()

			# set pose
			goal.pose.position.x = float(self.basket_pos[0])
			goal.pose.position.y = float(self.basket_pos[1])
			goal.pose.position.z = 0.0

			qw, qx, qy, qz = euler_to_quaternion(0.0, 0.0, float(self.basket_pos[2]))
			goal.pose.orientation.w = float(qw)
			goal.pose.orientation.x = float(qx)
			goal.pose.orientation.y = float(qy)
			goal.pose.orientation.z = float(qz)


			# self.get_logger().info("Publishing goal point")
			self.pub_goal.publish(goal)		


			for basket in self.baskets:
				if (abs(goal_point[0] - basket[0]) < 0.05 and abs(goal_point[1] - basket[1]) < 0.05  or self.points_traveled in [4, 7, 10, 13, 16, 19]): 
					self.toCenter = True
					waitTime = 20 # with a self.clock-based wait, this is actually more like 20 seconds in real time
					distance_thresh = 0.1
					yaw_thresh = 0.3
					break
				else:
					waitTime = 2 # with a self.clock-based wait, this is actually more like 2 seconds in real time
					distance_thresh = 0.2
					yaw_thresh = 0.1

			
			distance_to_goal = np.linalg.norm(np.array([self.basket_pos[0] - self.flippy_pos[0], self.basket_pos[1] - self.flippy_pos[1]]))
			if self.pidPrintCount % 20 == 0:
				# self.get_logger().info(f"Using waitTime: {waitTime}, distance_thresh: {distance_thresh}, yaw_thresh: {yaw_thresh}")
				self.get_logger().info(f"Distance to goal point {self.points_traveled}: {np.round(distance_to_goal,3)} meters")
			
			if distance_to_goal < distance_thresh and (abs(self.basket_pos[2] - self.flippy_pos[2]) < yaw_thresh):  # threshold to consider the point reached
				if not self.waitingFlag: # first time reaching the point
					self.get_logger().info(f"Reached point {self.points_traveled}, stabilizing...")
					self.currentPrintCount = self.pidPrintCount
					self.waitingFlag = True
					self.wait_start = self.get_clock().now()
					self.get_logger().info("assigned start")
				if self.get_clock().now() - self.wait_start < rclpy.duration.Duration(seconds=waitTime): # waiting to stabilize based on real time
					if self.pidPrintCount % 20 == 0:
						self.get_logger().info(f"Waiting at point {self.points_traveled} for stabilization: {(self.get_clock().now() - self.wait_start).nanoseconds * 1e-9:.2f} seconds elapsed")
				else: # after waiting, move to next point
					self.points_traveled += 1
					self.waitingFlag = False
					self.get_logger().info(f"total time for {waitTime} cycles: {(self.get_clock().now() - self.wait_start).nanoseconds * 1e-9} seconds")
					self.get_logger().info(f"Moving to next point: {self.points_traveled}/{self.length_path}")

				
				if self.points_traveled >= self.length_path: # all points traveled
					self.get_logger().info("Reached final point, stopping.")
					self.points_traveled = self.length_path - 1  # stay at last point
			
			else: # not yet reached the point
				self.waitingFlag = False

		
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
	node = ManualMini()
	node.get_logger().info("ManualMini started")

	try:
		rclpy.spin(node)
	except KeyboardInterrupt:
		node.get_logger().info("KeyboardInterrupt")
	except Exception as e:
		node.get_logger().error(f'Unhandled exception: {e}')
	finally:
		node.get_logger().info("ManualMini shutting down")
		node.destroy_node()
		if rclpy.ok():
			
			rclpy.shutdown()

if __name__ == "__main__":
	main()
