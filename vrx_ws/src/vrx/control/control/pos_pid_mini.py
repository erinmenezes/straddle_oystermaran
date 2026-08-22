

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

class Pos_PID_Path_4SM(Node):
	def __init__(self):

		super().__init__('mini_pos_pid')

		self.declare_parameter('isFourThruster', True)
		self.isFourThruster = self.get_parameter('isFourThruster').get_parameter_value().bool_value

		qos_profile = QoSProfile(
			reliability=ReliabilityPolicy.RELIABLE,
			durability=DurabilityPolicy.VOLATILE,  # Or TRANSIENT_LOCAL if needed
			depth=10  # Queue depth
		)

		# SubscriberTrue
		self.create_subscription(TFMessage, "/model/flippy/pose", self.pose_callback, qos_profile_sensor_data)
		self.path_sub = self.create_subscription(Path, '/reference_path', self.path_callback, qos_profile_sensor_data)
		# self.baskets_sub = self.create_subscription(Path, '/basket_positions', self.baskets_callback, qos_profile_sensor_data)
		self.baskets_sub = self.create_subscription(PoseArray, '/basket_positions', self.baskets_callback, qos_profile_sensor_data)
		# self.state_sub = self.create_subscription(String, '/state', self.state_callback, qos_profile_sensor_data)
		
		# Publisher
		self.pub_rightBack = self.create_publisher(Float64, "flippy/thrusters/back_right/thrust", qos_profile)
		self.pub_leftBack = self.create_publisher(Float64, "flippy/thrusters/back_left/thrust", qos_profile)
		self.pub_rightFront = self.create_publisher(Float64, "flippy/thrusters/front_right/thrust", qos_profile)
		self.pub_leftFront = self.create_publisher(Float64, "flippy/thrusters/front_left/thrust", qos_profile)
		
		self.pub_goal = self.create_publisher(PoseStamped, '/goal_pose', qos_profile)

		self.prev_error_yaw = 0.0
		self.prev_error_surge = 0.0
		self.prev_error_sway = 0.0
		self.dt = 0
		self.last_t = 0
		# self.speed = 40

		self.kp_surge = 350.0
		self.ki_surge = 0.5
		self.kd_surge = 20.0

		self.kp_yaw = 30.0 
		self.ki_yaw = 0.5
		self.kd_yaw = 5.0

		self.kp_sway = 20.0
		self.ki_sway = 0.5
		self.kd_sway = 5.0 

		self.integral_limit = 20.0  # tune
		self.I_surge = 0.0
		self.I_sway = 0.0
		self.I_yaw = 0.0

		self.control_forces_surge = 0.0
		self.control_forces_yaw = 0.0
		self.control_forces_sway = 0.0

		self.poseFound = False
		self.basketFound = False

		self.pidPrintCount = 0

		self.prev_x = 0.0
		self.prev_yaw = 0.0

		self.l = 0.15  # front thruster moment arm
		self.d = 0.23  # back thruster moment arm

		self.dt_min = 0.1
		self.dt_max = 0.35
		# Rate limit in command-units per second; applied just before publishing.
		self.declare_parameter('thruster_rate_limit', 30.0)
		self.thruster_rate_limit = self.get_parameter('thruster_rate_limit').get_parameter_value().double_value
		self.prev_thrusts = np.zeros(4, dtype=float)  # [FR, FL, BR, BL]


		# State
		self.current_pose = None            # numpy [x, y, yaw]
		self.path_xy = None                 # Nx2 array
		self.cum_s = None                   # N array of cumulative arc-lengths
		self.path_yaw_unwrapped = None      # N array of unwrapped yaws
		self.progress_s = 0.0               # monotonic progress along path (arc-length)
		self.current_target = None          # (x,y,yaw)

		self.flippy_vels = np.ones(10)
		self.prev_pose = np.array([0.0, 0.0])
		self.switchingVal = 1
		self.distance_to_target = np.array([0.0, 0.0])
		self.distances = np.ones(10)
		self.prev_distance = np.array([0.0, 0.0])   
		self.start_time = self.get_clock().now()

		self.length_path = 0 # length of the path
		self.points_traveled = 0  # number of points traveled along the path
		self.path = np.array([])
		self.baskets = np.array([])

		self.waitingFlag = False
		self.current_state = "IDLE"		

		self.wiggle = True

		self.averaging_step = 15
		self.prev_basket_poses = np.zeros((self.averaging_step, 18, 3))
		self.prev_path_poses = None
		self.prev_flippy_poses = np.zeros((self.averaging_step, 3))

		self.get_logger().info('Position PID Path Following node started')

	# def state_callback(self, msg: String):
	# 	if msg.data != self.current_state:
	# 		self.get_logger().info(f"Current state: {self.current_state}")
	# 	self.current_state = msg.data 

	def path_callback(self, msg: Path):
		"""Preprocess Path: store XY, cumulative s, and yaw (unwrapped) for interpolation."""
		# self.get_logger().info("Received new path message, preprocessing...")
		# self.get_logger().info(f"Path message has {len(msg.poses)} poses")
		if msg is None or not msg.poses or not self.poseFound:# or len(msg.poses) < 2:
			self.path_xy = None
			self.cum_s = None
			self.path_yaw_unwrapped = None
			self.progress_s = 0.0
			return

		pts = []
		# self.get_logger().info(f"Received new path with {len(msg.poses)} points")
		for p in msg.poses:
			q = p.pose.orientation
			_, _, yaw = quaternion_to_euler(q.w, q.x, q.y, q.z)
			pts.append([p.pose.position.x, p.pose.position.y, yaw])
			# pts.append([self.x, p.pose.position.y, yaw]) #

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


	def baskets_callback(self, msg: Path):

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
		
		# t = msg.transforms[0].header.stamp.sec + msg.transforms[0].header.stamp.nanosec * 10**(-9)
		# self.dt = t - self.last_t
		# self.last_t = t
		t = msg.transforms[0].header.stamp.sec + msg.transforms[0].header.stamp.nanosec * 1e-9
		if self.last_t == 0:
			raw_dt = 0.2
		else:
			raw_dt = t - self.last_t
		self.last_t = t
		self.dt = float(np.clip(raw_dt, self.dt_min, self.dt_max))

		self.flippy_pos = (self.x, self.y, normalize_angle(self.yaw))  

		self.prev_flippy_poses = np.roll(self.prev_flippy_poses, 1, axis=0)
		self.prev_flippy_poses[0] = self.flippy_pos
		self.flippy_pos = np.mean(self.prev_flippy_poses, axis=0)
		
		self.flippy_vels = np.roll(self.flippy_vels, -1) # shift left
		self.flippy_vels[-1] = math.hypot(self.x - self.prev_pose[0], self.y - self.prev_pose[1])/((self.get_clock().now() - self.start_time).nanoseconds * 1e-9) # update last element
		self.prev_pose = np.array([self.x, self.y])
		self.start_time = self.get_clock().now()


		goal_point = self.path[self.points_traveled] if self.length_path > 0 else None
		# if self.pidPrintCount % 20 == 0:
		# 	self.get_logger().info(f"Current target point {self.points_traveled}: {np.round(goal_point,3) if goal_point is not None else None}, flippy position: {np.round(self.flippy_pos,3)}")
		if goal_point is not None:
			self.basket_pos = goal_point
			self.basketFound = True
# 
			# self.get_logger().info("Found goal point")
			# 

			# create new time stamped PoseStamped message for goal
			goal = PoseStamped()
			# keep original frame_id, but set a fresh timestamp
			goal.header.frame_id = msg.transforms[0].header.frame_id
			goal.header.stamp = self.get_clock().now().to_msg()

			# set poseTrue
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

			# self.get_logger().info(f"shape baskets: {self.baskets.shape}")


			for basket in self.baskets:
				# self.get_logger().info(f"Checking basket at position: {np.round(basket,3)}, goal_point: {np.round(goal_point,3)}")
				if (abs(goal_point[0] - basket[0]) < 0.05 and abs(goal_point[1] - basket[1]) < 0.05) or self.points_traveled in [1, 4, 7, 10, 13, 16]: ###or self.points_traveled in [4, 7, 10, 13, 16, 19] : #and abs((goal_point[2] - basket[2])) < 0.05
					# if self.pidPrintCount % 10 == 0:
					# 	self.get_logger().info(f"Num Baskets: {len(self.baskets)}, basket found at position: {np.round(basket,3)}")
						# self.get_logger().info(f"Targeting basket at position: {np.round(self.basket_pos,3)}")
						
					self.toCenter = True
				
					waitTime = 20
					distance_thresh = 0.08
					yaw_thresh = 0.15
					if self.points_traveled > 15:
						yaw_thresh = 0.3


					break
				else:
					# if self.pidPrintCount % 50 == 0:
					# 	self.get_logger().info(f"errors {np.round(abs(goal_point - basket),3)} for basket at position: {np.round(basket,3)}, goal_point: {np.round(goal_point,3)}")
				
					waitTime = 2
					distance_thresh = 0.1
					yaw_thresh = 0.1
				
			# for fake points
			# waitTime = 100
			# distance_thresh = 0.05
			# yaw_thresh = 0.2

			# self.get_logger().info(f"basket id {self.points_traveled}, WaitTime: {waitTime}")
			
			distance_to_goal = np.linalg.norm(np.array([self.basket_pos[0] - self.flippy_pos[0], self.basket_pos[1] - self.flippy_pos[1]]))
			if self.pidPrintCount % 20 == 0:
				# self.get_logger().info(f"Using waitTime: {waitTime}, distance_thresh: {distance_thresh}, yaw_thresh: {yaw_thresh}")
				self.get_logger().info(f"Distance to goal point {self.points_traveled}: {np.round(distance_to_goal,3)} meters, yaw error: {np.round(abs((self.basket_pos[2] - self.flippy_pos[2])),3)} radians")
			
			if distance_to_goal < distance_thresh and (abs((self.basket_pos[2] - self.flippy_pos[2]) ) < yaw_thresh):  # threshold to consider the point reached
				if not self.waitingFlag: # first time reaching the point
					self.get_logger().info(f"Reached point {self.points_traveled}, stabilizing...")
					self.currentPrintCount = self.pidPrintCount
					self.waitingFlag = True
					self.wait_start = self.get_clock().now()
					self.get_logger().info("assigned start")
				if self.get_clock().now() - self.wait_start < rclpy.duration.Duration(seconds=waitTime): # waiting to stabilize based on real time					
				# if self.pidPrintCount - self.currentPrintCount < waitTime: # waiting to stabilize
					if self.pidPrintCount % 20 == 0:
						self.get_logger().info(f"Waiting at point {self.points_traveled} for stabilization: {(self.get_clock().now() - self.wait_start).nanoseconds * 1e-9:.2f} seconds elapsed")
					# self.move(0, 0, 0) # hold position
					control_forces_surge, control_forces_sway, control_forces_yaw = self.pid()
					self.move(control_forces_surge, control_forces_sway, control_forces_yaw)
				else: # after waiting, move to next point
					self.points_traveled += 1
					self.waitingFlag = False
					self.get_logger().info(f"total time for {waitTime} cycles: {(self.get_clock().now() - self.wait_start).nanoseconds * 1e-9} seconds")
					self.get_logger().info(f"Moving to next point: {self.points_traveled}/{self.length_path}")
					# set state to Align 
					# self.current_state = "ALIGN"
					# self.get_logger().info("Changing state to ALIGN")
				
				if self.points_traveled >= self.length_path: # all points traveled
					self.get_logger().info("Reached final point, stopping.")
					self.points_traveled = self.length_path - 1  # stay at last point
			
			# elif self.flippy_vels.mean() < 0.03 and distance_to_goal > 0.1 and self.pidPrintCount > 200 and self.wiggle:
			elif (self.flippy_vels.mean() < 0.04 and distance_to_goal > 0.15 and self.pidPrintCount > 100 and self.wiggle) or (self.flippy_vels.mean() < 0.02 and self.pidPrintCount > 100 and self.wiggle):
				# stuck condition: very low speed but not at the point yet
				# control_forces_yaw = 0.0 * self.switchingVal
				control_forces_surge, _,control_forces_yaw = self.pid()
				control_forces_surge = control_forces_surge * 2.0  # boost surge
				control_forces_yaw = control_forces_yaw * 1.0  # boost yaw	
				control_forces_sway = 30.0 * self.switchingVal
				if self.pidPrintCount % 10 == 0:
					self.get_logger().info("--------------- wiggle wiggle wiggle ---------------")
					self.get_logger().info(f"Distance to target: {distance_to_goal} m")
					self.get_logger().info(f"Current Position: x={self.x:.2f}, y={self.y:.2f}")
					self.get_logger().info(f"flippy_vels mean: {self.flippy_vels.mean():.4f} m/s")
					self.switchingVal *= -1

				if abs(self.basket_pos[2] - self.flippy_pos[2]) > 0.3:
					self.get_logger().info("adjusting YAW only, disabling surge and sway")
					control_forces_sway = 0.0  # disable sway if yaw error is large
					control_forces_surge = 0.0
				self.move(control_forces_surge, control_forces_sway, control_forces_yaw)
			else: # not yet reached the point
				self.waitingFlag = False
				control_forces_surge, control_forces_sway, control_forces_yaw = self.pid()
				self.move(control_forces_surge, control_forces_sway, control_forces_yaw)
		
		
	def pid(self):
		if not self.basketFound:
			return 0.0, 0.0

		dx = self.basket_pos[0] - self.flippy_pos[0]
		dy = self.basket_pos[1] - self.flippy_pos[1]

		# self.get_logger().info(f"PID error in world frame: dx={dx:.3f}, dy={dy:.3f}")

		# Rotate into robot frame using the true world yaw (self.yaw)
		relative_x = dx * np.cos(self.flippy_pos[2]) + dy * np.sin(self.flippy_pos[2])
		relative_y = dx * -1 * np.sin(self.flippy_pos[2]) + dy * np.cos(self.flippy_pos[2])

		if np.linalg.norm(np.array([dx, dy])) - np.linalg.norm(np.array([relative_x, relative_y])) > 0.1:
			self.get_logger().info(f"Error in frame conversion: {np.linalg.norm(np.array([dx, dy]))} vs {np.linalg.norm(np.array([relative_x, relative_y]))}")

		error_surge = relative_x
		error_sway = relative_y
		error_yaw = normalize_angle(self.basket_pos[2] - self.flippy_pos[2])

		# self.get_logger().info(f"PID error in robot frame: surge_error={error_surge:.3f}, sway_error={error_sway:.3f}, yaw_error={error_yaw:.3f}")
		
		self.dt = max(self.dt, 1e-6)  # prevent division by zero

		# dist = np.hypot(dx, dy)
		# if close to target position but yaw far off, rotate-in-place
		# if dist < 0.5 and abs(error_yaw) > 0.3:
		# 	# zero linear errors so allocation focuses on yaw
		# 	error_surge = 0.0
		# 	error_sway = 0.0
		# 	# optionally increase yaw gains while rotating in place
		# 	yaw_gain_boost = 1.8
		# else:
		# 	yaw_gain_boost = 1.0

		# P_yaw = self.kp_yaw * yaw_gain_boost * error_yaw

		self.I_surge += error_surge * self.dt
		self.I_sway += error_sway * self.dt
		self.I_yaw += error_yaw * self.dt
		# clamp integrators
		self.I_surge = np.clip(self.I_surge, -self.integral_limit, self.integral_limit)
		self.I_sway  = np.clip(self.I_sway, -self.integral_limit * 0.5, self.integral_limit * 0.5)  # sway integral clamped lower to prevent windup
		self.I_yaw   = np.clip(self.I_yaw, -self.integral_limit, self.integral_limit)


		P_yaw = self.kp_yaw * error_yaw
		P_surge = self.kp_surge * error_surge
		P_sway = self.kp_sway * error_sway
		# I_yaw = self.ki_yaw * error_yaw * self.dt
		# I_surge = self.ki_surge * error_surge * self.dt
		# I_sway = self.ki_sway * error_sway * self.dt
		I_yaw = self.ki_yaw * self.I_yaw
		I_surge = self.ki_surge * self.I_surge
		I_sway = self.ki_sway * self.I_sway
		D_yaw = self.kd_yaw * (error_yaw - self.prev_error_yaw) / self.dt
		# if abs(relative_x) > 3.0:
		# 	kd_surge = 30.0
		# else:
		# 	kd_surge = self.kd_surge
		D_surge = self.kd_surge * (error_surge - self.prev_error_surge) / self.dt
		D_sway = self.kd_sway * (error_sway - self.prev_error_sway) / self.dt

		control_forces_yaw = P_yaw + I_yaw + D_yaw
		control_forces_surge = P_surge + I_surge + D_surge
		control_forces_sway = P_sway + I_sway + D_sway
		# control_forces_sway = 0.0  # disable sway control for now
	

		if self.pidPrintCount % 20 == 0:
			self.get_logger().info(f"\n Target basket pos: \t {np.round(self.basket_pos, 3)}, \n Flippy pos: \t\t {np.round(self.flippy_pos, 3)} \n error: \t\t {np.round(error_surge, 3), np.round(error_sway, 3), np.round(error_yaw, 3)} \n control forces: \t {np.round(control_forces_surge, 3), np.round(control_forces_sway, 3), np.round(control_forces_yaw, 3)} \n P: \t\t\t {np.round(P_surge,3), np.round(P_sway,3), np.round(P_yaw,3)} \n I: \t\t\t {np.round(I_surge,3), np.round(I_sway,3), np.round(I_yaw,3)} \n D: \t\t\t {np.round(D_surge,3), np.round(D_sway,3), np.round(D_yaw,3)}")
		self.prev_error_yaw = error_yaw
		self.prev_error_surge = error_surge
		self.prev_error_sway = error_sway

		return control_forces_surge, control_forces_sway, control_forces_yaw

	def move(self, surge, sway, yaw):

		# thruster allocation for a 4-thruster or 2-thruster configuration
		control_forces_surge = surge
		control_forces_sway = sway
		control_forces_yaw = yaw

		if self.isFourThruster:
			# map desired [S, V, Y] -> thruster forces [FR, FL, BR, BL]
			S = float(control_forces_surge)
			V = float(control_forces_sway)
			Y = float(control_forces_yaw)


			## TESTING JUST SURGE
			# V = 0.0
			# Y = 0.0

			# Prioritise yaw if needed: reduce sway when yaw demand is large
			# yaw_priority_thresh = 0.35  # tune: when yaw command > this, reduce sway contribution
			# if abs(Y) > yaw_priority_thresh:
			# 	V *= 0.4  # reduce sway so yaw can be produced (tune factor)

			# Allocation matrix A such that A @ [FR, FL, BR, BL] = [S, V, Y]
			# S = BR + BL
			# V = FR + FL
			# Y = l*(FR + FL) + d*(BR - BL)
			# A = np.array([
			# 	[0.0, 0.0, 1.0, 1.0],           # surge from rear thrusters
			# 	[1.0, -1.0, 0.0, 0.0],           # sway from front thrusters
			# 	[-self.l, self.l, self.d, -self.d]  # yaw moments
			# ], dtype=float)
			# A = np.array([
			# 	[0.0, 0.0, 1.0, 1.0],           # surge from rear thrusters
			# 	[-1.0, 1.0, 0.0, 0.0],           # sway from front thrusters
			# 	[-self.l, self.l, self.d, -self.d]  # yaw moments
			# ], dtype=float) 
			A = np.array([ # for mini boat
				[0.0, 0.0, 1.0, 1.0],           # surge from rear thrusters
				[-1.0, 1.0, 0.0, 0.0],           # sway from front thrusters # CHANGED SIGNS 
				[-self.l, self.l, self.d, -self.d]  # yaw moments
			], dtype=float)

			b = np.array([S, V, Y], dtype=float)

			# least-squares solve for 4 thrusters (handles overdetermined/underconstrained cases)
			# returns min-norm solution if multiple solutions exist
			try:
				x, *_ = np.linalg.lstsq(A, b, rcond=None)
				# res = A.dot(x) - b
				# self.get_logger().info(f"Alloc A=\n{A}\n b={b}\n x={x}\n residual_norm={np.linalg.norm(res):.4f}")
			except Exception as e:
				self.get_logger().error(f'thruster allocation failed: {e}')
				x = np.array([0.0, 0.0, 0.0, 0.0])

			# slew-rate limit (time-based) to prevent command jumps
			# dt_rate = max(float(self.dt), 1e-3)
			# # self.get_logger().info(f"dt_rate: {dt_rate}")
			# max_delta = float(self.thruster_rate_limit) * dt_rate
			# x = np.clip(x, self.prev_thrusts - max_delta, self.prev_thrusts + max_delta)


			FR, FL, BR, BL = x.tolist()

			if self.pidPrintCount % 20 == 0:
				self.get_logger().info(f"Thruster commands (FR, FL, BR, BL): {FR:.2f}, {FL:.2f}, {BR:.2f}, {BL:.2f}")

			# deadzone between (-30, 30)
			dead = 40.0
			deadVal = 50.0
			offVal = 8.0  # value to add/subtract to push command outside deadzone
			if abs(FR) < offVal:
				FR = 0.0
			elif abs(FR) > deadVal:
				FR = FR
			elif FR > offVal:
				FR = dead + (FR - offVal)
			elif FR < -offVal:
				FR = -dead + (FR + offVal)

			if abs(FL) < offVal:
				FL = 0.0
			elif abs(FL) > deadVal:
				FL = FL
			elif FL > offVal:
				FL = dead + (FL - offVal)
			elif FL < -offVal:
				FL = -dead + (FL + offVal)

			if abs(BR) < offVal:
				BR = 0.0
			elif abs(BR) > deadVal:
				BR = BR
			elif BR > offVal:	
				BR = dead + (BR - offVal)
			elif BR < -offVal:
				BR = -dead + (BR + offVal)

			if abs(BL) < offVal:
				BL = 0.0
			elif abs(BL) > deadVal:
				BL = BL
			elif BL > offVal:
				BL = dead + (BL - offVal)
			elif BL < -offVal:
				BL = -dead + (BL + offVal)

			# deadzone between (-30, 30)
			# deadVal = 50.0
			# offVal = 8.0  # value to add/subtract to push command outside deadzone
			# if -deadVal < FR < -offVal:
			# 	FR = -deadVal
			# elif offVal < FR < deadVal:
			# 	FR = deadVal
			# elif abs(FR) < offVal:
			# 	FR = 0.0
			# if -deadVal < FL < -offVal:
			# 	FL = -deadVal
			# elif offVal < FL < deadVal:
			# 	FL = deadVal
			# elif abs(FL) < offVal:
			# 	FL = 0.0
			# if -deadVal < BR < -offVal:
			# 	# self.get_logger().info(f"Applying deadzone to BR command: {BR:.2f} -> {-deadVal}")
			# 	BR = -deadVal	
			# elif offVal < BR < deadVal:
			# 	BR = deadVal
			# elif abs(BR) < offVal:
			# 	BR = 0.0
			# if -deadVal < BL < -offVal:
			# 	BL = -deadVal
			# elif offVal < BL < deadVal:
			# 	BL = deadVal
			# elif abs(BL) < offVal:
			# 	BL = 0.0

			# clamp thruster outputs to physical limits
			# min_cmd, max_cmd = -100.0, 100.0  # set appropriate limits for your thrusters
			# def clamp(v): return float(max(min_cmd, min(max_cmd, v)))
			# FR = clamp(FR); FL = clamp(FL); BR = clamp(BR); BL = clamp(BL)

			if self.pidPrintCount % 20 == 0:
				self.get_logger().info(f"Thruster commands SENT (FR, FL, BR, BL): {FR:.2f}, {FL:.2f}, {BR:.2f}, {BL:.2f}")


			# publish
			front_right_speed_msg = Float64(data=FR)
			front_left_speed_msg = Float64(data=FL)
			back_right_speed_msg = Float64(data=BR)
			back_left_speed_msg = Float64(data=BL)

			self.pub_rightFront.publish(front_right_speed_msg)
			self.pub_leftFront.publish(front_left_speed_msg)
			self.pub_rightBack.publish(back_right_speed_msg)
			self.pub_leftBack.publish(back_left_speed_msg)

		
		else:
			# BR, BL
			surge_weight = 1.0
			u_surge = np.array([control_forces_surge/2, control_forces_surge/2]) * surge_weight + np.array([control_forces_yaw/(2*self.d), -control_forces_yaw/(2*self.d)]) * (1 - surge_weight)
			
			# deadzone between (-30, 30)
			dead = 30.0
			deadVal = 50.0
			offVal = 8.0  # value to add/subtract to push command outside deadzone
			if abs(u_surge[0]) < offVal:
				u_surge[0] = 0.0
			elif u_surge[0] > offVal:
				u_surge[0] = dead + (u_surge[0] - offVal)
			elif u_surge[0] < -offVal:
				u_surge[0] = -dead + (u_surge[0] + offVal)

			if abs(u_surge[1]) < offVal:
				u_surge[1] = 0.0
			elif u_surge[1] > offVal:
				u_surge[1] = dead + (u_surge[1] - offVal)
			elif u_surge[1] < -offVal:
				u_surge[1] = -dead + (u_surge[1] + offVal)

			back_right_speed_msg = Float64()
			back_left_speed_msg = Float64()

			back_right_speed_msg.data = float(u_surge[0])
			back_left_speed_msg.data = float(u_surge[1])

			if self.pidPrintCount % 50 == 0:
				self.get_logger().info(f"Calculated surge commands (BR, BL): {control_forces_surge/2:.2f}")
				self.get_logger().info(f"Thruster commands SENT (BR, BL): {u_surge[0]:.2f}, {u_surge[1]:.2f}")
			

			self.pub_rightBack.publish(back_right_speed_msg)
			self.pub_leftBack.publish(back_left_speed_msg)
	


	
	def get_los_target_point(self, x, y):
		"""Return (x,y,yaw) at progress_s + lookahead_distance along the path."""
		if self.path_xy is None or self.cum_s is None:
			return None

		s_proj = self._project_to_path_s(x, y)
		self.progress_s = max(self.progress_s, s_proj)

		s_target = min(self.progress_s + self.lookahead_distance, float(self.cum_s[-1]))
		target_xy = self._interpolate_at_s(s_target)
		if self.path_yaw_unwrapped is not None:
			tyaw_unwrapped = self._interpolate_yaw_at_s(s_target)
			tyaw = self.normalize_angle(float(tyaw_unwrapped))
		else:
			tyaw = 0.0

		self.current_target = (float(target_xy[0]), float(target_xy[1]), float(tyaw))
		return self.current_target
	
	def _project_to_path_s(self, x, y):
		"""Project point onto polyline and return arc-length s at projection."""
		pts = self.path_xy
		s = self.cum_s
		best_dist2 = float('inf')
		best_s = 0.0
		p = np.array([x, y], dtype=float)

		for i in range(len(pts) - 1):
			p0 = pts[i]
			p1 = pts[i + 1]
			v = p1 - p0
			w = p - p0
			v2 = float(np.dot(v, v))
			if v2 == 0.0:
				t = 0.0
			else:
				t = float(np.clip(np.dot(w, v) / v2, 0.0, 1.0))
			proj = p0 + t * v
			dist2 = float(np.dot(p - proj, p - proj))
			if dist2 < best_dist2:
				best_dist2 = dist2
				seg_len = math.sqrt(v2)
				best_s = float(s[i] + t * seg_len)
		return best_s

	def _interpolate_at_s(self, s_query):
		"""Linear interpolate 2D position at arc-length s_query."""
		s = self.cum_s
		pts = self.path_xy
		if s_query <= s[0]:
			return pts[0]
		if s_query >= s[-1]:
			return pts[-1]

		for i in range(len(s) - 1):
			if s[i] <= s_query <= s[i + 1]:
				seg_len = s[i + 1] - s[i]
				if seg_len <= 1e-9:
					return pts[i + 1]
				t = (s_query - s[i]) / seg_len
				return (1.0 - t) * pts[i] + t * pts[i + 1]
		return pts[-1]

	def _interpolate_yaw_at_s(self, s_query):
		"""Interpolate unwrapped yaw at arc-length s_query."""
		s = self.cum_s
		yaws = self.path_yaw_unwrapped
		if yaws is None:
			return 0.0
		if s_query <= s[0]:
			return float(yaws[0])
		if s_query >= s[-1]:
			return float(yaws[-1])

		for i in range(len(s) - 1):
			if s[i] <= s_query <= s[i + 1]:
				seg_len = s[i + 1] - s[i]
				if seg_len <= 1e-9:
					return float(yaws[i + 1])
				t = (s_query - s[i]) / seg_len
				return float((1.0 - t) * yaws[i] + t * yaws[i + 1])
		return float(yaws[-1])
		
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
	node = Pos_PID_Path_4SM()
	node.get_logger().info("Pos_PID_Path_4SM started")

	try:
		rclpy.spin(node)
	except KeyboardInterrupt:
		node.get_logger().info("KeyboardInterrupt")
	except Exception as e:
		node.get_logger().error(f'Unhandled exception: {e}')
	finally:
		node.get_logger().info("Pos_PID_Path_4SM shutting down")
		node.destroy_node()
		if rclpy.ok():
			
			rclpy.shutdown()

if __name__ == "__main__":
	main()
