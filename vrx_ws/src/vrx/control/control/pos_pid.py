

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

		super().__init__('pos_pid')

		self.declare_parameter('isFourThruster', False)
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
		self.state_sub = self.create_subscription(String, '/state', self.state_callback, qos_profile_sensor_data)
		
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

		self.kp_surge = 30.0
		self.ki_surge = 0.5
		self.kd_surge = 90.0

		self.kp_yaw = 50.0
		self.ki_yaw = 1.0
		self.kd_yaw = 30.0

		self.kp_sway = 40.0
		self.ki_sway = 1.0
		self.kd_sway = 15.0 

		self.integral_limit = 10.0  # tune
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

		self.l = 0.61  # front thruster moment arm
		self.d = 0.4572  # back thruster moment arm


		self.dt_min = 0.01
		self.dt_max = 0.2



		# Rate limit in command-units per second; applied just before publishing.
		self.declare_parameter('thruster_rate_limit', 200.0)
		self.thruster_rate_limit = self.get_parameter('thruster_rate_limit').get_parameter_value().double_value
		self.prev_thrusts = np.zeros(4, dtype=float)  # [FR, FL, BR, BL]

		# State
		self.current_pose = None            # numpy [x, y, yaw]
		self.path_xy = None                 # Nx2 array
		self.cum_s = None                   # N array of cumulative arc-lengths
		self.path_yaw_unwrapped = None      # N array of unwrapped yaws
		self.progress_s = 0.0               # monotonic progress along path (arc-length)
		self.current_target = None          # (x,y,yaw)

		self.flippy_vels = np.ones(50)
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
		self.current_state = "IDLE"

		self.flippy_vels = np.ones(100)
		self.prev_pose = np.array([0.0, 0.0])
		self.switchingVal = 1
		self.start_time = self.get_clock().now()

		self.wiggle = True

		self.get_logger().info('Position PID Path Following node started')

	def state_callback(self, msg: String):
		if msg.data != self.current_state:
			self.get_logger().info(f"Current state: {self.current_state}")
		self.current_state = msg.data 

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


	def baskets_callback(self, msg: PoseArray):
		# pts = []
		# for p in msg.poses:
		# 	q = p.pose.orientation
		# 	_, _, yaw = quaternion_to_euler(q.w, q.x, q.y, q.z)
		# 	pts.append([p.pose.position.x, p.pose.position.y, yaw])

		# self.baskets = np.array(pts) 
		# yaws = self.baskets[:, 2]
		# yaws_unwrapped = np.unwrap(yaws)
		# self.baskets = np.column_stack((self.baskets[:, :2], yaws_unwrapped))

		pts = []
		for p in msg.poses:
			q = p.orientation
			_, _, yaw = quaternion_to_euler(q.w, q.x, q.y, q.z)
			pts.append([p.position.x, p.position.y, yaw])

		self.baskets = np.array(pts) 
		yaws = self.baskets[:, 2]
		yaws_unwrapped = np.unwrap(yaws)
		self.baskets = np.column_stack((self.baskets[:, :2], yaws_unwrapped))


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
		# do the clamping instead
		t = msg.transforms[0].header.stamp.sec + msg.transforms[0].header.stamp.nanosec * 1e-9
		if self.last_t == 0:
			raw_dt = 0.05
		else:
			raw_dt = t - self.last_t
		self.last_t = t
		self.dt = float(np.clip(raw_dt, self.dt_min, self.dt_max))

		self.flippy_pos = (self.x, self.y, normalize_angle(self.yaw - np.pi/2))  # offset adjusts for vehicle's extra rotated frame (-pi/2 so x-axis is forward on vehicle )
		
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
				# self.get_logger().info(f"Checking basket at position: {np.round(basket,3)}, goal_point: {np.round(goal_point,3)}")
				if (abs(goal_point[0] - basket[0]) < 0.05 and abs(goal_point[1] - basket[1]) < 0.05 and abs(goal_point[2] - basket[2]) < 0.05):
					# if self.pidPrintCount % 50 == 0:
					# 	self.get_logger().info(f"Num Baskets: {len(self.baskets)}, basket found at position: {np.round(basket,3)}")
					# 	self.get_logger().info(f"Targeting basket at position: {np.round(self.basket_pos,3)}")
					self.toCenter = True
					# waitTime = 3000 # 3000 time steps... /model/flippy/pose is published around 70Hz, so 3000 steps is about 40 seconds in likely simulation time
					# waitTime = 1400 # 20 seconds in sim time --> this was actually more like real time
					waitTime = 20 # with a self.clock-based wait, this is actually more like 20 seconds in real time
					distance_thresh = 0.1
					yaw_thresh = 0.1
					break
				else:
					# if self.pidPrintCount % 50 == 0:
					# 	self.get_logger().info(f"errors {np.round(abs(goal_point - basket),3)} for basket at position: {np.round(basket,3)}, goal_point: {np.round(goal_point,3)}")
					# waitTime = 500
					# waitTime = 200
					waitTime = 2 # with a self.clock-based wait, this is actually more like 2 seconds in real time
					distance_thresh = 0.2
					yaw_thresh = 0.1
				
			# for fake points
			# waitTime = 3000
			# distance_thresh = 0.3
			# yaw_thresh = 0.1
			
			distance_to_goal = np.linalg.norm(np.array([self.basket_pos[0] - self.flippy_pos[0], self.basket_pos[1] - self.flippy_pos[1]]))
			if self.pidPrintCount % 100 == 0:
				# self.get_logger().info(f"Using waitTime: {waitTime}, distance_thresh: {distance_thresh}, yaw_thresh: {yaw_thresh}")
				self.get_logger().info(f"Distance to goal point {self.points_traveled}: {np.round(distance_to_goal,3)} meters")
			
			if distance_to_goal < distance_thresh and (abs(self.basket_pos[2] - self.flippy_pos[2]) < yaw_thresh):  # threshold to consider the point reached
				if not self.waitingFlag: # first time reaching the point
					self.get_logger().info(f"Reached point {self.points_traveled}, stabilizing...")
					self.currentPrintCount = self.pidPrintCount
					self.waitingFlag = True
					self.wait_start = self.get_clock().now()
					self.get_logger().info("assigned start")
				# if self.pidPrintCount - self.currentPrintCount < waitTime: # waiting to stabilize
				if self.get_clock().now() - self.wait_start < rclpy.duration.Duration(seconds=waitTime): # waiting to stabilize based on real time
					if self.pidPrintCount % 200 == 0:
						# self.get_logger().info(f"Waiting at point {self.points_traveled} for stabilization: {self.pidPrintCount - self.currentPrintCount}/{waitTime}")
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
			
			elif (self.flippy_vels.mean() < 0.03 and distance_to_goal > 0.2 and self.pidPrintCount > 1000 and self.wiggle) or (self.flippy_vels.mean() < 0.015 and self.pidPrintCount > 1000 and self.wiggle):
				# stuck condition: very low speed but not at the point yet
				# control_forces_yaw = 0.0 * self.switchingVal
				control_forces_surge, _,control_forces_yaw = self.pid()
				control_forces_surge = control_forces_surge * 4.0  # boost surge
				control_forces_yaw = control_forces_yaw * 1.5  # boost yaw	
				control_forces_sway = 60.0 * self.switchingVal
				if self.pidPrintCount % 400 == 0:
					self.get_logger().info("--------------- wiggle wiggle wiggle ---------------")
					self.get_logger().info(f"Distance to target: {distance_to_goal} m")
					self.get_logger().info(f"Current Position: x={self.x:.2f}, y={self.y:.2f}")
					self.get_logger().info(f"flippy_vels mean: {self.flippy_vels.mean():.4f} m/s")
					self.switchingVal *= -1

				if abs(self.basket_pos[2] - self.flippy_pos[2]) > 0.2:
					self.get_logger().info("adjusting YAW only, disabling surge and sway")
					control_forces_sway = 0.0  # disable sway if yaw error is large
					control_forces_surge = 0.0
				if abs(self.basket_pos[1] - self.flippy_pos[1]) > 0.6: # if sway error is large, disable surge
					self.get_logger().info("adjusting SWAY") #EMM 
					if self.points_traveled < 3: # only when entering array
						control_forces_surge = -50.0
					else:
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

		# Rotate into robot frame using the true world yaw (self.yaw)
		relative_x = dx * np.cos(self.flippy_pos[2]) + dy * np.sin(self.flippy_pos[2])
		relative_y = dx * -1 * np.sin(self.flippy_pos[2]) + dy * np.cos(self.flippy_pos[2])

		if np.linalg.norm(np.array([dx, dy])) - np.linalg.norm(np.array([relative_x, relative_y])) > 0.1:
			self.get_logger().info(f"Error in frame conversion: {np.linalg.norm(np.array([dx, dy]))} vs {np.linalg.norm(np.array([relative_x, relative_y]))}")

		error_surge = relative_x
		error_sway = relative_y
		error_yaw = normalize_angle(self.basket_pos[2] - self.flippy_pos[2])

		
		# self.dt = max(self.dt, 1e-6)  # prevent division by zero
		self.dt = max(self.dt, self.dt_min)

		dist = np.hypot(dx, dy)
		# if close to target position but yaw far off, rotate-in-place
		if dist < 0.5 and abs(error_yaw) > 0.5:
			# zero linear errors so allocation focuses on yaw
			error_surge = 0.0
			# error_sway = 0.0 #EMM 
			# optionally increase yaw gains while rotating in place
			yaw_gain_boost = 1.8
			self.get_logger().info("Close to target but yaw error is large, prioritizing yaw control")
		else:
			yaw_gain_boost = 1.0

		P_yaw = self.kp_yaw * yaw_gain_boost * error_yaw

		self.I_surge += error_surge * self.dt
		self.I_sway += error_sway * self.dt
		self.I_yaw += error_yaw * self.dt
		# clamp integrators
		self.I_surge = np.clip(self.I_surge, -self.integral_limit, self.integral_limit)
		self.I_sway  = np.clip(self.I_sway, -self.integral_limit*0.5, self.integral_limit*0.5)  # sway integral clamped lower to prevent windup #EMM from 0 to 0.5
		self.I_yaw   = np.clip(self.I_yaw, -self.integral_limit, self.integral_limit)


		# P_yaw = self.kp_yaw * error_yaw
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
	

		if self.pidPrintCount % 200 == 0:
			self.get_logger().info(f"\n Target basket pos: {np.round(self.basket_pos, 3)}, \n Flippy pos: {np.round(self.flippy_pos, 3)} \n error: {np.round(dx, 3), np.round(dy, 3), np.round(error_yaw, 3)} \n control forces: {np.round(control_forces_surge, 3), np.round(control_forces_sway, 3), np.round(control_forces_yaw, 3)}")
			self.get_logger().info(f" P: {np.round(P_surge,3), np.round(P_sway,3), np.round(P_yaw,3)} \n I: {np.round(I_surge,3), np.round(I_sway,3), np.round(I_yaw,3)} \n D: {np.round(D_surge,3), np.round(D_sway,3), np.round(D_yaw,3)}")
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

			# Prioritise yaw if needed: reduce sway when yaw demand is large
			yaw_priority_thresh = 0.35  # tune: when yaw command > this, reduce sway contribution
			if abs(Y) > yaw_priority_thresh:
				V *= 0.7  # reduce sway so yaw can be produced (tune factor) #EMM from 0.4 to 0.7

			# Allocation matrix A such that A @ [FR, FL, BR, BL] = [S, V, Y]
			# S = BR + BL
			# V = FR + FL
			# Y = l*(FR + FL) + d*(BR - BL)
			# A = np.array([
			# 	[0.0, 0.0, 1.0, 1.0],           # surge from rear thrusters
			# 	[1.0, -1.0, 0.0, 0.0],           # sway from front thrusters
			# 	[-self.l, self.l, self.d, -self.d]  # yaw moments
			# ], dtype=float)
			A = np.array([
				[0.0, 0.0, 1.0, 1.0],           # surge from rear thrusters
				[-1.0, 1.0, 0.0, 0.0],           # sway from front thrusters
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

			# clamp thruster outputs to physical limits first
			min_cmd, max_cmd = -200.0, 200.0
			x = np.clip(x, min_cmd, max_cmd)

			# slew-rate limit (time-based) to prevent command jumps
			dt_rate = max(float(self.dt), 1e-3)
			max_delta = float(self.thruster_rate_limit) * dt_rate
			x = np.clip(x, self.prev_thrusts - max_delta, self.prev_thrusts + max_delta)

			FR, FL, BR, BL = [float(v) for v in x]

			if self.pidPrintCount % 200 == 0:
				self.get_logger().info(f"Previous Thruster Commands: {self.prev_thrusts}")
				self.get_logger().info(f"Thruster commands (FR, FL, BR, BL): {FR:.2f}, {FL:.2f}, {BR:.2f}, {BL:.2f}")

			# publish
			front_right_speed_msg = Float64(data=FR)
			front_left_speed_msg = Float64(data=FL)
			back_right_speed_msg = Float64(data=BR)
			back_left_speed_msg = Float64(data=BL)

			self.pub_rightFront.publish(front_right_speed_msg)
			self.pub_leftFront.publish(front_left_speed_msg)
			self.pub_rightBack.publish(back_right_speed_msg)
			self.pub_leftBack.publish(back_left_speed_msg)

			self.prev_thrusts = np.array([FR, FL, BR, BL], dtype=float)

		# if self.isFourThruster:
		# 	# self.get_logger().info("Using four thrusters")
		# 	# FR, FL, BR, BL
			
		# 	# allocate forces to 4 thrusters (FR, FL are lateral front thrusters; BR, BL are surge stern thrusters)
		# 	# Inputs: control_forces_surge (S), control_forces_sway (V), control_forces_yaw (Y)
		# 	S = control_forces_surge
		# 	V = control_forces_sway
		# 	Y = control_forces_yaw  # TODO check yaw works individually... was setting up fake path in basket_path.

		# 	# simple symmetric choice for front thrusters
		# 	FR = V / 2.0
		# 	FL = V / 2.0

		# 	# solve rear thrusters from surge sum and yaw balance:
		# 	# BR + BL = S
		# 	# self.l*(FR + FL) + self.d*(BR - BL) = Y
		# 	# => BR = S/2 + (Y - self.l*(FR+FL)) / (2*self.d)
		# 	# => BL = S - BR
		# 	if abs(self.d) < 1e-6:
		# 		self.get_logger().warn('back thruster arm self.d is zero or very small; skipping yaw allocation')
		# 		BR = S / 2.0
		# 		BL = S / 2.0
		# 	else:
		# 		BR = 0.5 * S + 0.5 * (Y - self.l * (FR + FL)) / self.d
		# 		BL = 0.5 * S - 0.5 * (Y - self.l * (FR + FL)) / self.d

		# 	# optional: clamp thruster commands to physical limits
		# 	min_cmd, max_cmd = -100.0, 100.0  # set to your thruster limits (N or motor command)
		# 	FR = float(max(min_cmd, min(max_cmd, FR)))
		# 	FL = float(max(min_cmd, min(max_cmd, FL)))
		# 	BR = float(max(min_cmd, min(max_cmd, BR)))
		# 	BL = float(max(min_cmd, min(max_cmd, BL)))

		# 	front_right_speed_msg = Float64()
		# 	front_left_speed_msg = Float64()
		# 	back_right_speed_msg = Float64()
		# 	back_left_speed_msg = Float64()

		# 	front_right_speed_msg.data = float(FR)
		# 	front_left_speed_msg.data = float(FL)
		# 	back_right_speed_msg.data = float(BR)
		# 	back_left_speed_msg.data = float(BL)

		# 	self.pub_rightFront.publish(front_right_speed_msg)
		# 	self.pub_leftFront.publish(front_left_speed_msg)
		# 	self.pub_rightBack.publish(back_right_speed_msg)
		# 	self.pub_leftBack.publish(back_left_speed_msg)
		else:
			# BR, BL
			surge_weight = 0.2
			u_surge = np.array([control_forces_surge/2, control_forces_surge/2]) * surge_weight + np.array([control_forces_yaw/(2*self.d), -control_forces_yaw/(2*self.d)]) * (1 - surge_weight)
			u_surge = np.asarray(u_surge, dtype=float)

			# clamp and slew-rate limit BR/BL in 2-thruster mode
			min_cmd, max_cmd = -200.0, 200.0
			u_surge = np.clip(u_surge, min_cmd, max_cmd)
			dt_rate = max(float(self.dt), 1e-3)
			max_delta = float(self.thruster_rate_limit) * dt_rate
			prev_br_bl = self.prev_thrusts[2:4]
			u_surge = np.clip(u_surge, prev_br_bl - max_delta, prev_br_bl + max_delta)
			
			back_right_speed_msg = Float64()
			back_left_speed_msg = Float64()

			back_right_speed_msg.data = float(u_surge[0])
			back_left_speed_msg.data = float(u_surge[1])

			if self.pidPrintCount % 200 == 0:
				self.get_logger().info(f"Thruster commands (BR, BL): {u_surge[0]:.2f}, {u_surge[1]:.2f}")

			self.pub_rightBack.publish(back_right_speed_msg)
			self.pub_leftBack.publish(back_left_speed_msg)
			self.prev_thrusts[2:4] = u_surge		


	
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
