

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
import numpy as np
from tf2_msgs.msg import TFMessage
from geometry_msgs.msg import Transform, PoseStamped, Wrench
from std_msgs.msg import Float64
from nav_msgs.msg import Path
from ros_gz_interfaces.msg import Contacts, Contact, JointWrench
# import matplotlib.pyplot as plt
# from scipy.signal import find_peaks
# from scipy.optimize import curve_fit
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy


class NoPlotPose(Node):
	def __init__(self):

		super().__init__('no_plot_pose')

		self.declare_parameter('num_baskets', 6)
		self.num_baskets = self.get_parameter('num_baskets').get_parameter_value().integer_value


		qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            depth=10
        )

		# Subscriber
		self.create_subscription(TFMessage, "/model/flippy/pose", self.pose_callback, qos_profile_sensor_data)

		self.pose = {'x': [], 'y': [], 'z': [],
					 'roll': [], 'pitch': [], 'yaw': []}

		self.path_poses = {'x': [], 'y': [], 'yaw': []}
		
		self.create_subscription(Path, '/reference_path', self.path_callback, qos_profile_sensor_data)
		self.create_subscription(PoseStamped, '/goal_pose', self.goal_callback, qos_profile_sensor_data)
		self.create_subscription(PoseStamped, "/model/basket_array/pose", self.basket_array_callback, qos_profile)


		self.thrust_data = {
			'back_left': [],
			'back_right': [],
			'front_left': [],
			'front_right': []
		}
		for thruster in self.thrust_data.keys():
			self.create_subscription(Float64, f"/flippy/thrusters/{thruster}/thrust", lambda msg, thru=thruster: self.thrust_callback(msg, thru), qos_profile_sensor_data)
		
		
		# Subscribers for individual basket positions
		self.basket_subscribers = []
		self.num_columns = 3
		for b in range(self.num_baskets):
			for c in range(self.num_columns):  # Assuming basket_{b+1}_c
				sub = self.create_subscription(TFMessage, f"/model/basket_array/model/basket_{b+1}_{c+1}/pose", 
											lambda msg, r=b, c=c: self.basket_callback(msg, r, c), qos_profile)
				
				self.basket_subscribers.append(sub)



		# subscribe to contact
		self.create_subscription(Contacts, "/flippy/left_contact", self.left_contact_callback, qos_profile_sensor_data)
		self.create_subscription(Contacts, "/flippy/right_contact", self.right_contact_callback, qos_profile_sensor_data)

		self.contacts = {
			'left': [[0, 0.0]],
			'right': [[0, 0.0]]
		}

		# self.baskets_sub = self.create_subscription(Path, '/basket_positions', self.baskets_callback, qos_profile_sensor_data)
		# self.baskets = np.zeros((self.num_baskets, 3))  # [x, y, yaw] for each basket

		# Store basket positions (local frame)
		self.basket_positions = np.zeros((self.num_baskets, self.num_columns, 3), dtype=object)  # each entry will be [x, y, yaw] or None
		# Store basket array world transform
		self.array_position = None
		self.array_orientation = None
		
		# World frame basket positions
		self.baskets = np.zeros((self.num_baskets, self.num_columns, 3), dtype=object)  # [x, y, yaw] for each basket
		# self.num_subPoints = 3  # number of subpoints per basket
		# self.points_withSubpoints = np.zeros((self.num_baskets*self.num_subPoints, 3))  # [x, y, yaw] for each basket with subpoints
		self.baskets_over_time = []
		self.basketCount = 0

		self.foundGoal = False
		self.foundPose = False

		self.get_logger().info(f"NoPlotPose node initialized")


	# def baskets_callback(self, msg: Path):
	# 	pts = []
	# 	for p in msg.poses:
	# 		q = p.pose.orientation
	# 		_, _, yaw = quaternion_to_euler(q.w, q.x, q.y, q.z)
	# 		pts.append([p.pose.position.x, p.pose.position.y, yaw])

	# 	self.baskets = np.array(pts) 
	# 	yaws = self.baskets[:, 2]
	# 	yaws_unwrapped = np.unwrap(yaws)
	# 	self.baskets = np.column_stack((self.baskets[:, :2], yaws_unwrapped))

	def left_contact_callback(self, msg: Contacts):
		norm = 0.0
		for contact in msg.contacts:
			wrenches = contact.wrenches
			for wrench in wrenches:
				x = wrench.body_1_wrench.force.x
				y = wrench.body_1_wrench.force.y
				z = wrench.body_1_wrench.force.z

				norm += np.sqrt(x**2 + y**2 + z**2)
		
		t = self.get_clock().now().to_msg().sec + self.get_clock().now().to_msg().nanosec * 10**(-9) # is this real or sim
		self.contacts['left'].append([t, norm])
		
	def right_contact_callback(self, msg: Contacts):
		norm = 0.0
		# self.get_logger().info(f"Right contact message received with {len(msg.contacts)} contacts")
		for contact in msg.contacts:
			# self.get_logger().info(f"Processing contact with {len(contact.wrenches)} wrenches")
			wrenches = contact.wrenches
			for wrench in wrenches:
				x = wrench.body_1_wrench.force.x
				y = wrench.body_1_wrench.force.y
				z = wrench.body_1_wrench.force.z

				norm += np.sqrt(x**2 + y**2 + z**2)
		# self.get_logger().info(f"Right contact force norm: {norm}")	
		t = self.get_clock().now().to_msg().sec + self.get_clock().now().to_msg().nanosec * 10**(-9)
		self.contacts['right'].append([t, norm])


	def update_thruster(self, msg, thruster):
		# clip value between -100 and 100
		if abs(msg.data) < 1000:
			if msg.data < -100:
				msg.data = -100.0
			elif msg.data > 100:
				msg.data = 100.0
			if thruster != 'front_left':  # Invert corresponding thrusters to match with physical setup
				msg.data = -msg.data
			return msg.data + 1500  # Assuming msg.data is in range -100 to 100
		return msg.data

	def thrust_callback(self, msg, thruster):
		t = self.get_clock().now().to_msg().sec + self.get_clock().now().to_msg().nanosec * 10**(-9)
		self.thrust_data[thruster].append([t, self.update_thruster(msg, thruster)])

	def basket_array_callback(self, msg):
		if msg.header.frame_id in ('sydney_regatta', 'world', 'map'):
			# self.get_logger().info("Received basket array pose message")
			# self.get_logger().info(msg)
			translation = msg.pose.position
			self.array_position = np.array([translation.x, translation.y, translation.z])
			quaternion = msg.pose.orientation
			_, _, self.array_orientation = quaternion_to_euler(quaternion.w, quaternion.x, quaternion.y, quaternion.z)

			self.update_world_positions()

	def basket_callback(self, msg, row_idx, col_idx):
		"""Store individual basket position (in local frame)"""
		translation = msg.transforms[0].transform.translation
		quaternion = msg.transforms[0].transform.rotation
		_, _, yaw = quaternion_to_euler(quaternion.w, quaternion.x, quaternion.y, quaternion.z)

		self.basket_positions[row_idx][col_idx] = np.array([translation.x, translation.y, yaw])

		self.update_world_positions()

	def update_world_positions(self):
		"""Convert basket positions from local frame to world frame"""
		
		
		if self.array_position is None or self.array_orientation is None:
			return
		
		self.basketCount += 1
		for row in range(self.num_baskets):
			for col in range(self.num_columns):
				basket_pos = self.basket_positions[row][col]

				if basket_pos is not None:
					# Rotate local position by array orientation
					cos_theta = np.cos(self.array_orientation)
					sin_theta = np.sin(self.array_orientation)

					# self.get_logger().info(f"Transforming basket {i+1} position {np.round(basket_pos,2)} to world frame")

					x_world = self.array_position[0] + basket_pos[0] * cos_theta - basket_pos[1] * sin_theta
					y_world = self.array_position[1] + basket_pos[0] * sin_theta + basket_pos[1] * cos_theta
					yaw_world = self.array_orientation + basket_pos[2]

					self.baskets[row][col] = np.array([x_world, y_world, yaw_world])
		
		if self.basketCount % 500 == 0:
			self.baskets_over_time.append(self.baskets.copy())
					# self.points_withSubpoints[i*self.num_subPoints:(i+1)*self.num_subPoints, :] = self.get_basket_subpoints(self.points[i])


	def path_callback(self, msg):
		# self.get_logger().info(f"Received reference path with {len(msg.poses)} poses")
		path = msg.poses  # Store the path poses for later use

		# for pose in path:
		# 	q = pose.pose.orientation
		# 	_, _, yaw = quaternion_to_euler(q.w, q.x, q.y, q.z)
		# 	self.path_poses.append([pose.pose.position.x, pose.pose.position.y, yaw])
		# self.path_poses = np.concatenate(self.path_poses, axis=0)

	def goal_callback(self, msg):
		# self.foundGoal = True
		# get timestamp
		t = msg.header.stamp.sec + msg.header.stamp.nanosec * 10**(-9)
		t = self.get_clock().now().to_msg().sec + self.get_clock().now().to_msg().nanosec * 10**(-9)
		# if self.foundPose:
		q = msg.pose.orientation
		_, _, yaw = quaternion_to_euler(q.w, q.x, q.y, q.z)
		self.path_poses['x'].append([t, msg.pose.position.x])
		self.path_poses['y'].append([t, msg.pose.position.y])
		self.path_poses['yaw'].append([t, yaw])


	def pose_callback(self, msg):
		# self.foundPose = True
		# if self.foundGoal:
		t = msg.transforms[0].header.stamp.sec + msg.transforms[0].header.stamp.nanosec * 10**(-9)
		t = self.get_clock().now().to_msg().sec + self.get_clock().now().to_msg().nanosec * 10**(-9)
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
		self.pose['x'].append([t, self.x])
		self.pose['y'].append([t, self.y])
		self.pose['z'].append([t, self.z])
		self.pose['roll'].append([t, self.roll])
		self.pose['pitch'].append([t, self.pitch])
		self.pose['yaw'].append([t, self.yaw - np.pi/2])


	def plotPose(self):

		self.pose['x'] = np.array(self.pose['x'])
		self.pose['y'] = np.array(self.pose['y'])
		self.pose['z'] = np.array(self.pose['z'])
		self.pose['roll'] = np.array(self.pose['roll'])
		self.pose['pitch'] = np.array(self.pose['pitch'])	
		self.pose['yaw'] = np.array(self.pose['yaw'])
		self.path_poses['x'] = np.array(self.path_poses['x'])
		self.path_poses['y'] = np.array(self.path_poses['y'])
		self.path_poses['yaw'] = np.array(self.path_poses['yaw'])

		self.get_logger().info("Generating plots...")
		self.get_logger().info(f"Pose x shape: {self.pose['x'].shape}, Path x shape: {self.path_poses['x'].shape}")

		np.save('pose_x.npy', self.pose['x'])
		np.save('pose_y.npy', self.pose['y'])
		np.save('pose_yaw.npy', self.pose['yaw'])
		np.save('path_x.npy', self.path_poses['x'])
		np.save('path_y.npy', self.path_poses['y'])
		np.save('path_yaw.npy', self.path_poses['yaw'])
		np.save('pose_z.npy', self.pose['z'])
		np.save('pose_roll.npy', self.pose['roll'])
		np.save('pose_pitch.npy', self.pose['pitch'])



		# make separate plots for all 6 dof
		# plt.figure()
		# plt.subplot(3, 1, 1)
		# plt.plot(self.pose['x'][:, 0], self.pose['x'][:, 1], label='X Position')
		# plt.plot(self.path_poses['x'][:, 0], self.path_poses['x'][:, 1], label='Path X', linestyle='--')
		# plt.title('X Position Over Time')
		# plt.xlabel('Time (arbitrary units)')
		# plt.ylabel('X Position (meters)')		
		# plt.grid()
		# plt.subplot(3, 1, 2)
		# plt.plot(self.pose['y'][:, 0], self.pose['y'][:, 1], label='Y Position')
		# plt.plot(self.path_poses['y'][:, 0], self.path_poses['y'][:, 1], label='Path Y', linestyle='--')
		# plt.title('Y Position Over Time')
		# plt.xlabel('Time (arbitrary units)')
		# plt.ylabel('Y Position (meters)')		
		# plt.grid()
		# plt.subplot(3, 1, 3)
		# plt.plot(self.pose['z'], label='Z Position')
		# plt.title('Z Position Over Time')
		# plt.xlabel('Time (arbitrary units)')
		# plt.ylabel('Z Position (meters)')		
		# plt.grid()
		# plt.subplot(3, 2, 4)
		# plt.plot(self.pose['roll'], label='Roll')
		# plt.title('Roll Over Time')
		# plt.xlabel('Time (arbitrary units)')
		# plt.ylabel('Roll (radians)')		
		# plt.grid()
		# plt.subplot(3, 2, 5)
		# plt.plot(self.pose['pitch'], label='Pitch')
		# plt.title('Pitch Over Time')
		# plt.xlabel('Time (arbitrary units)')
		# plt.ylabel('Pitch (radians)')		
		# plt.grid()
		# plt.subplot(3, 2, 6)
		# plt.plot(self.pose['yaw'][:, 0], self.pose['yaw'][:, 1], label='Yaw')
		# plt.plot(self.path_poses['yaw'][:, 0], self.path_poses['yaw'][:, 1], label='Path Yaw', linestyle='--')
		# plt.title('Yaw Over Time')
		# plt.xlabel('Time (arbitrary units)')
		# plt.ylabel('Yaw (radians)')		
		# plt.grid()
		# plt.tight_layout()

		

		# plt.show()	

	def plotXY(self):	

		np.save('baskets_over_time.npy', np.array(self.baskets_over_time))

		# plt.figure()
		# plt.plot(self.pose['x'][:, 1], self.pose['y'][:, 1], label='2D Trajectory')
		# plt.title('2D Trajectory (X vs Y)')
		# plt.xlabel('X Position (meters)')
		# plt.ylabel('Y Position (meters)')
		
		# plot basket positions
		# self.get_logger().info(f"{np.round(self.baskets,2)}")
		# for row in range(self.num_baskets):
		# 	for col in range(self.num_columns):
		# 		plt.plot(self.baskets[row, col, 0], self.baskets[row, col, 1], 'ro')
		# 		plt.text(self.baskets[row, col, 0], self.baskets[row, col, 1], f'Basket {row+1}')
		# 		# plot rectangle around each basket to represent basket size
		# 		basket_length = 0.85  # meters
		# 		basket_width = 0.6  # meters
		# 		cos_yaw = np.cos(self.baskets[row, col, 2])
		# 		sin_yaw = np.sin(self.baskets[row, col, 2])
		# 		# Calculate rectangle corners
		# 		corners = np.array([
		# 			[-basket_length/2, -basket_width/2],
		# 			[-basket_length/2, basket_width/2],
		# 			[basket_length/2, basket_width/2],
		# 			[basket_length/2, -basket_width/2],
		# 			[-basket_length/2, -basket_width/2]  # Close the rectangle
		# 		])
		# 		# Rotate and translate corners
		# 		rotation_matrix = np.array([[cos_yaw, -sin_yaw],
		# 									[sin_yaw, cos_yaw]])
		# 		rotated_corners = corners @ rotation_matrix.T
		# 		translated_corners = rotated_corners + self.baskets[row, col, 0:2]
		# 		# create a shape and plot gray boxes
		# 		plt.fill(translated_corners[:, 0], translated_corners[:, 1], 'gray', alpha=0.5)
		# 		plt.plot(translated_corners[:, 0], translated_corners[:, 1], 'k-')	

		# plt.axis('equal')
		# plt.grid()

		# plt.show()
		
	def plotThrusters(self):

		self.thrust_data['back_left'] = np.array(self.thrust_data['back_left'])
		self.thrust_data['back_right'] = np.array(self.thrust_data['back_right'])
		self.thrust_data['front_left'] = np.array(self.thrust_data['front_left'])
		self.thrust_data['front_right'] = np.array(self.thrust_data['front_right'])

		np.save('thrust_back_left.npy', self.thrust_data['back_left'])
		np.save('thrust_back_right.npy', self.thrust_data['back_right'])
		np.save('thrust_front_left.npy', self.thrust_data['front_left'])
		np.save('thrust_front_right.npy', self.thrust_data['front_right'])

		# plt.figure()
		# plt.subplot(2,2,1)
		# plt.plot(self.thrust_data['front_left'][:,0], self.thrust_data['front_left'][:,1], label='Front Left Thruster')
		# plt.title('Front Left Thruster Output Over Time')
		# plt.xlabel('Time (arbitrary units)')
		# plt.ylabel('Thrust Output')
		# plt.legend()
		# plt.grid()
		# plt.subplot(2,2,2)
		# plt.plot(self.thrust_data['front_right'][:,0], self.thrust_data['front_right'][:,1], label='Front Right Thruster')
		# plt.title('Front Right Thruster Output Over Time')
		# plt.xlabel('Time (arbitrary units)')
		# plt.ylabel('Thrust Output')	
		# plt.legend()
		# plt.grid()
		# plt.subplot(2,2,3)
		# plt.plot(self.thrust_data['back_left'][:,0], self.thrust_data['back_left'][:,1], label='Back Left Thruster')
		# plt.title('Back Left Thruster Output Over Time')
		# plt.xlabel('Time (arbitrary units)')
		# plt.ylabel('Thrust Output')
		# plt.legend()
		# plt.grid()
		# plt.subplot(2,2,4)
		# plt.plot(self.thrust_data['back_right'][:,0], self.thrust_data['back_right'][:,1], label='Back Right Thruster')
		# plt.title('Back Right Thruster Output Over Time')
		# plt.xlabel('Time (arbitrary units)')
		# plt.ylabel('Thrust Output')
		# plt.legend()
		# plt.grid()
		# plt.show()


	def plotContacts(self):
		self.contacts['left'] = np.array(self.contacts['left'])
		self.contacts['right'] = np.array(self.contacts['right'])

		self.get_logger().info("Displaying contact force plots...")
		self.get_logger().info(f"Contacts left shape: {self.contacts['left'].shape}, Contacts right shape: {self.contacts['right'].shape}")

		np.save('contacts_left.npy', self.contacts['left'])
		np.save('contacts_right.npy', self.contacts['right'])

		# total contact force

		
		# if self.contacts['left'].shape[0] > self.contacts['right'].shape[0]:
		# 	contact_times = self.contacts['left'][:, 0]
		# 	self.contacts['right'] = np.pad(self.contacts['right'], ((0, self.contacts['left'].shape[0] - self.contacts['right'].shape[0]), (0, 0)), mode='edge')	
		# else:
		# 	contact_times = self.contacts['right'][:, 0]
		# 	self.contacts['left'] = np.pad(self.contacts['left'], ((0, self.contacts['right'].shape[0] - self.contacts['left'].shape[0]), (0, 0)), mode='edge')

		# contacts = self.contacts['left'][:, 1] + self.contacts['right'][:, 1]
	
		

		# total contact force
		# total_force = np.sum(contacts)
		# self.get_logger().info(f"Total contact force over simulation: {total_force} N, contacts shape {contacts.shape}")

		# plt.figure()
		# plt.subplot(2,1,1)
		# plt.plot(self.contacts['left'][:,0], self.contacts['left'][:,1], label='Left Contact Force')
		# plt.title('Left Contact Force Over Time')
		# plt.xlabel('Time (arbitrary units)')
		# plt.ylabel('Contact Force (N)')
		# plt.legend()
		# plt.grid()
		# plt.subplot(2,1,2)
		# plt.plot(self.contacts['right'][:,0], self.contacts['right'][:,1], label='Right Contact Force')
		# plt.title('Right Contact Force Over Time')
		# plt.xlabel('Time (arbitrary units)')
		# plt.ylabel('Contact Force (N)')
		# plt.legend()
		# plt.grid()

		# plt.figure()
		# plt.plot(contact_times, contacts, label='Total Contact Force')
		# plt.title('Total Contact Force Over Time')
		# plt.xlabel('Time (arbitrary units)')
		# plt.ylabel('Contact Force (N)')
		# plt.legend()
		# plt.grid()

		# plt.show()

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
	node = NoPlotPose()
	node.get_logger().info("NoPlotPose started")

	try:
		rclpy.spin(node)
	except KeyboardInterrupt:
		node.get_logger().info("KeyboardInterrupt")
	except Exception as e:
		node.get_logger().error(f'Unhandled exception: {e}')
	finally:
		node.get_logger().info("NoPlotPose shutting down")
		node.plotPose()
		node.plotXY()
		node.plotThrusters()
		node.plotContacts()

		node.destroy_node()
		if rclpy.ok():
			
			rclpy.shutdown()

if __name__ == "__main__":
	main()
	