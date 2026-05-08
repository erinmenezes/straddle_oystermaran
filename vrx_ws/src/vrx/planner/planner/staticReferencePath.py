

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
import numpy as np
from std_msgs.msg import Float64
from tf2_msgs.msg import TFMessage
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped


class StaticReferencePath(Node):
	def __init__(self):

		super().__init__('static_reference_path')

		qos_profile = QoSProfile(
			reliability=ReliabilityPolicy.RELIABLE,
			durability=DurabilityPolicy.VOLATILE,  # Or TRANSIENT_LOCAL if needed
			depth=10  # Queue depth
		)

		# Publisher
		self.pub_reference = self.create_publisher(TFMessage, "/reference_pose", qos_profile_sensor_data)
		self.pub_path = self.create_publisher(Path, "/reference_path", qos_profile_sensor_data)

		# Subscriber
		# self.create_subscription(TFMessage, "/model/flippy/pose", self.pose_callback, qos_profile_sensor_data)

		## PID YAW TEST
		# self.points = np.array([[-523.0, 170.8, np.pi/2],
		# 						[-523.0, 170.8, 3*np.pi/4],
		# 						[-523.0, 170.8, np.pi/4],
		# 						[-523.0, 170.8, -np.pi/2],
		# 						[-523.0, 170.8, 0]])
		
		## PID SURGE TEST
		self.points = np.array([[-520.0, 170.8, 0],
								[-512.0, 170.8, 0],
								[-524.0, 170.8, 0],
								[-525.0, 170.8, 0],
								[-520.0, 170.8, 0]])
		
		## PID SWAY TEST
		# self.points = np.array([[-523.0, 170.8, 0],
		# 						[-523.0, 172.8, 0],
		# 						[-523.0, 175.8, 0],
		# 						[-523.0, 168.8, 0],
		# 						[-523.0, 170.8, 0]])

		# self.points = np.array([[0.0, -0.42, -3*np.pi/4],
		# 						[0.0, -0.42, -np.pi/4],
		# 						[0.0, -0.42, np.pi/4],
		# 						[0.0, -0.42, 3*np.pi/4]])
		# self.points = np.array([[0.0, 0.0, 0.0]])
			
			# [0.0, -0.40, np.pi/2],
			# 					[0.0, -0.10, np.pi/2],
			# 					[0.0, -0.40, np.pi/2],
			# 					[0.0, -0.00, np.pi/2]])
		
		self.get_logger().info(f"size of self.points: {self.points.shape}")
		
		self.current_goal_index = 0
		self.current_goal = self.points[self.current_goal_index]
		self.error = np.zeros((3,1))

		while True:
			self.pub()
			rclpy.spin_once(self, timeout_sec=0.1)  # Adjust the timeout as needed


		

	def create_path_msg(self):
		path_msg = Path()
		path_msg.header.stamp = self.get_clock().now().to_msg()
		path_msg.header.frame_id = "world"

		
		for point in self.points:
			pose_stamped = PoseStamped()
			pose_stamped.header.stamp = self.get_clock().now().to_msg()
			pose_stamped.header.frame_id = "world"
			pose_stamped.pose.position.x = point[0]
			pose_stamped.pose.position.y = point[1]
			pose_stamped.pose.position.z = 0.0

			q = euler_to_quaternion(0.0, 0.0, point[2])
			pose_stamped.pose.orientation.w = q[0]
			pose_stamped.pose.orientation.x = q[1]
			pose_stamped.pose.orientation.y = q[2]
			pose_stamped.pose.orientation.z = q[3]

			path_msg.poses.append(pose_stamped)

		return path_msg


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
		# t = msg.transforms[0].header.stamp.nanosec * 10**(-9)
		# self.dt = t - self.last_t
		# self.last_t = t

		self.error = self.current_goal - np.array([self.x, self.y, self.yaw])
		# self.get_logger().info(f"Error: {self.error}, Error norm: {np.linalg.norm(self.error[0:2])}")
		if np.linalg.norm(self.error[0:2]) < 1.0:
			# switch to next point
			if self.current_goal_index == len(self.points) - 1:
				self.current_goal_index = self.current_goal_index # station keep at the last point
			else:
				self.current_goal_index += 1
			self.current_goal = self.points[self.current_goal_index]
			# self.get_logger().info(f"Switching to next goal: {self.current_goal}")
		
		for i in range(len(self.points)):
			self.points[i, 0] = self.x
			self.points[i, 1] = self.y
		# self.get_logger().info(f"Updated path points: \n {self.points}")
		self.pub()

	def pub(self):
		reference_msg = TFMessage()

		reference_msg.transforms = []
		from geometry_msgs.msg import TransformStamped
		transform = TransformStamped()
		transform.header.stamp = self.get_clock().now().to_msg()
		transform.header.frame_id = "world"
		transform.child_frame_id = "reference"
		transform.transform.translation.x = self.current_goal[0]
		transform.transform.translation.y = self.current_goal[1]
		transform.transform.translation.z = 0.0

		q = euler_to_quaternion(0.0, 0.0, self.current_goal[2])
		transform.transform.rotation.w = q[0]
		transform.transform.rotation.x = q[1]
		transform.transform.rotation.y = q[2]
		transform.transform.rotation.z = q[3]
		reference_msg.transforms.append(transform)

		self.pub_reference.publish(reference_msg)
		self.pub_path.publish(self.create_path_msg())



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
	node = StaticReferencePath()
	node.get_logger().info("StaticReferencePath started")

	try:
		rclpy.spin(node)
	except KeyboardInterrupt:
		node.get_logger().info("KeyboardInterrupt")
	except Exception as e:
		node.get_logger().error(f'Unhandled exception: {e}')
	finally:
		node.get_logger().info("StaticReferencePath shutting down")
		node.destroy_node()
		if rclpy.ok():
			
			rclpy.shutdown()

if __name__ == "__main__":
	main()
