

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
import numpy as np
from std_msgs.msg import Float64
from tf2_msgs.msg import TFMessage
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy


class StaticReference(Node):
	def __init__(self):

		super().__init__('static_reference')

		qos_profile = QoSProfile(
			reliability=ReliabilityPolicy.RELIABLE,
			durability=DurabilityPolicy.VOLATILE,  # Or TRANSIENT_LOCAL if needed
			depth=10  # Queue depth
		)

		# Publisher
		self.pub_reference = self.create_publisher(TFMessage, "/reference_pose", qos_profile_sensor_data)

		while True:

			self.ref_x = float(-510.5)
			self.ref_y = float(170.0)
			self.ref_yaw = float(0.0)
			self.pub()

	def pub(self):
		reference_msg = TFMessage()

		reference_msg.transforms = []
		from geometry_msgs.msg import TransformStamped
		transform = TransformStamped()
		transform.header.stamp = self.get_clock().now().to_msg()
		transform.header.frame_id = "world"
		transform.child_frame_id = "reference"
		transform.transform.translation.x = self.ref_x
		transform.transform.translation.y = self.ref_y
		transform.transform.translation.z = 0.0

		q = euler_to_quaternion(0.0, 0.0, self.ref_yaw)
		transform.transform.rotation.w = q[0]
		transform.transform.rotation.x = q[1]
		transform.transform.rotation.y = q[2]
		transform.transform.rotation.z = q[3]
		reference_msg.transforms.append(transform)

		self.pub_reference.publish(reference_msg)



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
	node = StaticReference()
	node.get_logger().info("StaticReference started")

	try:
		rclpy.spin(node)
	except KeyboardInterrupt:
		node.get_logger().info("KeyboardInterrupt")
	except Exception as e:
		node.get_logger().error(f'Unhandled exception: {e}')
	finally:
		node.get_logger().info("StaticReference shutting down")
		node.destroy_node()
		if rclpy.ok():
			
			rclpy.shutdown()

if __name__ == "__main__":
	main()
