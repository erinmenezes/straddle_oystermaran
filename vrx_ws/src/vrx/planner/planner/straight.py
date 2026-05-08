
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
import numpy as np
import math
from std_msgs.msg import Float64
from tf2_msgs.msg import TFMessage
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped

'''

    StraightPath Node
    ---------------------
    A simple path planner that publishes a straight-line path from the current pose to a fixed goal
'''

class StraightPath(Node):
    def __init__(self):

        super().__init__('straight_path')

        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            depth=10
        )

        # Publishers
        self.pub_reference = self.create_publisher(TFMessage, "/reference_pose", qos_profile_sensor_data)
        self.pub_path = self.create_publisher(Path, "/reference_path", qos_profile_sensor_data)

        # Subscriber
        self.create_subscription(TFMessage, "/model/flippy/pose", self.pose_callback, qos_profile_sensor_data)

        # Replanning / goal state
        self.replan_count = 0
        self.max_replan = 5
        # default goal: x, y, yaw
        self.curr_goal = np.array([10.0, 0.0, 0.0], dtype=float)
        self.ship_actual_path = ([], [])

        self.get_logger().info('StraightPath node initialized')

    def pose_callback(self, msg: TFMessage):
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

        # Current pose vector
        pos = np.array([self.x, self.y, self.yaw], dtype=float)

        # Simple replan/publish behavior: publish a straight Path from current pose to curr_goal
        if self.replan_count < self.max_replan:
            path_msg = Path()
            path_msg.header.stamp = self.get_clock().now().to_msg()
            path_msg.header.frame_id = "map"

            # start pose
            start = PoseStamped()
            start.header = path_msg.header
            start.pose.position.x = float(self.x)
            start.pose.position.y = float(self.y)
            start.pose.position.z = float(self.z)

            # end pose from curr_goal
            end = PoseStamped()
            end.header = path_msg.header
            end.pose.position.x = float(self.curr_goal[0])
            end.pose.position.y = float(self.curr_goal[1])
            end.pose.position.z = 0.0

            path_msg.poses = [start, end]

            self.pub_path.publish(path_msg)
            self.replan_count += 1
            self.get_logger().info(f'Published path replans={self.replan_count}/{self.max_replan}')

        # Optionally track ship actual path
        self.ship_actual_path[0].append(self.x)
        self.ship_actual_path[1].append(self.y)


def quaternion_to_euler(w, x, y, z):
    """Return roll, pitch, yaw from quaternion (w, x, y, z)."""
    # roll (x-axis rotation)
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    # pitch (y-axis rotation)
    sinp = 2.0 * (w * y - x * z)
    if abs(sinp) >= 1.0:
        pitch = math.copysign(math.pi / 2.0, sinp)
    else:
        pitch = math.asin(sinp)

    # yaw (z-axis rotation)
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)

    return [roll, pitch, yaw]


def main(args=None):
    rclpy.init(args=args)
    node = StraightPath()
    node.get_logger().info("StraightPath started")

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("KeyboardInterrupt")
    except Exception as e:
        node.get_logger().error(f'Unhandled exception: {e}')
    finally:
        node.get_logger().info("StraightPath shutting down")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
