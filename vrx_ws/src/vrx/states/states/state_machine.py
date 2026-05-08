import rclpy
from rclpy.node import Node

# from state_update.msg import StateUpdate

from std_msgs.msg import String, Float32
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path

from .state import State 
import math
import numpy as np


# notes
# reference path --> all basket points and subpoints --> what LOS will follow
# I want next path point to be the next basket center point.
    # have to associate the path points with basket centers
    # perhaps in LOS planner, when publishing next path point, check which basket center is next up --> so should maybe publish current goal basket and next goal basket

class StateMachine(Node):
    def __init__(self):

        super().__init__('state_machine')

        # declare parameters

        self.create_subscription(PoseStamped, "/model/flippy/pose", self.pose_callback, 10)
        self.create_subscription(Path, "/reference_path", self.path_callback, 10)
        self.create_subscription(Float32, "/yaw_error", self.yaw_error_callback, 10)
        self.create_subscription(PoseStamped, "/next_path_point", self.next_path_point_callback, 10)
        self.create_subscription(Path, "/basket_positions", self.basket_positions_callback, 10)

        # Publisher
        self.pub_state = self.create_publisher(String, "/state", 10)

        # Initialize variables
        self.flippy_pos = np.array([0.0, 0.0, 0.0])  # x, y, yaw
        self.baskets = np.zeros((0, 3))  # x, y, yaw for each basket

        # Initialize state
        self.state = "IDLE"
        self.change_state(self.state)
        self.get_logger().info(f"Initial state: {self.state}")


    def change_state(self, new_state):
        self.state = new_state
        state_msg = String()
        state_msg.data = self.state
        self.pub_state.publish(state_msg)
        self.get_logger().info(f"State changed to: {self.state}")

    def print_state(self):
        self.get_logger().info(f"Current state: {self.state}")

    def in_state(self, query_state):
        return self.state == query_state
    

    ## TRANSITION CONDITIONS

    def yaw_error_callback(self, msg):
        yaw_error_threshold = 0.1  # radians
        if abs(msg.data) > yaw_error_threshold and self.in_state("PRE-ALIGN"):
            self.change_state("PRE-ALIGN")
        elif abs(msg.data) <= yaw_error_threshold and self.in_state("PRE-ALIGN"):
            self.change_state("APPROACHING")


    def next_path_point_callback(self, msg: PoseStamped):
        x_tolerance = 1.0  # meters
        y_tolerance = 0.05  # meters
        yaw_tolerance = 0.05  # radians
        if self.in_state("APPROACHING"):
            dx = msg.pose.position.x - self.flippy_pos[0]
            dy = msg.pose.position.y - self.flippy_pos[1]
            # Rotate into robot frame using the true world yaw (self.yaw)
            relative_x = dx * np.cos(self.flippy_pos[2]) + dy * np.sin(self.flippy_pos[2])
            relative_y = dx * -1 * np.sin(self.flippy_pos[2]) + dy * np.cos(self.flippy_pos[2])

            q = msg.pose.orientation
            _, _, goal_yaw = quaternion_to_euler(q.w, q.x, q.y, q.z)

            if relative_x <= x_tolerance and abs(relative_y) <= y_tolerance and abs(normalize_angle(goal_yaw - self.flippy_pos[2])) <= yaw_tolerance and [msg.pose.position.x, msg.pose.position.y] in self.baskets[:, :2]:
                self.change_state("CENTERING")
        
    def basket_positions_callback(self, msg: Path):
        pts = []
        for p in msg.poses:
            q = p.pose.orientation
            _, _, yaw = quaternion_to_euler(q.w, q.x, q.y, q.z)
            pts.append([p.pose.position.x, p.pose.position.y, yaw])

        self.baskets = np.array(pts) 
        yaws = self.baskets[:, 2]
        yaws_unwrapped = np.unwrap(yaws)
        self.baskets = np.column_stack((self.baskets[:, :2], yaws_unwrapped))

        
    def pose_callback(self, msg):
        t = msg.transforms[0].transform
        x = float(t.translation.x)
        y = float(t.translation.y)
        q = t.rotation
        _, _, yaw = quaternion_to_euler(q.w, q.x, q.y, q.z)

        self.flippy_pos = np.array([x, y, yaw - np.pi/2])

    def path_callback(self, msg):

        pass



def normalize_angle(angle):
	"""Normalize angle to be within [-pi, pi]."""
	return (angle + np.pi) % (2 * np.pi) - np.pi

def quaternion_to_euler(w, x, y, z):
    """Standard quaternion to roll, pitch, yaw conversion."""
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (w * y - z * x)
    if abs(sinp) >= 1.0:
        pitch = math.copysign(math.pi / 2.0, sinp)
    else:
        pitch = math.asin(sinp)

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)

    return [roll, pitch, yaw]

def main(args=None):
    rclpy.init(args=args)

    try:
        node = StateMachine()
        node.get_logger().info("StateMachine started")
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("KeyboardInterrupt")
    except Exception as e:
        node.get_logger().error(f'Unhandled exception: {e}')
    finally:
        node.get_logger().info("StateMachine shutting down")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


