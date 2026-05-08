import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
import numpy as np
from std_msgs.msg import Float64
from tf2_msgs.msg import TFMessage
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped
from geometry_msgs.msg import TransformStamped


# get basket positions from /model/basket_arraybasket_X/pose topics
# get world position fo basket array
# convert all basket positions to world frame
# create path message with basket positions
# publish path message to /reference_path
# publish current target basket to /reference_pose as TFMessage




class LooseBasketPath(Node):
    def __init__(self):

        super().__init__('loose_basket_path')

        self.declare_parameter('num_baskets', 1)
        self.num_baskets = self.get_parameter('num_baskets').get_parameter_value().integer_value

        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            depth=10
        )

        # Publisher
        self.pub_reference = self.create_publisher(TFMessage, "/reference_pose", qos_profile)
        self.pub_path = self.create_publisher(Path, "/reference_path", qos_profile)

        self.create_subscription(TFMessage, "/model/flippy/pose", self.pose_callback, qos_profile_sensor_data)
        self.basket_subscribers = []
        # self.num_baskets = int(1)   
        for b in range(self.num_baskets):
            sub = self.create_subscription(TFMessage, f"/model/basket{b+1}/pose", 
                                           lambda msg, idx=b: self.basket_callback(msg, idx), qos_profile)
            self.basket_subscribers.append(sub)

        # Store basket positions 
        self.basket_positions = [None] * self.num_baskets  # list of np.arrays [x, y, yaw]
        # Store basket array world transform
        self.array_position = None
        self.array_orientation = None
        
        # World frame basket positions
        # self.points = np.zeros((self.num_baskets, 3))  # [x, y, yaw] for each basket
        
        self.current_goal_index = 0
        self.current_goal = self.basket_positions[self.current_goal_index]
        self.error = np.zeros((3,1))
        
        # Robot pose
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.poseFound = False
        
        self.num_subPoints = 7  # number of subpoints per basket
        self.basket_positions_withSubpoints = np.zeros((self.num_baskets*self.num_subPoints, 3))  # list of np.arrays with subpoints for each basket

        self.get_logger().info(f"BasketPath node initialized")


    def basket_callback(self, msg, basket_idx):
        """Store individual basket position (in local frame)"""
        translation = msg.transforms[0].transform.translation
        quaternion = msg.transforms[0].transform.rotation
        _, _, yaw = quaternion_to_euler(quaternion.w, quaternion.x, quaternion.y, quaternion.z)
        
        self.basket_positions[basket_idx] = np.array([translation.x, translation.y, yaw])

        self.basket_positions_withSubpoints[basket_idx*self.num_subPoints:(basket_idx+1)*self.num_subPoints, :] = self.get_basket_subpoints(self.basket_positions[basket_idx])
 
        self.current_goal = self.basket_positions_withSubpoints[self.current_goal_index]

        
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

        # determining if close enough to current goal
        self.error = self.current_goal - np.array([self.x, self.y, self.yaw])
        if np.linalg.norm(self.error[0:2]) < 0.6 and abs(self.error[2]) < 0.4: 
            # switch to next point
            if self.current_goal_index == len(self.basket_positions_withSubpoints) - 1:
                self.current_goal_index = self.current_goal_index # station keep at the last point
            else:
                self.current_goal_index += 1
            self.current_goal = self.basket_positions_withSubpoints[self.current_goal_index]
            self.get_logger().info(f"Switching to next goal: {self.current_goal}")
        
        self.pub()


    def create_path_msg(self):
        path_msg = Path()
        path_msg.header.stamp = self.get_clock().now().to_msg()
        path_msg.header.frame_id = "world"

        for point in self.basket_positions_withSubpoints:
            pose_stamped = PoseStamped()
            pose_stamped.header.stamp = self.get_clock().now().to_msg()
            pose_stamped.header.frame_id = "world"
            pose_stamped.pose.position.x = float(point[0])
            pose_stamped.pose.position.y = float(point[1])
            pose_stamped.pose.position.z = 0.0

            q = euler_to_quaternion(0.0, 0.0, point[2])
            pose_stamped.pose.orientation.w = q[0]
            pose_stamped.pose.orientation.x = q[1]
            pose_stamped.pose.orientation.y = q[2]
            pose_stamped.pose.orientation.z = q[3]

            path_msg.poses.append(pose_stamped)

        return path_msg


    def pub(self):
        reference_msg = TFMessage()

        reference_msg.transforms = []
        
        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = "world"
        transform.child_frame_id = "reference"
        transform.transform.translation.x = float(self.current_goal[0])
        transform.transform.translation.y = float(self.current_goal[1])
        transform.transform.translation.z = 0.0

        q = euler_to_quaternion(0.0, 0.0, self.current_goal[2])
        transform.transform.rotation.w = q[0]
        transform.transform.rotation.x = q[1]
        transform.transform.rotation.y = q[2]
        transform.transform.rotation.z = q[3]
        reference_msg.transforms.append(transform)

        self.pub_reference.publish(reference_msg) # publish current target basket as TFMessage
        self.pub_path.publish(self.create_path_msg()) # publish path message with basket positions


    def get_basket_subpoints(self, basket_pose):
        # take in basket pose in world frame
        x, y, yaw = basket_pose

        l = 0.85  # basket length

        subpoints = np.array([[x - 1.5*l*np.cos(yaw), y - 1.5*l*np.sin(yaw), yaw],
                              [x - l*np.cos(yaw), y - l*np.sin(yaw), yaw],
                              [x - (l/2)*np.cos(yaw), y - (l/2)*np.sin(yaw), yaw],
                              [x, y, yaw],
                              [x + (l/2)*np.cos(yaw), y + (l/2)*np.sin(yaw), yaw],
                              [x + l*np.cos(yaw), y + l*np.sin(yaw), yaw],
                              [x + 1.5*l*np.cos(yaw), y + 1.5*l*np.sin(yaw), yaw]])

        return subpoints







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
    node = LooseBasketPath()
    node.get_logger().info("LooseBasketPath started")

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("KeyboardInterrupt")
    except Exception as e:
        node.get_logger().error(f'Unhandled exception: {e}')
    finally:
        node.get_logger().info("LooseBasketPath shutting down")
        node.destroy_node()
        if rclpy.ok():
            
            rclpy.shutdown()

if __name__ == "__main__":
    main()



# TO TRY LATER
# def subscribe_to_baskets(self):
#     topics = self.get_topic_names_and_types()
#     for name, types in topics:
#         if "basket" in name:
#             # ensure type matches what you expect (tf2_msgs/msg/TFMessage)
#             if any(t.endswith('TFMessage') or t.endswith('tf2_msgs/msg/TFMessage') for t in types):
#                 # avoid late-binding by using functools.partial
#                 cb = functools.partial(self.generic_basket_callback, topic=name)
#                 sub = self.create_subscription(TFMessage, name, cb, qos_profile)
#                 # keep reference so it isn't GC'd
#                 if not hasattr(self, 'dynamic_subs'):
#                     self.dynamic_subs = {}
#                 self.dynamic_subs[name] = sub

# def generic_basket_callback(self, msg, topic):
#     # msg is a TFMessage; topic is the topic name string
#     self.get_logger().info(f"Got basket msg from {topic}")
#     # extract pose from msg.transforms[...] as your existing code does
#     # e.g. translation = msg.transforms[0].transform.translation


# self.create_timer(1.0, self._scan_for_baskets)

# def _scan_for_baskets(self):
#     self.subscribe_to_baskets()