import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
import numpy as np
from std_msgs.msg import Float64
from tf2_msgs.msg import TFMessage
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped, PoseArray


# get basket positions from /model/basket_arraybasket_X/pose topics
# get world position fo basket array
# convert all basket positions to world frame
# create path message with basket positions
# publish path message to /reference_path
# publish current target basket to /reference_pose as TFMessage




class BasketPath(Node):
    '''
        BasketPath generates reference path for the robot to follow based on the positions of the baskets in the environment. It subscribes to the following topics:
            - /model/basket_array/pose: Provides the world position and orientation of the entire basket array.
            - /model/basket_array/model/basket_X_Y/pose: Provides the local position and orientation of each individual basket in the array, where X is the row number and Y is the column number.
            - /model/flippy/pose: Provides the current pose of the robot (Flippy) in the world frame.

        The node processes the basket positions to compute their world frame coordinates, generates a path that includes subpoints along the approach to each basket, and publishes this path to the following topics:
            - /reference_path: A Path message containing the sequence of poses for the robot to follow.
            - /reference_pose: A TFMessage containing the current target pose for the robot to aim for, which is updated as the robot reaches each point in the path.
            - /basket_positions: A PoseArray message containing the world positions of all the baskets for visualization purposes.

        The node also includes logic to determine when the robot has reached a target point and to switch to the next point in the path accordingly. The implementation takes into account the orientation of the basket array to correctly transform local basket positions to world coordinates.
    '''
    def __init__(self):

        super().__init__('basket_path')

        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            depth=10
        )

        ## Parameters
        self.declare_parameter('num_baskets', 6)
        self.num_baskets = int(self.get_parameter('num_baskets').value)
        self.declare_parameter('num_basket_rows', 6)
        self.num_basket_rows = self.get_parameter('num_basket_rows').get_parameter_value().integer_value
        self.declare_parameter('num_basket_cols', 3)
        self.num_basket_cols = self.get_parameter('num_basket_cols').get_parameter_value().integer_value
        self.declare_parameter('skippy', False) # if true, use shorter subpoint spacing for skippy
        self.isSkippy = self.get_parameter('skippy').get_parameter_value().bool_value 
    
        ## Publishers
        self.pub_reference = self.create_publisher(TFMessage, "/reference_pose", qos_profile)
        self.pub_path = self.create_publisher(Path, "/reference_path", qos_profile)
        self.pub_basket_positions = self.create_publisher(PoseArray, "/basket_positions", qos_profile)

        ## Subscribers
        self.create_subscription(PoseStamped, "/model/basket_array/pose", self.basket_array_callback, qos_profile) # Subscriber for basket array world position
        self.create_subscription(TFMessage, "/model/flippy/pose", self.pose_callback, qos_profile_sensor_data)

        self.basket_subscribers = []
        self.num_baskets = self.num_basket_rows * self.num_basket_cols  # total number of baskets
        for r in range(self.num_basket_rows): # Subscribers for individual basket positions
            for c in range(self.num_basket_cols):
                sub = self.create_subscription(TFMessage, f"/model/basket_array/model/basket_{r+1}_{c+1}/pose", 
                                               lambda msg, row_idx=r, col_idx=c: self.basket_callback(msg, row_idx, col_idx), qos_profile)
                self.basket_subscribers.append(sub)


        # Store basket array world transform
        self.array_position = None
        self.array_orientation = None

        # Store basket positions (local frame)
        self.basket_positions = [[None] * self.num_basket_cols for _ in range(self.num_basket_rows)]

        # World frame basket positions
        self.all_baskets = [[None] * self.num_basket_cols for _ in range(self.num_basket_rows)]
        self.points = np.zeros((self.num_basket_rows, 3))  # [x, y, yaw] for each basket

        self.num_subPoints = 3  # number of subpoints per basket
        self.points_withSubpoints = np.zeros((self.num_basket_rows*self.num_subPoints, 3))  # [x, y, yaw] for each basket with subpoints
        
        self.current_goal_index = 0
        self.current_goal = self.points[self.current_goal_index]
        self.error = np.zeros((3,1))
        
        # Robot pose
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.poseFound = False

        self.printPathCounter = 0

        self.get_logger().info(f"BasketPath node initialized")
        self.get_logger().info(f"Number of basket rows: {self.num_basket_rows}")
        self.get_logger().info(f"Number of basket columns: {self.num_basket_cols}")


    def basket_array_callback(self, msg):
        """Get the world position of the basket array"""

        if msg.header.frame_id in ('sydney_regatta', 'world', 'map'):
            
            translation = msg.pose.position
            self.array_position = np.array([translation.x, translation.y, translation.z])

            quaternion = msg.pose.orientation
            _, _, self.array_orientation = quaternion_to_euler(quaternion.w, quaternion.x, quaternion.y, quaternion.z)

            self.printPathCounter += 1
        
            # Recompute world positions when array position updates
            self.update_world_positions()


    def basket_callback(self, msg, row_idx, col_idx):
        """Store individual basket position (in local frame)"""

        translation = msg.transforms[0].transform.translation
        quaternion = msg.transforms[0].transform.rotation
        _, _, yaw = quaternion_to_euler(quaternion.w, quaternion.x, quaternion.y, quaternion.z)
        self.basket_positions[row_idx][col_idx] = np.array([translation.x, translation.y, yaw])
        
        # Update world positions
        self.update_world_positions()


    def update_world_positions(self):
        """Convert basket positions from local frame to world frame"""

        if self.array_position is None or self.array_orientation is None or self.basket_positions is None:
            self.get_logger().warn("One or more required positions are None")
            return
      
        for i, row in enumerate(self.basket_positions):
            for j, basket_pos in enumerate(row):
                if basket_pos is not None:
                    # Rotate local position by array orientation
                    cos_theta = np.cos(self.array_orientation)
                    sin_theta = np.sin(self.array_orientation)
                 
                    x_world = self.array_position[0] + basket_pos[0] * cos_theta - basket_pos[1] * sin_theta
                    y_world = self.array_position[1] + basket_pos[0] * sin_theta + basket_pos[1] * cos_theta
                    yaw_world = self.array_orientation + basket_pos[2]
                    
                    self.all_baskets[i][j] = np.array([x_world, y_world, yaw_world])

                    if j == 1:
                        self.points[i] = np.array([x_world, y_world, yaw_world])
                        self.points_withSubpoints[i*self.num_subPoints:(i+1)*self.num_subPoints, :] = self.get_basket_subpoints(self.points[i])
            
        
        # Update current goal
        self.current_goal = self.points_withSubpoints[self.current_goal_index]

        # self.pub_basket_positions.publish(self.create_path_msg(self.points))
        self.pub_basket_positions.publish(self.create_pose_array(self.all_baskets))
        
        

    def get_basket_subpoints(self, basket_pose):
        # take in basket pose in world frame
        x, y, yaw = basket_pose

        l = 0.85  # basket length

        if self.isSkippy:
            l = l/4

        subpoints = np.array([#[x - 1.5*l*np.cos(yaw), y - 1.5*l*np.sin(yaw), yaw],
                              #[x - l*np.cos(yaw), y - l*np.sin(yaw), yaw],
                              #[x - (5*l/8)*np.cos(yaw), y - (5*l/8)*np.sin(yaw), yaw],
                              [x - (l/2)*np.cos(yaw), y - (l/2)*np.sin(yaw), yaw],
                              [x, y, yaw],
                              [x + (l/2)*np.cos(yaw), y + (l/2)*np.sin(yaw), yaw]])
                              #[x + (9*l/16)*np.cos(yaw), y + (9*l/16)*np.sin(yaw), yaw]])
                              #[x + l*np.cos(yaw), y + l*np.sin(yaw), yaw]])
                              #[x + 1.5*l*np.cos(yaw), y + 1.5*l*np.sin(yaw), yaw]])

        return subpoints
    
    # def create_fake_points(self):
    #     """Create fake basket points for testing without basket array"""
    #     angles = np.pi/4 * np.array([1,-2,0,-3,5,-5,10,12,0,-4, 0, 2])
    #     xs = -521.0 + np.array([-5,3,10,1,4,-3,5,-4,2,1,0,-1])
    #     ys = 170.0 + np.array([2,-3,-7,1,-2,3,0,-1,2,1,0,-2])
    #     for point in range(len(self.points_withSubpoints)):
    #         self.points_withSubpoints[point] = np.array([-521.0, 170.0, angles[point]])  # x, y, yaw
    #         # ToDo:  add subpoints, test yaw with the new A matrix. 

    #     self.get_logger().info(f"Fake Path:\n{np.round(self.points_withSubpoints,2)}")
    #     self.pub()

    def pose_callback(self, msg):
        self.get_logger().info(f"Received pose message in frame")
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
        self.get_logger().info(f"Error: {self.error}, Error norm: {np.linalg.norm(self.error[0:2])}")
        if np.linalg.norm(self.error[0:2]) < 0.6: # and abs(self.error[2]) < 0.4:
            # switch to next point
            if self.current_goal_index == len(self.points_withSubpoints) - 1:
                self.current_goal_index = self.current_goal_index # station keep at the last point
            else:
                self.current_goal_index += 1
            self.current_goal = self.points_withSubpoints[self.current_goal_index]
          
        
        if self.array_position is None or self.array_orientation is None:
            return
        self.pub()


    def create_pose_array(self, all_baskets):
        pose_array_msg = PoseArray()
        pose_array_msg.header.stamp = self.get_clock().now().to_msg()
        pose_array_msg.header.frame_id = "world"
        for row in all_baskets: # 6 rows
            for basket in row: # 3 cols
                if basket is not None:
                    pose = PoseStamped()
                    pose.pose.position.x = float(basket[0])
                    pose.pose.position.y = float(basket[1])
                    pose.pose.position.z = 0.0

                    q = euler_to_quaternion(0.0, 0.0, basket[2])
                    pose.pose.orientation.w = q[0]
                    pose.pose.orientation.x = q[1]
                    pose.pose.orientation.y = q[2]
                    pose.pose.orientation.z = q[3]

                    pose_array_msg.poses.append(pose.pose)

        return pose_array_msg


    def create_path_msg(self, points):
        path_msg = Path()
        path_msg.header.stamp = self.get_clock().now().to_msg()
        path_msg.header.frame_id = "world"
        for point in points:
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
        from geometry_msgs.msg import TransformStamped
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

        self.pub_reference.publish(reference_msg)


        separator = 0.5
        
        if self.isSkippy:
            separator = 0.1

        ## REMOVED FOR TESTING 
        point1 = self.points[0] + -3*separator*np.array([np.cos(self.points[0][2]), np.sin(self.points[0][2]), 0.0])  # 1.5 meters in front of the first basket
        point2 = self.points[0] + -2*separator*np.array([np.cos(self.points[0][2]), np.sin(self.points[0][2]), 0.0])  # 1 meter in front of the first basket
        point3 = self.points[0] + -1*separator*np.array([np.cos(self.points[0][2]), np.sin(self.points[0][2]), 0.0])  # 0.5 meters in front of the first basket
        
        self.points_toPub = np.concatenate((np.reshape(point1, (1,3)), np.reshape(point2, (1,3)), np.reshape(point3, (1,3)), self.points_withSubpoints), axis=0)

        ### other variations of subpoints... 
        # self.points_toPub = np.concatenate((np.reshape(self.points[0] + np.array([-1.5, 0.0, 0.0]), (1,3)), self.points_toPub), axis=0)  
        # self.points_toPub = self.points_withSubpoints

        self.get_logger().info(f"Path:\n{np.round(self.points_toPub,2)}")
        self.pub_path.publish(self.create_path_msg(self.points_toPub))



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

def normalize_angle(angle):
    return (angle + np.pi) % (2 * np.pi) - np.pi


def main(args=None):
    rclpy.init(args=args)
    node = BasketPath()
    node.get_logger().info("BasketPath started")

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("KeyboardInterrupt")
    except Exception as e:
        node.get_logger().error(f'Unhandled exception: {e}')
    finally:
        node.get_logger().info("BasketPath shutting down")
        node.destroy_node()
        if rclpy.ok():
            
            rclpy.shutdown()

if __name__ == "__main__":
    main()

