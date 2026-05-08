import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
import numpy as np
from std_msgs.msg import Float64
from tf2_msgs.msg import TFMessage
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped
# from vrx_ws.build.planner.build.lib.planner import costmap

import matplotlib.pyplot as plt

class CostMap(Node):
    def __init__(self):

        super().__init__('costmap')

        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            depth=10
        )

        # set up ros arguments and parameters
        self.declare_parameter('num_basket_rows', 6)
        self.num_basket_rows = self.get_parameter('num_basket_rows').get_parameter_value().integer_value
        self.declare_parameter('num_basket_cols', 3)
        self.num_basket_cols = self.get_parameter('num_basket_cols').get_parameter_value().integer_value



        # Subscriber for basket array world position
        self.create_subscription(PoseStamped, "/model/basket_array/pose", self.basket_array_callback, qos_profile)

        # Subscribers for individual basket positions
        self.basket_subscribers = []
        self.num_baskets = self.num_basket_rows * self.num_basket_cols  # total number of baskets
        for r in range(self.num_basket_rows):
            for c in range(self.num_basket_cols):
                sub = self.create_subscription(TFMessage, f"/model/basket_array/model/basket_{r+1}_{c+1}/pose", 
                                               lambda msg, idx=r*self.num_basket_cols+c: self.basket_callback(msg, idx), qos_profile)
                self.basket_subscribers.append(sub)

        # Store basket positions (local frame)
        self.basket_positions = [None] * self.num_baskets
        # Store basket array world transform
        self.array_position = None
        self.array_orientation = None
        
        # World frame basket positions
        self.points = np.zeros((self.num_baskets, 3))  # [x, y, yaw] for each basket

        # Initialize cost map
        costmap_size_x = 1000  # baskets are 0.85m in length, 0.85m * 6 rows ~ 5.1m + 2m boat = 7.1m, so each pixel is 0.1m 
        costmap_size_y = 500  # baskets are 0.6m in width, 0.6m * 3 cols ~ 1.8m + 2m boat = 3.8m, so each pixel is 0.1m

        self.costmap = np.zeros((costmap_size_y, costmap_size_x))  # Example cost map grid
        self.costmaps = []
        self.costmap_counter = 0

        self.get_logger().info(f"BasketPath node initialized")


    def basket_array_callback(self, msg):
        """Get the world position of the basket array"""

        if msg.header.frame_id in ('sydney_regatta', 'world', 'map'):
            # self.get_logger().info("Received basket array pose message")
            # self.get_logger().info(msg)
            
            translation = msg.pose.position
            self.array_position = np.array([translation.x, translation.y, translation.z])
            
            quaternion = msg.pose.orientation
            _, _, self.array_orientation = quaternion_to_euler(quaternion.w, quaternion.x, quaternion.y, quaternion.z)
            
        # Recompute world positions when array position updates
            # self.get_logger().info(f"Basket array position updated: {np.round(self.array_position, 2)}, orientation: {np.round(self.array_orientation, 2)}")
            self.update_world_positions()


    def basket_callback(self, msg, basket_idx):
        """Store individual basket position (in local frame)"""
        translation = msg.transforms[0].transform.translation
        quaternion = msg.transforms[0].transform.rotation
        _, _, yaw = quaternion_to_euler(quaternion.w, quaternion.x, quaternion.y, quaternion.z)
        
        self.basket_positions[basket_idx] = np.array([translation.x, translation.y, yaw])

        # self.get_logger().info(f"Received position for basket {basket_idx+1}: {np.round(self.basket_positions[basket_idx],2)}")
        
        # Update world positions
        self.update_world_positions()


    def update_world_positions(self):
        """Convert basket positions from local frame to world frame"""
        if self.array_position is None or self.array_orientation is None:
            return
        for i, basket_pos in enumerate(self.basket_positions):

            if basket_pos is not None:
                # Rotate local position by array orientation
                cos_theta = np.cos(self.array_orientation)
                sin_theta = np.sin(self.array_orientation)

                # self.get_logger().info(f"Transforming basket {i+1} position {np.round(basket_pos,2)} to world frame")
                
                x_world = self.array_position[0] + basket_pos[0] * cos_theta - basket_pos[1] * sin_theta
                y_world = self.array_position[1] + basket_pos[0] * sin_theta + basket_pos[1] * cos_theta
                yaw_world = self.array_orientation + basket_pos[2]
                
                self.points[i] = np.array([x_world, y_world, yaw_world])

        self.updateCostMapWBaskets(scale=100)  # scale to costmap resolution (0.1m per cell)
        self.costmap_counter += 1
        if self.costmap_counter % 10 == 0:
            self.costmaps.append(self.costmap.copy())

    def updateCostMapWBaskets(self, scale=1):
        """Update the cost map based on current basket positions"""         

        # clear costmap
        self.costmap = np.zeros_like(self.costmap)
        points = self.points.copy()
        points[:, :2] -= np.array([-520, 170]) # shift to make flippy at origin
        points[:, :2] *= scale
        
        for point in points:
            corners_of_basket = np.array([
                [0.425, 0.3],
                [0.425, -0.3],
                [-0.425, -0.3],
                [-0.425, 0.3]
            ]) # in local frame in meters
            corners_of_basket *= scale
            rotation_matrix = np.array([
                [np.cos(point[2]), -np.sin(point[2])],
                [np.sin(point[2]), np.cos(point[2])]
            ])
            self.get_logger().info(f"Updating cost map for basket at world position {np.round(point[:2],2)}, yaw: {np.round(point[2],2)}")
            rotated_corners = (rotation_matrix @ corners_of_basket.T).T 
            self.get_logger().info(f"Rotated corners (before translation): {np.round(rotated_corners,2)}")
            translated_corners = rotated_corners + point[:2] # in world frame in meters
            self.get_logger().info(f"Translated corners (world frame): {np.round(translated_corners,2)}")


            # costmap_indices = np.clip(translated_corners, [0,0], [self.costmap.shape[0]-1, self.costmap.shape[1]-1])
            costmap_indices = translated_corners.copy()
            # make costmap indices integers
            costmap_indices = costmap_indices.astype(int)

            # shift to make more central
            costmap_indices[:, 0] += 200
            costmap_indices[:, 1] += 150

            # TODO might need to invert x axis here depending on costmap orientation
            self.costmap[costmap_indices[:,1], costmap_indices[:,0]] = 1
            # make everything between the corners occupied as well # TODO fix this so rotated rectangles are filled properly
            min_x = np.min(costmap_indices[:,0])
            max_x = np.max(costmap_indices[:,0])
            min_y = np.min(costmap_indices[:,1])
            max_y = np.max(costmap_indices[:,1])
            self.costmap[min_y:max_y+1, min_x:max_x+1] = 1
        

    def plot_costmap_over_time(self):
        plt.ion()  # Turn on interactive mode
        fig, ax = plt.subplots()
        count = 0
        self.get_logger().info(f"Plotting cost maps over time, total frames: {len(self.costmaps)}")
        for costmap in self.costmaps:
            ax.clear()
            ax.imshow(costmap, cmap='gray', origin='lower')
            ax.set_title(f'Cost Map Over Time - Frame {count}')
            ax.set_xlabel('X')
            ax.set_ylabel('Y')
            plt.pause(0.01)  # Pause to create animation effect
            count += 1
        plt.ioff()  # Turn off interactive mode
        plt.show()
        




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
    node = CostMap()
    node.get_logger().info("CostMap  started")

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("KeyboardInterrupt")
    except Exception as e:
        node.get_logger().error(f'Unhandled exception: {e}')
    finally:
        node.get_logger().info("CostMap shutting down")
        node.plot_costmap_over_time()
        node.destroy_node()
        if rclpy.ok():
            
            rclpy.shutdown()

if __name__ == "__main__":
    main()
