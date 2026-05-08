

import math
from matplotlib import cm
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Path
from tf2_msgs.msg import TFMessage
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float64, String
from geometry_msgs.msg import PoseStamped



class LOSPlanner_4SM(Node):
    """Line-Of-Sight (LOS) planner that follows a Path (x,y,yaw)."""

    def __init__(self):
        super().__init__('los_planner_4sm')

        # Parameters
        self.declare_parameter('lookahead_distance', 0.5)
        self.declare_parameter('desired_surge_speed', 1.0)
        self.declare_parameter('path_completion_threshold', 0.4)
        self.declare_parameter('target_reached_threshold', 0.5)
        self.declare_parameter('yaw_align_distance', 0.6)
        self.declare_parameter('yaw_tolerance', 0.05)

        self.lookahead_distance = float(self.get_parameter('lookahead_distance').value)
        self.desired_surge_speed = float(self.get_parameter('desired_surge_speed').value)
        self.path_completion_threshold = float(self.get_parameter('path_completion_threshold').value)
        self.target_reached_threshold = float(self.get_parameter('target_reached_threshold').value)
        self.yaw_align_distance = float(self.get_parameter('yaw_align_distance').value)
        self.yaw_tolerance = float(self.get_parameter('yaw_tolerance').value)

        # Subscriptions
        self.create_subscription(TFMessage, "/model/flippy/pose", self.pose_callback, qos_profile_sensor_data)
        self.path_sub = self.create_subscription(Path, '/reference_path', self.path_callback, qos_profile_sensor_data)
        self.state_sub = self.create_subscription(String, '/state', self.state_callback, qos_profile_sensor_data)

        # Publisher
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', qos_profile_sensor_data)

        self.pub_nextpathpoint = self.create_publisher(PoseStamped, '/next_path_point', qos_profile_sensor_data)

        # State
        self.current_pose = None            # numpy [x, y, yaw]
        self.path_xy = None                 # Nx2 array
        self.cum_s = None                   # N array of cumulative arc-lengths
        self.path_yaw_unwrapped = None      # N array of unwrapped yaws
        self.progress_s = 0.0               # monotonic progress along path (arc-length)
        self.current_target = None          # (x,y,yaw)
        self.print_counter = 0

        self.flippy_vels = np.ones(50)
        self.prev_pose = np.array([0.0, 0.0])
        self.switchingVal = 1
        self.distance_to_target = np.array([0.0, 0.0])
        self.distances = np.ones(50)
        self.prev_distance = np.array([0.0, 0.0])   
        self.start_time = self.get_clock().now()

        self.current_state = None

        self.get_logger().info('LOS Planner node started')
    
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

        pts = np.array([[p.pose.position.x, p.pose.position.y] for p in msg.poses], dtype=float)

        # extract yaw from each pose orientation
        yaws = []
        for p in msg.poses:
            q = p.pose.orientation
            _, _, yaw = quaternion_to_euler(q.w, q.x, q.y, q.z)
            yaws.append(yaw)
        yaws = np.asarray(yaws, dtype=float)
        yaws_unwrapped = np.unwrap(yaws)

        segs = np.linalg.norm(np.diff(pts, axis=0), axis=1)
        cum_s = np.empty(len(pts), dtype=float)
        cum_s[0] = 0.0
        if len(segs) > 0:
            cum_s[1:] = np.cumsum(segs)
        else:
            cum_s[1:] = 0.0

        self.path_xy = pts
        self.cum_s = cum_s
        self.path_yaw_unwrapped = yaws_unwrapped
        self.progress_s = 0.0
        self.current_target = None

        # self.get_logger().info(f'Received path with {len(pts)} points, length {float(cum_s[-1]):.2f}')

    def pose_callback(self, msg: TFMessage):
        """Update current pose and compute/publish control commands."""
        if not msg or not msg.transforms or self.current_state is None or self.current_state != "APPROACHING":
            return

        self.print_counter += 1

        t = msg.transforms[0].transform
        x = float(t.translation.x)
        y = float(t.translation.y)
        q = t.rotation
        _, _, yaw = quaternion_to_euler(q.w, q.x, q.y, q.z)

        self.flippy_vels = np.roll(self.flippy_vels, -1) # shift left
        self.flippy_vels[-1] = math.hypot(x - self.prev_pose[0], y - self.prev_pose[1])/((self.get_clock().now() - self.start_time).nanoseconds * 1e-9) # update last element
        self.prev_pose = np.array([x, y])
        self.start_time = self.get_clock().now()
        
        # self.distances = np.roll(self.distances, -1) # shift left
        # self.distances[-1] = math.hypot(x - self.distance_to_target[0] - self.prev_distance[0], y - self.distance_to_target[1] - self.prev_distance[1]) # update last element
        # self.prev_distance = self.distance_to_target.copy()

        self.current_pose = np.array([x, y, yaw], dtype=float)

        if self.path_xy is None:
            return

        surge_speed, heading_rate = self.compute_los_guidance()

        cmd = Twist()

        # if vel is very small, and distance to target is large, wiggle to help convergence
        if self.flippy_vels.mean() < 0.03 and math.hypot(self.distance_to_target[0]-x, self.distance_to_target[1]-y) > 0.2 and self.print_counter > 1000:
            cmd.angular.z = 3.0 * self.switchingVal
            cmd.linear.x = float(self.desired_surge_speed * 0.8)
            if self.print_counter % 50 == 0:
                self.get_logger().info("--------------- wiggle wiggle wiggle ---------------")
                self.get_logger().info(f"Distance to target: {math.hypot(self.distance_to_target[0]-x, self.distance_to_target[1]-y):.2f} m")
                self.get_logger().info(f"Current Position: x={x:.2f}, y={y:.2f}")
                self.get_logger().info(f"flippy_vels mean: {self.flippy_vels.mean():.4f} m/s")
                self.switchingVal *= -1
        else:
            cmd.angular.z = float(heading_rate)
            cmd.linear.x = float(surge_speed)
        if self.print_counter % 10 == 0:
            self.get_logger().info(f"Surge Speed Command: {surge_speed:.2f} m/s")
        self.cmd_pub.publish(cmd)

    def compute_los_guidance(self):
        """Compute surge speed and heading rate using LOS with yaw enforcement near targets."""
        if self.current_pose is None or self.path_xy is None or self.cum_s is None:
            return 0.0, 0.0

        x, y, yaw = float(self.current_pose[0]), float(self.current_pose[1]), float(self.current_pose[2])

        target, next_idx = self.get_los_target_point(x, y)

        # Publish next path point 
        goal_point = np.concatenate((self.path_xy[next_idx], [self.path_yaw_unwrapped[next_idx]]))
        next_path_point_msg = PoseStamped()
        next_path_point_msg.header.stamp = self.get_clock().now().to_msg()
        next_path_point_msg.header.frame_id = 'world'
        next_path_point_msg.pose.position.x = float(goal_point[0])
        next_path_point_msg.pose.position.y = float(goal_point[1])
        next_path_point_msg.pose.position.z = 0.0
        quat = euler_to_quaternion(0.0, 0.0, float(goal_point[2]))
        next_path_point_msg.pose.orientation.w = quat[0]
        next_path_point_msg.pose.orientation.x = quat[1]
        next_path_point_msg.pose.orientation.y = quat[2]
        next_path_point_msg.pose.orientation.z = quat[3]
        self.pub_nextpathpoint.publish(next_path_point_msg)
        
        if target is None:
            self.get_logger().info("LOS: No target point found")
            return 0.0, 0.0
        tx, ty, tyaw = target

        dx = tx - x
        dy = ty - y
        distance_to_target = math.hypot(dx, dy)

        self.distance_to_target = np.array([tx, ty])

        # Desired heading: toward point by default
        desired_heading = math.atan2(dy, dx)

        # If close to LOS target, enforce target yaw as desired heading
        if distance_to_target <= self.yaw_align_distance:
            desired_heading = tyaw

        heading_error = self.normalize_angle(desired_heading - yaw + np.pi/2)  # Adjust for vehicle frame

        if self.print_counter % 200 == 0:
            self.get_logger().info(
                f"LOS: dx={dx:.2f}, dy={dy:.2f}, dist={distance_to_target:.2f}, "
                f"tx={tx:.2f}, ty={ty:.2f}, tyaw={tyaw:.2f}, "
                f"x={x:.2f}, y={y:.2f}, yaw={yaw:.2f}, "
                f"des_heading={desired_heading + np.pi/2:.2f}, yaw={yaw:.2f}, err={heading_error:.2f}"
            )

        # Final waypoint stop check (distance to last path point)
        final_pt = self.path_xy[-1]
        dist_to_final = math.hypot(final_pt[0] - x, final_pt[1] - y)
        if dist_to_final < self.path_completion_threshold:
            self.get_logger().info("Reached final waypoint, stopping.")
            return 0.0, 0.0

        # Advance progress_s if we reached the LOS target
        if distance_to_target < self.target_reached_threshold:
            self.progress_s = min(self.progress_s + self.lookahead_distance, float(self.cum_s[-1]))

        # Surge speed: stop forward motion if close and yaw not aligned
        yaw_error_to_target = self.normalize_angle(tyaw - yaw + np.pi/2)  # Adjust for vehicle frame
        if distance_to_target <= self.yaw_align_distance and abs(yaw_error_to_target) > self.yaw_tolerance:
            surge_speed = self.desired_surge_speed * 0.5
        else:
            # reduce forward speed when heading error is large
            if self.print_counter % 50 == 0:
                self.get_logger().info(f"Heading error: {heading_error:.2f} rad, {math.cos(heading_error)}")
            surge_speed = self.desired_surge_speed *  max(0.0, math.cos(heading_error))
        # surge_speed = self.desired_surge_speed * max(0.0, math.cos(heading_error))

        # Heading rate (P controller)
        k_heading = 1.0
        heading_rate = k_heading * heading_error

        return float(surge_speed), float(heading_rate)

    def get_los_target_point(self, x, y):
        """Return (x,y,yaw) at progress_s + lookahead_distance along the path."""
        if self.path_xy is None or self.cum_s is None:
            return None

        s_proj = self._project_to_path_s(x, y)
        self.progress_s = max(self.progress_s, s_proj)

        s_target = min(self.progress_s + self.lookahead_distance, float(self.cum_s[-1]))
        target_xy, next_idx = self._interpolate_at_s(s_target)
        if self.path_yaw_unwrapped is not None:
            tyaw_unwrapped = self._interpolate_yaw_at_s(s_target)
            tyaw = self.normalize_angle(float(tyaw_unwrapped))
        else:
            tyaw = 0.0

        self.current_target = (float(target_xy[0]), float(target_xy[1]), float(tyaw))
        return self.current_target, next_idx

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
                return (1.0 - t) * pts[i] + t * pts[i + 1], i+1
        return pts[-1], len(pts)-1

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

    @staticmethod
    def normalize_angle(angle):
        """Wrap angle to [-pi, pi]."""
        a = float(angle)
        while a > math.pi:
            a -= 2.0 * math.pi
        while a < -math.pi:
            a += 2.0 * math.pi
        return a


def euler_to_quaternion(roll, pitch, yaw):
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)

    w = cr * cp * cy + sr * sp * sy
    x = sr * cp * cy - cr * sp * sy
    y = cr * sp * cy + sr * cp * sy
    z = cr * cp * sy - sr * sp * cy

    return [w, x, y, z]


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
    node = LOSPlanner_4SM()
    node.get_logger().info("LOSPlanner_4SM started")
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("KeyboardInterrupt")
    except Exception as e:
        node.get_logger().error(f'Unhandled exception: {e}')
    finally:
        node.get_logger().info("LOSPlanner_4SM shutting down")
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()