import rclpy
from rclpy.node import Node

import casadi as ca
import numpy as np
import shapely.geometry as sg
import cv2

from geometry_msgs.msg import PoseStamped, PoseArray
from std_msgs.msg import Float64MultiArray, Float64
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from std_msgs.msg import Float64, String
from tf2_msgs.msg import TFMessage
from nav_msgs.msg import Path
from rclpy.qos import qos_profile_sensor_data

# STANDARDS
# pose = [x, y, psi, u, v, r] (position, heading, surge/sway/yaw velocities)
# control = [Fbl, Fbr, Ffl, Ffr] (forces from back left, back right, front left, front right thrusters)


class BoatMPCMini(Node):

    def __init__(self):
        super().__init__('mini_boat_mpc')

        # Parametersbasket_positions
        self.dt = 0.2 # time step
        self.N = 30 # prediction horizon (adjust as needed), unit is number of steps, so total time horizon is N*dt seconds
        self.nx = 6 # [x, y, psi, u, v, r] state
        self.nu = 4 # [Fbl, Fbr, Ffl, Ffr] control (adjust if 2 thrusters)
        self.nb = 18   # max baskets (adjust)

        self.mass = 2.55 # kg (mass)
        self.Ixx = 0.003
        self.Iyy = 0.055
        self.Izz = 0.054 # kg*m^2 (moi about z)
        self.Xu = 0 # kg (added mass)
        self.Yv = 1.4 # kg (added mass)
        self.Nr = 0.00005 # kg*m^2 (added mass)
        self.Xuu = 3.675 # kg/m (drag term)
        self.Yvv = 26.25 # kg/m (drag term)
        self.Zww = 28 # kg/m (drag term)
        self.Nrr = 30 # kg (drag term)
        self.w = 0.11 # m (width/2) # thruster moment arms
        self.l = 0.61/4 # m (length/2) # thruster moment arms
        self.basket_w = 0.55/4 # m (basket width) # TODO for skinny baskets. really is 0.6 m
        self.basket_l = 0.85/4 # m (basket length)
    
# 
        # self.basket_form = sg.Polygon([(self.basket_l/2, -self.basket_w/2), (-self.basket_l/2, -self.basket_w/2), (-self.basket_l/2, self.basket_w/2), (self.basket_l/2, self.basket_w/2)])
        # left_hull_form = np.array([[0.1, 1], [0.15, 0.4], [0.15, -0.7], [0.1, -0.9], [0, -1], [-0.1, -0.9], [-0.17, -0.4], [-0.17, 0.4], [-0.1, 0.75]]) # left side 
        # right_hull_form = np.array([[-left_hull_form[i][0], left_hull_form[i][1]] for i in range(len(left_hull_form))]) # right side (mirror of left)
        # self.left_hull= sg.Polygon(left_hull_form + np.array([-0.4572, 0]))
        # self.right_hull= sg.Polygon(right_hull_form + np.array([0.4572, 0]))

        ## MASS MATRIX
        self.M = np.diag([self.mass + self.Xu, self.mass + self.Yv, self.Izz + self.Nr])
        self.M = ca.DM(self.M)


        self.declare_parameter('isFourThruster', True)
        self.nu = 4 if self.get_parameter('isFourThruster').get_parameter_value().bool_value else 2

        qos_profile = QoSProfile(
			reliability=ReliabilityPolicy.RELIABLE,
			durability=DurabilityPolicy.VOLATILE,  # Or TRANSIENT_LOCAL if needed
			depth=10  # Queue depth
		)

        # Subscribers
        self.create_subscription(TFMessage, "/model/flippy/pose", self.pose_callback, qos_profile_sensor_data)
        self.path_sub = self.create_subscription(Path, '/reference_path', self.path_callback, qos_profile_sensor_data)
        self.baskets_sub = self.create_subscription(PoseArray, '/basket_positions', self.baskets_callback, qos_profile_sensor_data)
      
        # Publishers
        self.pub_rightBack = self.create_publisher(Float64, "flippy/thrusters/back_right/thrust", qos_profile)
        self.pub_leftBack = self.create_publisher(Float64, "flippy/thrusters/back_left/thrust", qos_profile)
        self.pub_rightFront = self.create_publisher(Float64, "flippy/thrusters/front_right/thrust", qos_profile)
        self.pub_leftFront = self.create_publisher(Float64, "flippy/thrusters/front_left/thrust", qos_profile)
        self.pub_goal = self.create_publisher(PoseStamped, '/goal_pose', qos_profile)

        self.flippy_pos = np.zeros(6) # [x, y, psi, u, v, r]
        self.flippy_x_prev = 0
        self.flippy_y_prev = 0
        self.flippy_r_prev = 0
        self.last_t = 0
        self.poseFound = False
        self.baskets = np.zeros((2, self.nb))
        self.length_path = 0 # length of the path
        self.points_traveled = 0  # number of points traveled along the path ## EMM CHANGED THIS from 3 to 0
        self.path = np.array([])
        self.raw_path = np.array([])

        self.printCount = 0

        # Dwell state variables for basket hold logic
        self.dwell_counter   = 0       # counts timer ticks spent at current basket
        # self.dwell_steps     = 100    # how many ticks to wait at each basket center # if 100 steps at 0.2s rate, then 20 seconds in likely simulation time 
        self.dwell_steps     = 20    # in self.clock-based time instead of step count, this is more robust to changes in timer rate and ensures consistent dwell time in real seconds, even if MPC solve time varies
        self.is_dwelling     = False   # True while waiting at a basket
        self.dwell_point     = None    # the (3,) path point to hold during dwell
        self.basket_radius   = 0.05    # metres — how close counts as "arrived"
        self.visited_baskets = []   # indices of baskets already dwelt at

    
        # Stuck avoidance state variables
        self.vel_history = np.ones(30)  # tracking window of velocities (50 steps ≈ 10 seconds at 5Hz)
        self.wiggle_counter = 0  # counter for oscillation pattern
        self.is_stuck = False  # flag indicating stuck state
        self.stuck_start_time = None  # when stuck condition starts
        self.prev_pos_xy = np.array([0.0, 0.0])  # previous position for velocity calculation

        self.averaging_step = 3
        self.prev_basket_poses = np.zeros((self.averaging_step, 18, 3))
        self.prev_path_poses = None
        self.prev_flippy_poses = np.zeros((self.averaging_step, 6))


        self.get_KE_cost = False

        # Build MPC once
        self.ranBuild = False

        # # Run at 5 Hz
        self.timer = self.create_timer(self.dt, self.solve_mpc)

        self.get_logger().info('BoatMPC node started')


    def build_mpc(self):
        
        if self.path.shape[0] == 0 or self.baskets[0,0] == 0 or self.flippy_pos[0] == 0:
            return
    
        self.get_logger().info("Building MPC...")

        opti = ca.Opti()

        # Decision variables
        X = opti.variable(self.nx, self.N+1)
        U = opti.variable(self.nu, self.N)
        T = opti.variable() # total time (optional, can be fixed)   

        # Parameters
        x0_param = opti.parameter(self.nx) # initial state parameter [x, y, psi, u, v, r]
        basket_param = opti.parameter(3, self.nb) 
        T_param = opti.parameter()  # total time parameter
        path_param = opti.parameter(3, self.N) # parameter for the entire path, for reference tracking
        self.path_param = path_param

        # Dynamic Constraint
        for k in range(self.N):
            xk = X[:,k]
            uk = U[:,k]

            k1 = self.f(xk, uk, self.nu) 
            k2 = self.f(xk + self.dt/2 * k1, uk, self.nu)
            k3 = self.f(xk + self.dt/2 * k2, uk, self.nu)
            k4 = self.f(xk + self.dt * k3, uk, self.nu)

            x_next = xk + self.dt/6*(k1 + 2*k2 + 2*k3 + k4)

            opti.subject_to(X[:,k+1] == x_next)

        # Initial condition
        opti.subject_to(X[:,0] == x0_param)

        # Pose Constraints
        # self.get_logger().info(f"Applying pose constraints for nu={self.nu} thrusters")
        if self.nu == 2:
            opti.subject_to(X[1, :] == 0)   # no sway when boat can't sway... just a precautionary constraint
        # opti.subject_to(ca.fabs(X[5, :]) < 1.0)  # yaw rate constraint
        # opti.subject_to(ca.fabs(X[4, :]) < 0.5)  # sway rate constraint

        # Thrust Constraints
        THRUST_MAX = 100 #200
        THRUST_MIN = -100#-200
        THRUST_RATE_LIMIT = 2
        opti.subject_to(opti.bounded(THRUST_MIN, U, THRUST_MAX)) # thruster forces limits
        for i in range(self.nu): # thruster rate limits --> dynamics of thruster
            dF = U[i,1:] - U[i,:-1]
            opti.subject_to(opti.bounded(-THRUST_RATE_LIMIT, dF, THRUST_RATE_LIMIT))

        # Control Initial and Terminal Conditions
        # opti.subject_to(U[:, 0] == 0) 
        # opti.subject_to(U[:, -1] == 0)

               
        # Cost Function
        # self.get_logger().info("Setting up cost function with path tracking, control effort, and collision avoidance terms")
        cost = 0
        time_weight = 0.1
        # Q_path = ca.diag([10, 10, 50]) # weights for tracking path (x, y, psi)
        Q_path = ca.diag([800, 400, 50]) # scaled as 0.01 - 0.1 scale, but yaw is on 0.1 - 0.5
        Q_vel = ca.diag([0.01, 5.0, 0.5]) # weights for velocity  (u, v, r) -- helps damp oscillations and encourages smoothness
        R = ca.diag([0.01, 0.01, 0.5, 0.5]) # weights for control effort (Fbl, Fbr, Ffl, Ffr)
        collision_weight = 0.0 # was 0.5

        # Store numeric copies of weights for later evaluation/printing
        self.Q_path_np = np.diag([800.0, 400.0, 50.0])
        self.Q_vel_np = np.diag([0.01, 5.0, 0.5])
        self.R_np = np.diag([0.01, 0.01, 0.5, 0.5])
        self.collision_weight = float(collision_weight)

        # self.get_logger().info(f"Cost function weights: Q_path={Q_path}, Q_vel={Q_vel}, R={R}, collision_weight={collision_weight}")
        for k in range(self.N):

            # Time cost
            # cost += time_weight * T  # encourage shorter time to complete horizon, THIS BREAKS THINGS! 

            # State cost
            pos_error = X[:3,k] - path_param[:,k]           
            cost += ca.mtimes([pos_error.T, Q_path, pos_error]) # only penalize position and heading error, not velocity error
            cost += ca.mtimes([X[3:6,k].T, Q_vel, X[3:6,k]]) # penalize velocity error

            # Control cost
            cost += ca.mtimes([U[:,k].T, R, U[:,k]]) # penalize control effort

            # Basket collision penalty
            for j in range(self.nb):
                if j in [1, 4, 7, 10, 13, 16]: # skip every third basket since those are on the path
                    continue
              
                ### OLD METHOD OF FINDING DISTANCE 
                left_hull_center = ca.vertcat(X[0,k] - self.l*ca.cos(X[2,k]), X[1,k] - self.l*ca.sin(X[2,k]))
                right_hull_center = ca.vertcat(X[0,k] + self.l*ca.cos(X[2,k]), X[1,k] + self.l*ca.sin(X[2,k]))
                distance_left = ca.sqrt((left_hull_center[0] - basket_param[0,j])**2 + (left_hull_center[1] - basket_param[1,j])**2)
                distance_right = ca.sqrt((right_hull_center[0] - basket_param[0,j])**2 + (right_hull_center[1] - basket_param[1,j])**2)

                # add exponential penalty for being close to a basket, scaled by distance
                cost += collision_weight * ca.exp(-5 * (distance_left + distance_right))


            # if self.get_KE_cost:
            #     for j in range(self.nb):
            #         if j in [1, 4, 7, 10, 13, 16]: # skip every third basket since those are on the path
            #             continue
                
            #         ### OLD METHOD OF FINDING DISTANCE 
            #         left_hull_center = ca.vertcat(X[0,k] - self.l*ca.cos(X[2,k]), X[1,k] - self.l*ca.sin(X[2,k]))
            #         right_hull_center = ca.vertcat(X[0,k] + self.l*ca.cos(X[2,k]), X[1,k] + self.l*ca.sin(X[2,k]))
            #         distance_left = ca.sqrt((left_hull_center[0] - basket_param[0,j])**2 + (left_hull_center[1] - basket_param[1,j])**2)
            #         distance_right = ca.sqrt((right_hull_center[0] - basket_param[0,j])**2 + (right_hull_center[1] - basket_param[1,j])**2)


        
        # terminal cost to encourage being close to end of path at end of horizon
        terminal_pos_error = X[:3,-1] - path_param[:, -1]
        cost += 10.0 * ca.mtimes([terminal_pos_error.T, Q_path, terminal_pos_error])

        opti.minimize(cost)



        # Solver
        opts = {"ipopt.print_level": 0, "print_time": 0}
        tol = 1e-3
        other_opts = {
                        "tol": tol,
                        "max_iter": 5000,
                        "constr_viol_tol": tol,
                        "acceptable_tol": tol,
                        "acceptable_dual_inf_tol": tol,
                        "print_level": 4,
                        "sb": "yes",
                        "timing_statistics": "no",
                    }
        opti.solver("ipopt", opts, other_opts)

        # self.get_logger().info("storing values")
        # Store everything
        self.opti = opti
        self.X = X
        self.U = U
        self.x0_param = x0_param
        self.basket_param = basket_param

        # Storage for warm start (numeric numpy array of shape nx x (N+1))
        self.prev_X = np.zeros((self.nx, self.N+1))
        self.prev_U = np.zeros((self.nu, self.N))

        # Build a simple warm-start that linearly interpolates the pose from
        # the current flippy position to a target point on the path.
        # try:
        #     # numeric start (x,y,psi,u,v,r)
        #     start_np = np.array(self.flippy_pos, dtype=float).reshape(self.nx)
        # except Exception:
        #     start_np = np.zeros(self.nx)

        # # choose a target point along the path; clamp index to available range
        # target_idx = min(self.N, max(0, int(self.length_path - 1)))
        # try:
        #     end_pos3 = np.array(self.path[target_idx, :3], dtype=float)
        # except Exception:
        #     end_pos3 = start_np[:3].copy()

        # # numeric end state: target pose + zero velocities
        # end_np = np.concatenate([end_pos3, np.zeros(3)], axis=0)

        # def _angle_diff(a, b):
        #     d = b - a
        #     return (d + np.pi) % (2 * np.pi) - np.pi

        # # fill prev_X with N+1 points including start and end
        # for j in range(self.N + 1):
        #     alpha = j / float(self.N)
        #     # interpolate xy linearly
        #     xy = (1.0 - alpha) * start_np[:2] + alpha * end_np[:2]
        #     # interpolate yaw with wrap handling
        #     yaw = start_np[2] + alpha * _angle_diff(start_np[2], end_np[2])
        #     # velocities/ rates set to zero for warm start
        #     vel = np.zeros(3)
        #     state = np.concatenate([xy, [yaw], vel], axis=0)
        #     self.prev_X[:, j] = state


        self.prev_X = np.concatenate([self.path[:self.N+1, :], np.zeros((self.N+1, 3))], axis=1)
        self.prev_X = self.prev_X.T

        self.get_logger().info("MPC build complete")
        self.ranBuild = True

    def evaluate_cost_components(self, X_sol, U_sol, path_window, baskets):
        """Numerically evaluate cost components to report a breakdown.

        Inputs:
          X_sol: (nx, N+1) numpy array
          U_sol: (nu, N) numpy array
          path_window: (3, N) numpy array (reference path for horizon)
          baskets: (nb, 3) numpy array

        Returns: dict with component costs and total
        """
        N = self.N
        path_cost = 0.0
        vel_cost = 0.0
        control_cost = 0.0
        collision_cost = 0.0

        for k in range(N):
            # path error (first 3 states)
            pos_err = X_sol[:3, k] - path_window[:, k]
            path_cost += float(pos_err.T @ self.Q_path_np @ pos_err)

            # velocity cost
            vel = X_sol[3:6, k]
            vel_cost += float(vel.T @ self.Q_vel_np @ vel)

            # control cost
            u = U_sol[:, k]
            control_cost += float(u.T @ self.R_np @ u)

            # collision cost (mirror of symbolic formulation)
            for j in range(self.nb):
                if j in [1, 4, 7, 10, 13, 16]:
                    continue
                # left and right hull centers
                left_hull_center = np.array([X_sol[0, k] - self.l * np.cos(X_sol[2, k]),
                                             X_sol[1, k] - self.l * np.sin(X_sol[2, k])])
                right_hull_center = np.array([X_sol[0, k] + self.l * np.cos(X_sol[2, k]),
                                              X_sol[1, k] + self.l * np.sin(X_sol[2, k])])
                basket_xy = baskets[j, :2]
                distance_left = np.linalg.norm(left_hull_center - basket_xy)
                distance_right = np.linalg.norm(right_hull_center - basket_xy)
                collision_cost += self.collision_weight * np.exp(-5.0 * (distance_left + distance_right))

        # terminal cost
        terminal_pos_err = X_sol[:3, -1] - path_window[:, -1]
        terminal_cost = 10.0 * float(terminal_pos_err.T @ self.Q_path_np @ terminal_pos_err)

        total = path_cost + vel_cost + control_cost + collision_cost + terminal_cost
        return {
            'path_cost': path_cost,
            'vel_cost': vel_cost,
            'control_cost': control_cost,
            'collision_cost': collision_cost,
            'terminal_cost': terminal_cost,
            'total': total
        }

    def solve_mpc(self):
        if self.ranBuild == False:
            self.build_mpc()
            return

        pos_xy = np.array(self.flippy_pos[:2])

                
        if not self.is_dwelling:
            if self.baskets is not None and self.baskets.shape[0] > 0:
                for bi in range(self.baskets.shape[0]):
                    # self.get_logger().info(f"Checking basket {bi} at position {self.baskets[bi,:2]} against current position {pos_xy}")
                    if bi in self.visited_baskets:
                        if self.printCount % 10 == 0:
                            self.get_logger().info(f"Already visited basket {bi}, skipping dwell check for this basket")
                        continue
                    basket_xy = self.baskets[bi, :2]
                    dist = np.linalg.norm(pos_xy - basket_xy)
                    # if self.printCount % 5 == 0 and bi in [1, 4, 7, 10, 13, 16]:
                    if bi in [1, 4, 7, 10, 13, 16]:
                        self.get_logger().info(f"Distance to basket {bi}: {dist:.3f} m, {self.baskets[bi, :]}, {self.flippy_pos[:3]}")
                        # self.get_logger().info(f"Errors: {self.baskets[bi, :] - self.flippy_pos[:3]}")
                    if dist < self.basket_radius:
                        self.is_dwelling   = True
                        self.wait_start = self.get_clock().now()
                        self.dwell_counter = 0
                        self.visited_baskets.append(bi)
                        # hold the path point closest to this basket
                        ci = int(np.argmin(np.linalg.norm(self.path[:, :2] - basket_xy, axis=1)))
                        self.dwell_point = self.path[ci]   # shape (3,)
                        self.dwell_point = self.baskets[bi, :]
                        self.get_logger().info(f'Arrived at basket {bi} — dwelling for {self.dwell_steps} seconds, dwell point {self.dwell_point}, basket position: {self.baskets[bi, :]}, flippy position: {self.flippy_pos[:3]}')

                        break

            
        if self.is_dwelling:
            self.dwell_counter += 1

            if (self.get_clock().now() - self.wait_start).nanoseconds * 1e-9 >= self.dwell_steps:
                self.is_dwelling = False
                self.dwell_point = None
                self.get_logger().info(f'Dwell complete — resuming path, moving to next point')
            else:
                # self.points_traveled += 3

                # fill entire horizon with the dwell point so MPC holds position
                # self.get_logger().info("Dwelling at basket — holding position, time so far: {:.2f} seconds".format((self.get_clock().now() - self.wait_start).nanoseconds * 1e-9))
                # if self.printCount % 10 == 0:
                self.get_logger().info(f"Dwelling at basket — holding position {self.dwell_point}, time so far: {(self.get_clock().now() - self.wait_start).nanoseconds * 1e-9:.2f} seconds")
                path_window = np.tile(self.dwell_point, (self.N, 1)).T  # (3, N)
                self._run_opti(path_window)
                return   # skip normal path-following this tick

        # Update velocity tracking for stuck detection
        vel_magnitude = np.linalg.norm(pos_xy - self.prev_pos_xy) / self.dt  # divide by timer period (0.2s)
        self.vel_history = np.roll(self.vel_history, -1)
        self.vel_history[-1] = vel_magnitude
        self.prev_pos_xy = pos_xy.copy()
        
        # Detect stuck condition: low velocity but not yet at goal, sufficient time has passed
        # if self.length_path > 0:
        #     closest_idx_check = int(np.argmin(np.linalg.norm(self.path[:,:2] - pos_xy, axis=1)))
        #     dist_to_goal = np.linalg.norm(self.path[closest_idx_check, :2] - pos_xy)
        #     mean_vel = self.vel_history.mean()
            
            # Check stuck conditions
            # if self.printCount % 10 == 0:
            #     self.get_logger().info(f"Current velocity: {vel_magnitude:.4f} m/s, mean velocity: {self.vel_history.mean():.4f} m/s, distance to goal: {dist_to_goal:.3f} m")
            # if (mean_vel < 0.03 and self.printCount > 100 and not self.is_dwelling and dist_to_goal > 0.2) or (mean_vel < 0.015 and self.printCount > 100 and not self.is_dwelling): # 
            #     self.get_logger().info(f"Checking stuck condition: mean_vel={mean_vel:.4f} m/s, dist_to_goal={dist_to_goal:.3f}m")
            #     if not self.is_stuck:
            #         self.is_stuck = True
            #         self.stuck_start_time = self.get_clock().now()
            #         self.get_logger().info(f"STUCK DETECTED: vel={mean_vel:.4f} m/s, dist={dist_to_goal:.3f}m")
            # elif self.is_stuck and (mean_vel > 0.08 or dist_to_goal < 0.15):
            #     # Clear stuck flag when velocity recovers or we're close to goal
            #     self.is_stuck = False
            #     self.get_logger().info(f"UNSTUCK: vel={mean_vel:.4f} m/s, dist={dist_to_goal:.3f}m")

        # Normal path-following
        closest_idx = int(np.argmin(np.linalg.norm(self.path[:,:2] - self.flippy_pos[:2], axis=1)))
        indices = np.clip(np.arange(closest_idx, closest_idx + self.N), 0, self.length_path - 1)
        path_window = self.path[indices, :].T   # shape (3, N)
        
        # Apply wiggle perturbations if stuck (oscillate lateral reference to escape)
        # if self.is_stuck:
        #     self.wiggle_counter += 1

        #     # Stronger escape policy: sinusoidal lateral wiggle + small yaw oscillation + periodic forward bursts
        #     # Tune these params for your vehicle/environment
        #     wiggle_amplitude = 0.15   # meters (increase to make lateral motion larger)
        #     wiggle_period = 20       # shorter -> higher frequency
        #     phase = 2.0 * np.pi * (self.wiggle_counter % wiggle_period) / wiggle_period

        #     # Smooth sinusoidal lateral offset
        #     sway_offset = wiggle_amplitude * np.sin(phase)
        #     # Small oscillating heading offset (radians) to help change orientation
        #     yaw_offset = 0.25 * np.sin(0.5 * phase)
        #     # Periodic forward bias to build momentum
        #     surge_burst = 0.4 if (self.wiggle_counter % (wiggle_period // 2) == 0) else 0.0

        #     path_window[1, :] += sway_offset
        #     path_window[2, :] += yaw_offset
        #     path_window[0, :] += surge_burst

        #     # Occasionally send a short open-loop thruster burst (use cautiously)
        #     if self.wiggle_counter % (5 * wiggle_period) == 0:
        #         # small forward burst: [Fbl, Fbr, Ffl, Ffr]
        #         burst = np.array([20.0, 20.0, 0.0, 0.0])
        #         self.get_logger().info("Publishing escape burst thrusters")
        #         self.publish_thrusters(burst)

        #     if self.printCount % 20 == 0:
        #         self.get_logger().info(f"Wiggling to escape: counter={self.wiggle_counter}, sway={sway_offset:.3f}, yaw_off={yaw_offset:.3f}, surge_burst={surge_burst:.3f}")
        
        self._run_opti(path_window)


    def _run_opti(self, path_window):
        """Shared solve + publish helper used by both dwell and normal modes."""

        self.get_logger().info("Running MPC optimization...")
        self.get_logger().info(f"\t flippy_pos: {self.flippy_pos}")
        self.get_logger().info(f"\t path_window: {path_window.shape}")
        self.get_logger().info(f"\t first few values: {path_window[:, :3]}")
        self.get_logger().info(f"\t prev_X: {self.prev_X}")
        self.get_logger().info(f"\t prev_U: {self.prev_U}")

        # Update parameters
        self.opti.set_value(self.x0_param, self.flippy_pos)
        self.opti.set_value(self.basket_param, self.baskets.T)
        self.opti.set_value(self.path_param, path_window)

        # Warm start
        self.opti.set_initial(self.X, self.prev_X)
        self.opti.set_initial(self.U, self.prev_U)

        # if self.printCount % 10 == 0:
        #     self.get_logger().info(f"Goal Position: {path_window[0, 0]:.3f}, {path_window[1, 0]:.3f}, {path_window[2, 0]:.3f}")

        # Solve with debug on failure
        try:
            sol = self.opti.solve()
        except Exception as e:
            self.get_logger().error(f"Opti solve failed: {e}")
            # Try to show infeasibilities (may print to stdout/stderr)
            try:
                self.get_logger().info("Calling opti.debug.show_infeasibilities()")
                self.opti.debug.show_infeasibilities()
            except Exception as ex_debug:
                self.get_logger().error(f"opti.debug.show_infeasibilities() failed: {ex_debug}")

            # One automatic retry with safe warm-start (repeat x0, zero U)
            try:
                self.get_logger().info("Attempting one automatic retry with safe warm-start")
                safe_x = np.tile(np.array(self.flippy_pos, dtype=float).reshape(self.nx, 1), (1, self.N+1))
                safe_u = np.zeros((self.nu, self.N))
                self.prev_X = safe_x.copy()
                self.prev_U = safe_u.copy()
                self.opti.set_initial(self.X, self.prev_X)
                self.opti.set_initial(self.U, self.prev_U)
                sol = self.opti.solve()
            except Exception as e2:
                self.get_logger().error(f"Retry failed: {e2}")
                try:
                    self.opti.debug.show_infeasibilities()
                except Exception:
                    pass
                return

        X_sol = sol.value(self.X)
        U_sol = sol.value(self.U)

        

        # Publish goal (end of horizon)
        goal = PoseStamped()
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.pose.position.x = float(path_window[0,0])
        goal.pose.position.y = float(path_window[1,0])
        goal.pose.position.z = 0.0
        qw, qx, qy, qz = euler_to_quaternion(0.0, 0.0, float(path_window[2,0]))
        goal.pose.orientation.w = float(qw)
        goal.pose.orientation.x = float(qx)
        goal.pose.orientation.y = float(qy)
        goal.pose.orientation.z = float(qz)
        self.pub_goal.publish(goal)

        # u0 = U_sol[:,1] * 10  
        u0 = U_sol[:,0] * 4 
        u0[0] = u0[0] * -1     
        self.publish_thrusters(u0)
        self.get_logger().info(" ")

        # Evaluate and print cost component breakdown for debugging/insight
        try:
            X_np = np.array(X_sol, dtype=float)
            U_np = np.array(U_sol, dtype=float)
            path_np = np.array(path_window, dtype=float)
            baskets_np = np.array(self.baskets, dtype=float)
            costs = self.evaluate_cost_components(X_np, U_np, path_np, baskets_np)
            self.get_logger().info("MPC cost breakdown:")
            self.get_logger().info(f"  path_cost: {costs['path_cost']:.4f}")
            self.get_logger().info(f"  vel_cost: {costs['vel_cost']:.4f}")
            self.get_logger().info(f"  control_cost: {costs['control_cost']:.4f}")
            self.get_logger().info(f"  collision_cost: {costs['collision_cost']:.4f}")
            self.get_logger().info(f"  terminal_cost: {costs['terminal_cost']:.4f}")
            self.get_logger().info(f"  total (recomputed): {costs['total']:.4f}")
        except Exception as e:
            self.get_logger().warn(f"Failed to evaluate cost breakdown: {e}")

        # Shift warm start
        self.prev_X[:,:-1] = X_sol[:,1:]
        self.prev_X[:,-1]  = X_sol[:,-1]
        self.prev_U[:,:-1] = U_sol[:,1:]
        self.prev_U[:,-1]  = U_sol[:,-1]


    # PROPULSION MATRIX + B MATRIX
    def getB(self, num_thrusters):
        P_2 = np.array([[1, 1], [0, 0], [-self.w, self.w]]) # two rear thruster propulsion matrix [Fbl, Fbr]
        # P_4 = np.array([[1, 1, 0, 0], 
        #                 [0, 0, 1, -1], # negatives are correct, left is positive in y dir 
        #                 [ -self.w, self.w, self.l, -self.l]]) # four thruster propulsion matrix  [Fbl, Fbr, Ffl, Ffr]
        
        P_4 = np.array([[1, 1, 0, 0], 
                        [0, 0, -1, 1], # negatives are correct, left is positive in y dir 
                        [ -self.w, self.w, -self.l, self.l]]) # four thruster propulsion matrix  [Fbl, Fbr, Ffl, Ffr]
        
        if num_thrusters == 2:
            P = P_2
        else:
            P = P_4

        B = np.block([
            [np.zeros((3, num_thrusters))],
            [np.linalg.inv(self.M)@P]])
            
        P = ca.DM(P)
        B = ca.DM(B)

        return(B)

    # DRAG MATRIX
    def getD(self, xk):  # xk is [x, y, psi, u, v, r]
        d = ca.vertcat(self.Xuu * ca.fabs(xk[3]), self.Yvv * ca.fabs(xk[4]), self.Nrr * ca.fabs(xk[5]))
        return ca.diag(d)

    # ROTATION MATRIX
    def rot(self, theta):
        R11 =  ca.cos(theta);  R12 = -ca.sin(theta)
        R21 =  ca.sin(theta);  R22 =  ca.cos(theta)
        zero =  ca.MX(0)
        one  =  ca.MX(1)

        return ca.blockcat([[R11,   R12,  zero],
                            [R21,   R22,  zero],
                            [zero,  zero, one ]])

    # A MATRIX
    def getA(self, xk): # xk is [x, y, psi, u, v, r]
        D = self.getD(xk)
        A11 = -ca.inv(self.M) @ D
        return ca.blockcat([[ca.MX.zeros((3, 3)),   self.rot(xk[2])],
                            [ca.MX.zeros((3, 3)),       A11]])

    # UPDATE DYNAMICS --> x_dot = f(x, u)
    def f(self, xk, uk, num_thrusters=2):
        '''
        xk: state at time k [x, y, psi, u, v, r]
        uk: control at time k [Fbl, Fbr, Ffl, Ffr
        '''
        A = self.getA(xk)
        B = self.getB(num_thrusters)
        dx = A @ xk + B @ uk

        # confirm xk is feasible
        # if not np.all(np.isfinite(xk)):
        #     raise ValueError("State xk is not finite")        

        return dx
    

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
        self.raw_path = self.path.copy() # store the original path for reference/debugging
        yaws = self.path[:, 2]
        yaws_unwrapped = np.unwrap(yaws)
        self.path = np.column_stack((self.path[:, :2], yaws_unwrapped))
        self.length_path = np.shape(pts)[0]

        # set first point of path as second point of path
        # if self.length_path > 1:
        #     self.path[0] = self.path[1]

        if self.prev_path_poses is None:
            self.prev_path_poses = np.zeros((self.averaging_step, self.length_path, 3))

        # self.prev_path_poses = np.roll(self.prev_path_poses, 1, axis=0)
        # self.prev_path_poses[0] = self.path
        # self.path = np.mean(self.prev_path_poses, axis=0) 

        # Interpolate path to have N points per segment for smoother tracking
        if self.length_path >= 2:
            path_interp = []
            for i in range(self.length_path-1):
                start = self.path[i]
                end = self.path[i+1]
                for j in range(self.N//3):
                    alpha = j/(self.N//3-1)  # N points including start and end
                    interp_point = (1-alpha)*start + alpha*end
                    path_interp.append(interp_point)
            path_interp.append(self.path[-1]) # ensure last point is included
            path_interp = np.array(path_interp)
            self.path = path_interp
            self.length_path = self.path.shape[0]



    def pose_callback(self, msg):
        
        self.path_callback
        self.printCount += 1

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
        t = msg.transforms[0].header.stamp.sec + msg.transforms[0].header.stamp.nanosec * 10**(-9)
        self.dt_flippy = t - self.last_t
        self.last_t = t

        if self.poseFound:
            self.flippy_xVel = (self.x - self.flippy_x_prev) / self.dt_flippy
            self.flippy_yVel = (self.y - self.flippy_y_prev) / self.dt_flippy
            self.flippy_rVel = (self.yaw - self.flippy_r_prev) / self.dt_flippy
        else:
            self.flippy_xVel = 0
            self.flippy_yVel = 0
            self.flippy_rVel = 0


        self.flippy_pos = (self.x, self.y, normalize_angle(self.yaw), self.flippy_xVel, self.flippy_yVel, self.flippy_rVel)  # offset adjusts for vehicle's extra rotated frame (-pi/2 so x-axis is forward on vehicle )

        # self.prev_flippy_poses = np.roll(self.prev_flippy_poses, 1, axis=0)
        # self.prev_flippy_poses[0] = self.flippy_pos
        # self.flippy_pos = np.mean(self.prev_flippy_poses, axis=0)

        # if self.printCount % 10 == 0:
        #     self.get_logger().info(f"Flippy position: {self.flippy_pos[0]:.3f}, {self.flippy_pos[1]:.3f}, {self.flippy_pos[2]:.3f}")   

        self.flippy_x_prev = self.x
        self.flippy_y_prev = self.y
        self.flippy_r_prev = self.yaw
        self.poseFound = True

    def baskets_callback(self, msg: PoseArray):
        pts = []
        for p in msg.poses:
            q = p.orientation
            _, _, yaw = quaternion_to_euler(q.w, q.x, q.y, q.z)
            pts.append([p.position.x, p.position.y, yaw])

        self.baskets = np.array(pts) 
        yaws = self.baskets[:, 2]
        yaws_unwrapped = np.unwrap(yaws)
        self.baskets = np.column_stack((self.baskets[:, :2], yaws_unwrapped))

        # rolling average of past basket positions
        if self.baskets.size > 0:
            self.prev_basket_poses = np.roll(self.prev_basket_poses, 1, axis=0)
            self.prev_basket_poses[0] = self.baskets
            # Calculate the running average
            self.baskets = np.mean(self.prev_basket_poses, axis=0)

 
    def publish_thrusters(self, thrusters):

        BL, BR, FL, FR = thrusters
        
        # if self.printCount % 10 == 0:
        self.get_logger().info(f"Wanted Publishing thrusters BL, BR, FL, FR: {BL:.3f}, {BR:.3f}, {FL:.3f}, {FR:.3f}")

        # deadzone between (-30, 30)
        dead = 40.0
        deadVal = 50.0
        offVal = 6.0  # value to add/subtract to push command outside deadzones
        if abs(FR) < offVal:
            FR = 0.0
        elif abs(FR) > deadVal:
            FR = FR
        elif FR > offVal:
            FR = dead + (FR - offVal)
        elif FR < -offVal:
            FR = -dead + (FR + offVal)

        if abs(FL) < offVal:
            FL = 0.0
        elif abs(FL) > deadVal:
            FL = FL
        elif FL > offVal:
            FL = dead + (FL - offVal)
        elif FL < -offVal:
            FL = -dead + (FL + offVal)

        if abs(BR) < offVal:
            BR = 0.0
        elif abs(BR) > deadVal:
            BR = BR
        elif BR > offVal:	
            BR = dead + (BR - offVal)
        elif BR < -offVal:
            BR = -dead + (BR + offVal)

        if abs(BL) < offVal:
            BL = 0.0
        elif abs(BL) > deadVal:
            BL = BL
        elif BL > offVal:
            BL = dead + (BL - offVal)
        elif BL < -offVal:
            BL = -dead + (BL + offVal)

        # min_cmd = 35.0
        # max_cmd = 100.0

        # def map_cmd(v):
        #     s = np.sign(v)
        #     mag = abs(float(v))
        #     if mag <= offVal:
        #         return 0.0
        #     # linear region between off_dead and min_cmd
        #     if mag < min_cmd:
        #         # map smoothly from 0 -> min_cmd
        #         return s * (min_cmd * (mag - offVal) / (min_cmd - offVal))
        #     # passthrough and clip
        #     return s * min(max_cmd, mag)

        # BL = map_cmd(BL)
        # BR = map_cmd(BR)
        # FL = map_cmd(FL)
        # FR = map_cmd(FR)

        # if self.printCount % 10 == 0:
        self.get_logger().info(f"Publishing thrusters BL, BR, FL, FR: {BL:.3f}, {BR:.3f}, {FL:.3f}, {FR:.3f}")    
        # Assuming thrusters is a list or array of 4 values
        self.pub_rightBack.publish(Float64(data=BR))
        self.pub_leftBack.publish(Float64(data=BL))
        self.pub_rightFront.publish(Float64(data=FR))
        self.pub_leftFront.publish(Float64(data=FL))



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
    node = BoatMPCMini()
    node.get_logger().info("BoatMPCMini started")

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("KeyboardInterrupt")
    except Exception as e:
        node.get_logger().error(f'Unhandled exception: {e}')
    finally:
        node.get_logger().info("BoatMPCMini shutting down")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()