
import math
from typing import List, Tuple

import numpy as np
import pymunk
from pymunk import Vec2d, Body, Poly
# from skimage import draw

from utils.polygon import poly_area, generate_polygon
from utils.geo_utils import Rxy

# pymunk parameters
SIMPLE_DAMPING = .99  # between 0 and 1 where 1 is no damping # was 0.99
SOLVER_ITERATIONS = 50  # number of iterations for the solver, controls the accuracy of the simulation
POLY_BUFFER_RADIUS = 0.01  # m


def init_pymunk_space():
    space = pymunk.Space()
    space.damping = SIMPLE_DAMPING
    space.iterations = SOLVER_ITERATIONS
    return space



def create_polygon(space, vertices, x, y, initial_velocity=None) -> Poly:
    body = pymunk.Body(body_type=pymunk.Body.DYNAMIC)
    body.position = (x, y)

    catamaran_mass = 100 #kg
    basket_basket_friction = 0.35
    basket_catamaran_friction = 0.2
    basket_basket_restitution = 0.3
    basket_catamaran_restitution = 0.2
    basket_thickness = 0.1
    basket_density = 500

    shape = pymunk.Poly(body, vertices, radius=POLY_BUFFER_RADIUS)
    shape.density = basket_density * basket_thickness  # density for 2D ice, pymunk will compute mass as density * area

    # from pymunk: default calculation multiplies the elasticity/friction of the two shapes together.
    shape.elasticity = math.sqrt(basket_basket_restitution)
    shape.friction = math.sqrt(basket_basket_friction)

    if initial_velocity is not None:
        body.velocity = Vec2d(*initial_velocity)
    else:
        # initialize to small value for numerical stability
        body.velocity = Vec2d(0, INIT_VELOCITY)

    space.add(body, shape)

    return shape

def generate_sim_obs(space, obstacles: List[dict]) -> List[Poly]:
    return [
        create_polygon(
            space, (obs['vertices'] - obs['centre']).tolist(), *obs['centre']
        )
        for obs in obstacles
    ]

def create_columns(space, baskets):
    # divide baskets into columns 
    columns = {}
    for basket in baskets:
        col = basket.body.position.x
        if col in columns.keys():
            columns[col].append([basket, basket.body.position.y])
        else:
            columns[col] = [[basket, basket.body.position.y]]

    count = 0
    for col in columns.keys():
        columns[col].sort(key=lambda x: x[1])
        column = columns[col]

        # top and bottom basket pivots to static point
        # top_pivot_body = pymunk.Body(body_type=pymunk.Body.STATIC)
        # top_pivot_body.position = column[-1][0].body.position + (0, 0.6)
        # # top_pivot_joint = pymunk.PivotJoint(column[-1][0].body, top_pivot_body, top_pivot_body.position)
        # top_pivot_joint = pymunk.DampedSpring(column[-1][0].body, top_pivot_body, (0, 0.4), (0, 0), rest_length=0.2, stiffness=400, damping=400)
        # tp = pymunk.Circle(space.static_body, radius=0.01)
        top_pivot_joint = pymunk.DampedSpring(column[-1][0].body, space.static_body, (0, 0.4), column[-1][0].body.position + (0, 0.6), rest_length=0.2, stiffness=400, damping=400)
        
        # bot_pivot_body = pymunk.Body(body_type=pymunk.Body.STATIC)
        # bot_pivot_body.position = column[0][0].body.position - (0, 0.6)
        # bot_pivot_joint = pymunk.PivotJoint(column[0][0].body, bot_pivot_body, bot_pivot_body.position)
        # bot_pivot_joint = pymunk.DampedSpring(column[0][0].body, bot_pivot_body, (0, -0.4), (0, 0), rest_length=0.2, stiffness=400, damping=400)
        # bp = pymunk.Circle(space.static_body, radius=0.01)
        bot_pivot_joint = pymunk.DampedSpring(column[0][0].body, space.static_body, (0, -0.4), column[0][0].body.position - (0, 0.6), rest_length=0.2, stiffness=400, damping=400)

        # space.add(top_pivot_body, top_pivot_joint)
        # space.add(bot_pivot_body, bot_pivot_joint)
        space.add(top_pivot_joint)
        space.add(bot_pivot_joint)
        count += 1

        # adding the column joints 
        for b in range(len(column)-1):
            # space.add(pymunk.PinJoint(column[b][0].body, column[b+1][0].body, (0, 0.4), (0, -0.4)))
            space.add(pymunk.DampedSpring(column[b][0].body, column[b+1][0].body, (0, 0.4), (0, -0.4), rest_length=0.1, stiffness=200, damping=200))
    
    return space 

def generate_sim_array(space, obstacles: List[dict]) -> List[Poly]:
    sim_baskets = [create_polygon(space, (obs['vertices'] - obs['centre']).tolist(), *obs['centre']) for obs in obstacles]
    space = create_columns(space, sim_baskets)
    return sim_baskets, space



def generate_baskets(
        num_row: int,
        num_col: int,
        b_width: float,
        b_length: float,
        row_sep: float,
        col_sep: float,
        offset: float,
        allow_overlap=False,
        seed=None,
        **kwargs
) -> Tuple[List[dict], List[np.ndarray]]:
    # list to keep track of generated obs
    obstacles = []

    centers = []
    for i in range(num_col):
        for j in range(num_row):
            # centers.append([i*1.2+1, j*2+2])
            centers.append([i*(b_width + col_sep) + offset, j*(b_length + row_sep) + 2])

    radius = np.sqrt((b_length/2)*(b_length/2) + (b_width/2)*(b_width/2)) + 0.1 # baskets are 0.6 x 0.1 x 0.85 m
    
    for center in centers:
        vertices = np.array([[center[0] + (b_width/2), center[1] + (b_length/2)],
                    [center[0] - (b_width/2), center[1] + (b_length/2)],
                    [center[0] - (b_width/2), center[1] - (b_length/2)],
                    [center[0] + (b_width/2), center[1] - (b_length/2)],
                    [center[0] + (b_width/2), center[1] + (b_length/2)]])  # Repeat first vertex to close the polygon

        if vertices is not None:
            obstacles.append({
                'vertices': vertices,
                'centre': center,
                'radius': radius,
                'area': b_length*b_width
            })

    return obstacles, [ob['vertices'] for ob in obstacles]


def create_sim_catamaran(space, vertices_right: List, vertices_left: List, start_pos: Tuple[float, float, float], body_type=None, velocity=(0, 0)) -> Poly:
    x, y, psi = start_pos
    # setup for pymunk
    if body_type is None:
        body_type = Body.KINEMATIC  # Body.DYNAMIC
    body = Body(body_type=body_type)  # mass and moment ignored when kinematic body type
    body.position = (x, y)
    body.velocity = Vec2d(*velocity)
    body.angle = psi  # Rotation of the body in radians

    catamaran_mass = 100 #kg
    basket_basket_friction = 0.35
    basket_catamaran_friction = 0.2
    basket_basket_restitution = 0.3
    basket_catamaran_restitution = 0.2

    shape_right = Poly(body, vertices_right, radius=POLY_BUFFER_RADIUS)
    # from pymunk: default calculation multiplies the elasticity/friction of the two shapes together.
    shape_right.elasticity = basket_catamaran_restitution / math.sqrt(basket_basket_restitution)
    shape_right.friction = basket_catamaran_friction / math.sqrt(basket_basket_friction)
    shape_right.density = catamaran_mass / poly_area(np.asarray(vertices_right))  # pymunk will compute mass as density * area

    shape_left = Poly(body, vertices_left, radius=POLY_BUFFER_RADIUS)
    # from pymunk: default calculation multiplies the elasticity/friction of the two shapes together.
    shape_left.elasticity = basket_catamaran_restitution / math.sqrt(basket_basket_restitution)
    shape_left.friction = basket_catamaran_friction / math.sqrt(basket_basket_friction)
    shape_left.density = catamaran_mass / poly_area(np.asarray(vertices_left))  # pymunk will compute mass as density * area

    space.add(body, shape_right, shape_left)

    return body, shape_right, shape_left



def quaternion_to_euler(w, x, y, z):
    """Convert quaternion (w,x,y,z) to Euler angles (roll, pitch, yaw)."""
    # roll (x-axis rotation)
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    # pitch (y-axis rotation)
    sinp = 2.0 * (w * y - z * x)
    if abs(sinp) >= 1.0:
        pitch = math.copysign(math.pi / 2.0, sinp)
    else:
        pitch = math.asin(sinp)

    # yaw (z-axis rotation)
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)

    return roll, pitch, yaw


def euler_to_quaternion(roll, pitch, yaw):
    """Convert Euler angles (roll, pitch, yaw) to quaternion (w,x,y,z)."""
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
    return w, x, y, z


def normalize_angle(a):
    """Wrap angle a to [-pi, pi]."""
    a = float(a)
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a
