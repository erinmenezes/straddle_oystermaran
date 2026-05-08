import numpy as np
import pymunk
import pymunk.constraints
from matplotlib import pyplot as plt
from pymunk import Vec2d
import pymunk.batch
import math
import os
import random
import time
from visualizations.utils.sim_utils import create_sim_catamaran, generate_sim_array, init_pymunk_space, create_polygon, create_columns
from yaml import Loader
import yaml
from plot import Plot

class PymunkPlot():
    def __init__(self,
                 flippy_state = np.ndarray, 
                 obstacles = None, path = None, goal = None):
        with open('visualizations/flippy_plotting_config.yaml', 'r') as fd:
            cfg = yaml.load(fd, Loader=Loader)

        self.space = init_pymunk_space()

        # init pymunk physics objects
        body, self.ship_shape_right, self.ship_shape_left = create_sim_catamaran(self.space,  # polygon for ship
                                    cfg.ship.vertices_right,
                                    cfg.ship.vertices_left,
                                    flippy_state[2:],  # start_pos (x, y, psi)
                                    body_type=pymunk.Body.KINEMATIC,
                                    velocity=flippy_state.get_global_velocity())
        self.ship_shape_right.collision_type = 1  # for collision callbacks
        self.ship_shape_left.collision_type = 1  # for collision callbacks
        self.ship_body = body

        # polygons for baskets 
        def list_vec2d_to_numpy(verts):
            # convert list of pymunk.Vec2d to a numpy array of shape (n, 2)
            return np.array([[v.x, v.y] for v in verts])

        polygons, _ = generate_sim_array(self.space, obstacles)
        poly_vertices = []  # generate these once
        for idx, p in enumerate(polygons):
            p.collision_type = 2  # for collision callbacks
            vertices = list_vec2d_to_numpy(p.get_vertices())
            poly_vertices.append(
                np.concatenate([vertices, [vertices[0]]])  # close the polygon (speeds up plotting somehow...)
            )
            p.idx = idx  # hacky but makes it easier to keep track which polygon collided
        floe_masses = np.array([poly.mass for poly in polygons])  # may differ slightly from the mass in the exp config

        # uses new batch module https://www.pymunk.org/en/latest/pymunk.batch.html
        buffer_get_body = pymunk.batch.Buffer()
        batch_fields_get_body = (pymunk.batch.BodyFields.POSITION
                                | pymunk.batch.BodyFields.ANGLE
                                | pymunk.batch.BodyFields.VELOCITY
                                | pymunk.batch.BodyFields.ANGULAR_VELOCITY
                                )
        batch_dim_get_body = 6

        buffer_set_body = pymunk.batch.Buffer()
        batch_fields_set_body = (pymunk.batch.BodyFields.VELOCITY
                                | pymunk.batch.BodyFields.ANGULAR_VELOCITY
                                )
        
       
        # self.plot = Plot(obstacles=obstacles, path=path.T, legend=False, track_fps=True, y_axis_limit=cfg.plot.y_axis_limit,
        #             ship_vertices=[], target=sim_dynamics.setpoint[:2], inf_stream=cfg.anim.inf_stream,
        #             ship_pos=state.eta, map_figsize=None, sim_figsize=(5, 5), remove_sim_ticks=True, goal=goal[1],
        #             save_fig_dir=save_fig_dir, map_shape=cfg.map_shape,
        #             save_animation=cfg.anim.save, anim_fps=cfg.anim.fps,
        #             isCatamaran=True, ship_vertices_left=cfg.ship.vertices_left, ship_vertices_right=cfg.ship.vertices_right,
        #             )
    
