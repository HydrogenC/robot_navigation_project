import signal
from typing import Any
import rclpy
import stable_baselines3 as sb3
import gymnasium as gym
from stable_baselines3.common.callbacks import CheckpointCallback
import numpy as np
from imitation.data import serialize
import os
import argparse
import random
import secrets

from pkg_my_navigation.nav2_trajectory_generator import Nav2TrajectoryGenerator
from pkg_my_navigation.patrol_point_publisher import make_point

def main():
    rclpy.init()
    os.setpgrp()

    try:
        parser = argparse.ArgumentParser()
        parser.add_argument('--trajcount', type=int, default=100)
        parser.add_argument('--trajprefix', type=str, default="traj_0")
        args = parser.parse_args()

        random.seed(secrets.token_bytes(16))
        np_rng = np.random.default_rng(np.random.SeedSequence())
        nav2_navigator = Nav2TrajectoryGenerator("nav2_navigator")
        nav2_navigator.startup()

        trajectories = []
        trajectory_count = args.trajcount
        trajectory_save_freq = 100
        trajectory_prefix = args.trajprefix
        trajectory_path = f"./trajectories/{trajectory_prefix}_{{}}_samples"
        print(f"Trajectory count: {trajectory_count}, trajectory prefix: {trajectory_prefix}")

        if not os.path.exists(os.path.dirname(trajectory_path)):
            os.makedirs(os.path.dirname(trajectory_path))

        for i in range(trajectory_count):
            x, y = make_point(np_rng)
            print(f"Trajectory {i + 1}/{trajectory_count}, ", end='')
            traj = nav2_navigator.nav_to_pos(x, y)

            if traj is not None and len(traj.obs) > 2:
                trajectories.append(traj)

            if (i + 1) % trajectory_save_freq == 0 or (i + 1) == trajectory_count:
                serialize.save(trajectory_path.format(i + 1), trajectories)
    finally:
        nav2_navigator.destroy_node()
        rclpy.shutdown()
