import datetime
from typing import Optional
import gymnasium as gym
import numpy as np
import math
import time

from pkg_my_navigation.navigation_controller import spin_for

from typing import TYPE_CHECKING
if TYPE_CHECKING:
    from pkg_my_navigation.gazebo_controller import GazeboController
else:
    GazeboController = object

import logging
logging.basicConfig(filename=f"gazebo_env_{datetime.datetime.now().strftime('%Y%m%d%H%M%S')}.log", level=logging.DEBUG)
logger = logging.getLogger(__name__)
logger.debug("Hello logger")

class GazeboEnv(gym.Env):
    def __init__(self, node: GazeboController, use_flattened_obs: bool = False):
        self.controller = node
        self.collision_threshold = 0.12
        self.last_obs = None
        self.num_steps = 0
        self.num_episodes = 0
        self.total_reward = 0
        self.target_name = ""

        # Define what the agent can observe
        # Dict space gives us structured, human-readable observations
        self.use_flattened_obs = use_flattened_obs
        if use_flattened_obs:
            self.observation_space = gym.spaces.Box(np.array([0.0, -1.0, -1.0] + [0.1] * 360), np.array([100.0, 1.0, 1.0] + [45.0] * 360), dtype=float)
        else:
            self.observation_space = gym.spaces.Dict(
                {
                    "dist": gym.spaces.Box(0, 100, dtype=float),  # [x, y] coordinates
                    "sincos": gym.spaces.Box(np.array([-1.0, -1.0]), np.array([1.0, 1.0]), dtype=float),   # [sin(angle), cos(angle)]
                    "scan": gym.spaces.Box(np.repeat(0.1, 360), np.repeat(45.0, 360), dtype=float)
                }
            )

        # Define what actions are available (4 directions)
        self.action_space = gym.spaces.Box(np.array([0, -1.0]), np.array([0.5, 1.0]), dtype=float)

    def _get_obs(self, force_wait=False):
        dist, sin_, cos_, scan = self.controller.pull_patrol_point(self.target_name, force_wait)
        return { "dist": np.array([dist], dtype=np.float64), "sincos": np.array([sin_, cos_], dtype=np.float64), 
                "scan": np.nan_to_num(scan.astype(np.float64), posinf=45.0, neginf=-45.0) if scan is not None else None }

    def output_obs(self, obs: dict):
        if self.use_flattened_obs:
            return np.concatenate([obs["dist"], obs["sincos"], obs["scan"]])
        else:
            return obs


    def reset(self, seed: Optional[int] = None, options: Optional[dict] = None):
        
        # IMPORTANT: Must call this first to seed the random number generator
        super().reset(seed=seed)
        self.num_steps = 0
        self.total_reward = 0

        self.controller.publish_vel(0.0, 0.0)

        self.controller.unpause_simulation()
        self.controller.reset_buffer()

        self._target_location = self.np_random.uniform(
                [-1.8, -1.8], [1.8, 1.8], size=2
            )
        
        self.controller.reset_simulation()

        self.target_name = f"patrol{self.num_episodes}"
        self.controller.publish_point_transform(self.target_name, self._target_location[0], self._target_location[1])

        observation = self._get_obs(force_wait=True)

        self.last_obs = observation
        self.num_episodes += 1

        print(f"episode: {self.num_episodes}, target: {self._target_location}")
        return self.output_obs(observation), self._get_info()
    
    def step(self, action: np.ndarray):
        """Execute one timestep within the environment.

        Args:
            action: The action to take (0-3 for directions)

        Returns:
            tuple: (observation, reward, terminated, truncated, info)
        """

        action = action.flatten()
        self.controller.publish_vel(action[0], action[1])

        self.controller.unpause_simulation()

        spin_for(self.controller, 1)
        self.controller.pause_simulation()

        observation = self._get_obs()
        has_collided = self.controller.has_collided
        has_arrived = observation["dist"].item() < self.collision_threshold

        # Check if agent reached the target
        terminated = has_collided or has_arrived

        # We don't use truncation in this simple environment
        # (could add a step limit here if desired)
        truncated = self.num_steps >= 50

        # Simple reward structure: +1 for reaching target, 0 otherwise
        # Alternative: could give small negative rewards for each step to encourage efficiency
        reward = self._compute_reward(observation, action, has_collided, has_arrived, truncated)
        info = self._get_info()
        self.last_obs = observation

        self.num_steps += 1
        self.total_reward += reward
        print(f"dist: {observation['dist'].item()}, sincos: {observation['sincos']}")
        print(f"step: {self.num_steps}, action: {action}, reward: {reward}, terminated: {terminated}, truncated: {truncated}")

        if terminated or truncated:
            logger.info(f"episode: {self.num_episodes}, steps: {self.num_steps}, total reward: {self.total_reward}")

        return self.output_obs(observation), reward, terminated, truncated, info

    def render(self, render_mode="human"):
        pass

    def _get_info(self):
        return {}
    
    def _compute_reward(self, observations: dict, action: np.ndarray, has_collided: bool, has_arried: bool, has_truncated: bool):
        
        if has_collided:
            return -100 - 5 * observations["dist"].item()
        
        if has_truncated:
            return -50 - 5 * observations["dist"].item()
        
        if has_arried:
            return 100

        """
        reward = -0.1

        linear = action[0]
        reward += linear
        if linear < 0.01:
            reward -= 3
        elif linear < 0.05:
            reward -= 2
        elif linear < 0.1:
            reward -= 1

        reward -= 0.1 * abs(observations["angle"].item())
        

        return reward
        """

        dist_reward = (self.last_obs["dist"] - observations["dist"]).item()
        
        r3 = lambda x: 1.35 - x if x < 1.35 else 0.0
        return action[0] / 2 + dist_reward - abs(action[1]) / 2 - r3(np.min(observations["scan"])) / 2
