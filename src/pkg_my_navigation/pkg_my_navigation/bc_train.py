from typing import Any
import rclpy
import os
import numpy as np
import stable_baselines3 as sb3

from stable_baselines3.common.policies import ActorCriticPolicy
import gymnasium as gym
import imitation.algorithms.bc as bc
from imitation.data import serialize
from imitation.util import logger
from stable_baselines3.common.vec_env import DummyVecEnv
from stable_baselines3.common.evaluation import evaluate_policy

from pkg_my_navigation.gazebo_controller import GazeboController
from pkg_my_navigation.gazebo_env import GazeboEnv

        
def main():
    rclpy.init()

    save_path = "./checkpoints/"
    name_prefix = "bc_trained_5"
    
    controller = GazeboController("gazebo_controller")

    trajectory_path = './trajectories'

    trajectories_names = [
        'traj_0_422_valid_samples',
        'traj_1_100_sample',
        'traj_2_100_sample',
        'traj_3_100_sample',
        'traj_4_100_sample',
        'traj_5_100_sample',
        # New samples
        'traj_6_150_samples',
        'traj_7_100_samples',
        'traj_8_100_samples',
        'traj_9_100_samples',
        'traj_10_100_samples',
        'traj_11_100_samples',
        'traj_12_100_samples',
        'traj_13_100_samples',
        'traj_14_100_samples',
        'traj_15_100_samples',
    ]

    trajectories = []
    for trajectory_name in trajectories_names:
        trajectories += serialize.load(os.path.join(trajectory_path, trajectory_name))
    print(f"Training behavior clone on {len(trajectories)} trajectories")

    for traj in trajectories:
        np.nan_to_num(traj.obs, False, posinf=45.0)

    # for traj in trajectories:
    #     print(traj.acts)

    gym.register(
        id="GazoboEnv-v0",
        entry_point=GazeboEnv
    )

    env = gym.make("GazoboEnv-v0", node=controller, use_flattened_obs=True)

    policy_kwargs = dict(net_arch=dict(pi=[256, 256], vf=[256, 256]))
    
    ppo = sb3.PPO("MlpPolicy", env, verbose=2, learning_rate=1e-4, policy_kwargs=policy_kwargs)
    
    logger_ = logger.configure('./tensorboard/bc_train', ["stdout", "tensorboard"])

    model = bc.BC(
        observation_space=env.observation_space,
        action_space=env.action_space,
        demonstrations=trajectories,
        policy=ppo.policy,
        rng=np.random.default_rng(np.random.SeedSequence()),
        batch_size=512,
        custom_logger=logger_
    )

    model.train(n_epochs=320, reset_tensorboard=True)
    ppo.save(os.path.join(save_path, name_prefix + "_ppo.zip"))

    rewards, _ = evaluate_policy(model.policy, env, n_eval_episodes=20, return_episode_rewards=True)

    num_success = sum([1 for reward in rewards if reward > 0])
    print(f"Success: {num_success}/{len(rewards)}, success rate: {num_success * 100 / len(rewards):.2f}")
