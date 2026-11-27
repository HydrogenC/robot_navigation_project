from typing import Any
import rclpy
import signal
import sys
import os
import stable_baselines3 as sb3
import gymnasium as gym
from stable_baselines3.common.callbacks import CheckpointCallback
from stable_baselines3.common.off_policy_algorithm import OffPolicyAlgorithm

from pkg_my_navigation.gazebo_controller import GazeboController
from pkg_my_navigation.gazebo_env import GazeboEnv


def signal_handler(sig, frame):
    global model
    global save_path
    global name_prefix
    print("\nKeyboard interrupt! Saving model before exit...")
    if model is not None:
        filename = os.path.join(save_path, f"{name_prefix}_interrupted.zip")
        model.save(filename)
        if isinstance(model, OffPolicyAlgorithm):
            model.save_replay_buffer(filename.replace(".zip", "_replay_buffer.pkl"))
        print(f"Model saved as '{filename}'")
    sys.exit(0)


def train_sac(env : gym.Env, load_ckpt: bool = False, callback = None):
    global model

    policy_kwargs = dict(net_arch=dict(pi=[1024, 1024], qf=[1024, 1024]))
    if load_ckpt:
        model = sb3.SAC.load("./checkpoints/rl_model_10_21000_steps.zip", env, 
                             verbose=2,
                             print_system_info=True)
        model.load_replay_buffer("./checkpoints/rl_model_10_replay_buffer_21000_steps.pkl")
        model.tensorboard_log = "./tensorboard"
    else:
        model = sb3.SAC("MultiInputPolicy", env, 
                        verbose=2,
                        learning_rate=1e-4,
                        policy_kwargs=policy_kwargs,
                        train_freq=(2, "episode"),
                        tensorboard_log="./tensorboard")
    
    model.learn(total_timesteps=200_000, callback=callback)


def train_ppo(env : gym.Env, callback = None):
    global model
    model = sb3.PPO.load('./checkpoints/bc_trained_5_ppo.zip', env, verbose=2,
                             print_system_info=True)
    model.verbose = 2
    model.tensorboard_log = "./tensorboard"
    model.learning_rate = 5e-5
    model.n_epochs = 1024

    model.learn(total_timesteps=200_000, callback=callback)

        
def main():
    rclpy.init()

    global save_path
    global name_prefix
    save_path = "./checkpoints/"
    name_prefix = "bc_ppo_7"
    
    controller = GazeboController("gazebo_controller")

    # signal.signal(signal.SIGINT, signal_handler)

    gym.register(
        id="GazoboEnv-v0",
        entry_point=GazeboEnv
    )

    callback = CheckpointCallback(save_freq=500, save_path=save_path, save_replay_buffer=True, name_prefix=name_prefix)
    env = gym.make("GazoboEnv-v0", node=controller, use_flattened_obs=True)

    # Fine-tune a BC-trained PPO model
    # train_ppo(env, callback)
    # Train a SAC model from scratch
    train_sac(env, callback=callback)
