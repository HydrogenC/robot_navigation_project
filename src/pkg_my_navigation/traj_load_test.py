from imitation.data import serialize
import stable_baselines3 as sb3
import gymnasium as gym
import os

if __name__ == "__main__":
    trajectory_base_path = "/home/x13989/turtlebot3_ws/trajectories"
    trajectory_path = os.path.join(trajectory_base_path, "traj_1_5100_episodes")
    # your_trajectories = serialize.load(trajectory_path)
    # print(len(your_trajectories))

    # valid_trajectories = []
    # for traj in your_trajectories:
    #     # print(len(traj.obs))
    #     if len(traj.obs) >= 3:
    #         valid_trajectories.append(traj)
    
    # print(f"Valid trajectories: {len(valid_trajectories)}")
    
    policy_kwargs = dict(net_arch=dict(pi=[1024, 1024], vf=[1024, 1024]))
    
    env = gym.make("CartPole-v1")
    ppo = sb3.PPO("MlpPolicy", env, verbose=2, policy_kwargs=policy_kwargs)

    ppo.save('ppo_cartpole_v2.zip')