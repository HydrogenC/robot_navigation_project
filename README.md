# TurtleBot3 自主巡逻

## 概述

本科机器人导航课程期末项目。在 Gazebo 的 TurtleBot3 World 中，TurtleBot3 Burger 自动接收随机巡逻点，逐点导航并反馈结果。项目以 Navigation2 为巡逻基线，并探索了从头训练的 SAC 和基于 Nav2 专家轨迹的行为克隆。

## 目录结构

```text
.
├── src/
│   ├── pkg_my_navigation/       # 巡逻节点、导航器、轨迹录制与训练
│   ├── patrol_interfaces/      # 自定义 Patrol Action
│   ├── wanderbot/              # 订阅 /scan、发布 /cmd_vel 的独立规则避障示例
│   ├── turtlebot3/             # 机器人模型、Nav2 配置、硬件启动、建图和遥控等包
│   ├── turtlebot3_msgs/        # TurtleBot3 自定义消息与服务
│   ├── turtlebot3_simulations/ # Gazebo 场景与模型、简化仿真和机械臂仿真
│   └── DynamixelSDK/           # DYNAMIXEL 舵机通信 SDK，供 TurtleBot3 硬件驱动使用
├── maps/                       # Nav2 使用的 map.yaml 和 map.pgm
├── docs/media/                 # Nav2 与行为克隆的演示 GIF
├── build.sh                    # 构建整个工作空间
├── setup.sh                    # 加载工作空间并选择 TurtleBot3 Burger
├── sim.sh                      # 启动 TurtleBot3 World
└── rviz.sh                     # 单独启动 Nav2 和 RViz 进行调试
```

巡逻仿真入口是 `turtlebot3_gazebo`，机器人模型和导航配置分别来自 `turtlebot3_description` 和 `turtlebot3_navigation2`。

## 算法说明

### 巡逻调度

`patrol_point_publisher.py` 每次随机生成 5 个目标点，在 `odom` 坐标系下发布带点名的静态 TF，再通过 `patrol_action` 将点名列表 `points` 交给 `navigation_controller.py`。控制器按顺序调用实现了 `NavigatorBase` 的导航器，导航器用 TF2 将点名解析为所需坐标系下的位置。

随机点可能落在障碍物内。每处理完一个点，控制器用 `point_arrived` 和 `success` 反馈点名与到达状态，最后用 `all_success` 表示整批是否全部到达。发布器收到整批结果后生成下一批，形成连续巡逻。

### 基于地图的 Nav2 导航

`Nav2Navigator` 启动 Nav2 和 RViz，加载已有的 `maps/map.yaml`。导航器从 `odom` 和 `base_link` 之间的 TF 获取机器人的初始位姿，经由 Simple Commander 设置初始位姿。接到巡逻点后，导航器把目标转换到 `map` 坐标系，检查能否规划路径，再由 Nav2 执行导航和避障。

### 学习策略的观测、动作与奖励

`GazeboController` 读取激光雷达和目标相对于机器人的 TF，向 `/cmd_vel` 发布速度，并控制仿真的重置、暂停和恢复。`GazeboEnv` 将仿真封装为 Gymnasium 环境。每步观测包括目标距离、相对方向的正弦和余弦以及 360 个激光测距值，动作为线速度和角速度。`RlNavigator` 用同样的观测调用训练好的策略，巡逻时无需预先录制的地图。

训练将终止奖励与逐步奖励结合。到达目标奖励 100，碰撞和超出步数的基础惩罚分别为 −100 和 −50，并按剩余距离追加惩罚。每步奖励鼓励向目标靠近和向前移动，同时惩罚大幅转向和过于接近障碍物。

### SAC 从头训练

SAC（Soft Actor-Critic）是一种离策略强化学习算法。`rl_train.py` 让机器人在 Gazebo 中反复交互，通过经验回放学习连续的线速度和角速度。策略在提高预期回报的同时保持探索，逐步学习避障和接近目标。

### 行为克隆与 PPO 微调

为减少从头探索的时间，项目将 Nav2 作为专家。`traj_recorder.py` 和 `nav2_trajectory_generator.py` 记录 Nav2 导航时的观测和速度指令。`bc_train.py` 以观测为输入、专家动作为标签，通过监督学习训练 PPO 策略，再用 Gazebo 中的交互奖励进行强化学习微调。

## 效果展示

### Nav2 巡逻

Gazebo 俯视图展示机器人绕过障碍物，RViz 同步显示地图与导航状态。

![Nav2 巡逻的 Gazebo 俯视图与 RViz 地图](docs/media/nav2.gif)

### 行为克隆策略巡逻

行为克隆后微调的 PPO 策略在 Gazebo 中根据激光雷达与目标方位自主避障。

![行为克隆策略巡逻的 Gazebo 俯视图](docs/media/behavior-cloning.gif)

## 总结

课程项目实现了巡逻点自动发布、自主避障和逐点反馈。三种方法在课程实验中的表现如下。

| 方法 | 实验结果 |
| --- | --- |
| Nav2 | 基于已有地图规划路径，能够稳定绕开障碍物并到达可达的巡逻点，作为项目的主要巡逻方案。 |
| SAC | 从头训练约 5 万步后具备初步避障能力，仍常在到达前耗尽步数，到达率约为 10%。 |
| 行为克隆 + PPO | 使用 1082 条 Nav2 专家轨迹做行为克隆，再微调约 5000 步。到达率约为 40%–50%，训练耗时更短，可靠性仍有限。 |

## 运行方式

使用 Ubuntu 22.04、ROS 2 Humble 和 Gazebo Classic 11。当前仿真入口通过 `gazebo_ros` 启动 `gzserver` 和 `gzclient`。

TurtleBot3、TurtleBot3 Messages、TurtleBot3 Simulations 和 DynamixelSDK 通过 Git 子模块固定到本项目使用的版本。首次克隆后，在项目根目录拉取子模块。

```bash
git submodule update --init --recursive
```

也可以在执行 `git clone` 时加上 `--recurse-submodules`，一次拉取项目和依赖。

### Nav2 巡逻

1. 安装 ROS 2 Humble Desktop 后，在项目根目录安装仿真依赖。

   ```bash
   sudo apt install python3-colcon-common-extensions python3-numpy python3-psutil \
     libgazebo-dev ros-humble-gazebo-ros-pkgs ros-humble-navigation2 \
     ros-humble-nav2-bringup ros-humble-nav2-simple-commander
   ```

2. 将 [`navigation_controller.py`](src/pkg_my_navigation/pkg_my_navigation/navigation_controller.py) 中的 `use_rl_navigator` 改为 `False`。当前源码初始值为 `True`，会尝试加载缺失的行为克隆权重。随后构建巡逻所需的包。

   ```bash
   source /opt/ros/humble/setup.bash
   colcon build --symlink-install --packages-select patrol_interfaces pkg_my_navigation \
     turtlebot3_description turtlebot3_gazebo turtlebot3_navigation2
   ```

3. 打开三个 Bash 终端，每个都进入项目根目录，执行 `source /opt/ros/humble/setup.bash` 和 `source setup.sh`。如果设置了 `ROS_DOMAIN_ID`，三个终端需使用同一个值。按标注依次在各终端运行命令。

   ```bash
   # 终端 1：启动 Gazebo，等待机器人出现
   export GAZEBO_MODEL_PATH="/usr/share/gazebo-11/models${GAZEBO_MODEL_PATH:+:$GAZEBO_MODEL_PATH}"
   bash sim.sh
   
   # 终端 2：启动巡逻控制器，由它启动 Nav2 和 RViz 并设置初始位姿
   ros2 run pkg_my_navigation navigation_controller
   
   # 终端 3：看到 Nav2 is ready for use! 后，启动巡逻点发布器
   ros2 run pkg_my_navigation patrol_publish
   ```

控制器从当前目录读取 `./maps/map.yaml`。如需用 `rviz.sh` 单独调试，先将其中的地图路径改为本项目的 `maps/map.yaml` 绝对路径。

如需试跑独立避障示例，先构建 `wanderbot`，再在仿真启动后运行 `ros2 run wanderbot bot_control`。该示例和巡逻节点共用 `/cmd_vel`，需分别运行。

### 学习策略录制与训练

从项目根目录启动 Gazebo，并在加载工作空间的 Bash 终端安装训练依赖。录制或训练时，单独运行对应节点。

```bash
python3 -m pip install gymnasium stable-baselines3 imitation tensorboard
```

- **SAC**。当前 `rl_train.py` 的环境输出一维观测。先把 `train_sac` 里创建模型用的 `MultiInputPolicy` 改为 `MlpPolicy`，再运行 `ros2 run pkg_my_navigation rl_train`。
- **行为克隆 + PPO**。用 `ros2 run pkg_my_navigation traj_recorder --trajcount 100` 录制 Nav2 专家轨迹。将 `bc_train.py` 的 `trajectories_names` 改为实际生成的数据名（如 `traj_0_100_samples`），再运行 `ros2 run pkg_my_navigation bc_train`。微调时，在 `rl_train.py` 的入口切换为调用 `train_ppo`，再运行 `ros2 run pkg_my_navigation rl_train`。

轨迹录制到 `./trajectories/`，模型保存到 `./checkpoints/`。运行学习策略巡逻时，将 `use_rl_navigator` 设为 `True`，并在控制器中指定与所选算法对应的模型文件。

