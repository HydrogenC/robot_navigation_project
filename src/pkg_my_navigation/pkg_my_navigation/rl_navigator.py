import sys
import rclpy
import math
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Point, Quaternion, Pose, Twist, TransformStamped
from std_msgs.msg import Header
from nav2_simple_commander.robot_navigator import BasicNavigator
import numpy as np
from rclpy.duration import Duration
from rclpy.time import Time
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
from tf2_ros import TransformException
from std_srvs.srv import Empty
from stable_baselines3.common.base_class import BaseAlgorithm

from pkg_my_navigation.navigation_controller import create_pose_stamped, spin_for
from pkg_my_navigation.navigator_base import NavigatorBase
from pkg_my_navigation.gazebo_controller import GazeboController


class RlNavigator(Node, NavigatorBase):
    def __init__(self, name: str, model: BaseAlgorithm):
        super().__init__(name)

        self.model = model
        self.gazebo_controller = GazeboController("gazebo_controller")

    def navigate(self, target_name: str):
        self.get_logger().info(f'Navigating to point: {target_name}')

        dist, sin_, cos_, scan = self.gazebo_controller.pull_patrol_point(target_name, True)
        steps = 0

        while rclpy.ok():
            # RL isn't stable, so we need to check collision
            if self.gazebo_controller.has_collided:
                self.get_logger().info(f'Collided, terminating navigation')
                self.gazebo_controller.reset_simulation()
                return False
            
            if dist < 0.13:
                self.get_logger().info(f'Target `{target_name}` reached')
                break

            if steps > 50:
                self.get_logger().info('Too many steps, truncating navigation. ')
                return False

            obs = np.concatenate([np.array([dist, sin_, cos_]), np.nan_to_num(scan.astype(np.float64), posinf=45.0, neginf=-45.0)])
            action, _ = self.model.predict(obs)

            action = action.flatten()
            self.gazebo_controller.publish_vel(action[0], action[1])
            
            spin_for(self.gazebo_controller, 1.0)
            steps += 1
            dist, sin_, cos_, scan = self.gazebo_controller.pull_patrol_point(target_name, False)
            self.get_logger().info(f'Step {steps}, dist: {dist:.2f}, action: {action}')
        
        return True
