import io
import random
import string
import sys
import rclpy
import math
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Point, Quaternion, Pose, Twist, TransformStamped
from std_msgs.msg import Header
from sensor_msgs.msg import LaserScan
from nav2_simple_commander.robot_navigator import BasicNavigator
import numpy as np
from rclpy.duration import Duration
from rclpy.time import Time
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
from tf2_ros import TransformException
from imitation.data.types import Trajectory
from std_srvs.srv import Empty
import subprocess
import psutil

from pkg_my_navigation.navigation_controller import create_transform_stamped, create_pose_stamped, spin_for


def kill_recursive(process: subprocess.Popen):
    parent = psutil.Process(process.pid)
    procs_to_kill = parent.children(recursive=True) + [parent]
    for proc in procs_to_kill:
        proc.terminate()
    psutil.wait_procs(procs_to_kill)


def generate_random_name(length: int = 8) -> str:
    # All possible characters: uppercase, lowercase letters, and digits
    characters = string.ascii_letters + string.digits  # A-Z, a-z, 0-9
    
    # Generate random string
    random_name = ''.join(random.choice(characters) for _ in range(length))
    
    return random_name


class Nav2TrajectoryGenerator(Node):
    def __init__(self, name):
        super().__init__(name)
        self.is_navigating = False

        self.reset_client = self.create_client(Empty, '/reset_world')
        self.vel_publisher = self.create_publisher(Twist, '/cmd_vel', 1)
        self.velocity_subscriber = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.update_velocities,
            10
        )
        self.laser_subscriber = self.create_subscription(
            LaserScan,
            '/scan',
            self.update_laser_data,
            10
        )
        self.velocities = [0.0, 0.0]
        self.laser_data = np.repeat(45.0, 360)
        self.goal_point = (0.0, 0.0)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tf_static_broadcaster = StaticTransformBroadcaster(self)
        self.goal_point_name = ""

    def update_velocities(self, msg : Twist):
        self.velocities = [msg.linear.x, msg.angular.z]

    def update_laser_data(self, msg : LaserScan):
        self.laser_data = np.array(msg.ranges)

    def nav_to_pos(self, x: float, y: float):
        self.navigator.clearAllCostmaps()
        
        pose_msg = create_pose_stamped('map', x, y, self.get_clock().now().to_msg())
        path = self.navigator.getPath(self.init_pose, pose_msg)
        if not path:
            self.get_logger().info(f'No path found to ({x}, {y})')
            return
        
        self.goal_point = (x, y)
        self.goal_point_name = f'ptl_{generate_random_name()}'
        print(f"target: ({x}, {y}), name: {self.goal_point_name}")
        self.publish_point_transform(self.goal_point_name, x, y)
        self.is_navigating = True
        
        obs_arr = []
        action_arr = []

        nav_start = self.navigator.get_clock().now()
        self.navigator.goToPose(pose_msg)

        first_iteration = True
        while rclpy.ok() and not self.navigator.isTaskComplete():
            feedback = self.navigator.getFeedback()
            obs, action = self.get_obs_action(force_wait=first_iteration)
            first_iteration = False

            obs_arr.append(obs)
            action_arr.append(action)

            if feedback:
                if feedback.distance_remaining < 0.1:
                    self.get_logger().info(f'Almost reached, terminating navigation')
                    self.navigator.cancelTask()
                    break
                
                now = self.navigator.get_clock().now()
                if now - nav_start > Duration(seconds=35.0):
                    self.get_logger().info(f'Navigation timeout, terminating navigation')
                    self.navigator.cancelTask()
                    self.is_navigating = False
                    return None
            
            spin_for(self, 1.0)
        
        obs, _ = self.get_obs_action()
        obs_arr.append(obs)

        self.is_navigating = False
        if len(action_arr) == 0:
            return None

        return Trajectory(np.array(obs_arr), np.array(action_arr), None, True)

    
    def publish_point_transform(self, name: str, x: float, y: float):
        transform = create_transform_stamped(name, x, y, self.get_clock().now().to_msg())

        self.tf_static_broadcaster.sendTransform(transform)
        rclpy.spin_once(self, timeout_sec=0.05)
        rclpy.spin_once(self, timeout_sec=0.05)
        rclpy.spin_once(self, timeout_sec=0.05)
    
    def lookup_transform(self, target_frame: str, source_frame: str, fail_immediately: bool):
        while True:
            try:
                t = self.tf_buffer.lookup_transform(target_frame, source_frame, Time())
                break
            except TransformException as e:
                if fail_immediately:
                    self.get_logger().info(f"[WARNING] Transform lookup failed: {e}")
                    return None
                else:
                    rclpy.spin_once(self, timeout_sec=0.05)
                    rclpy.spin_once(self, timeout_sec=0.05)
                    rclpy.spin_once(self, timeout_sec=0.05)
        
        return t

    def startup(self):
        self.reset_world()
        self.rviz = subprocess.Popen(["ros2 launch turtlebot3_navigation2 navigation2.launch.py map:=./maps/map.yaml"], shell=True, stdout=subprocess.DEVNULL)
        spin_for(self, 2.0)

        self.navigator = BasicNavigator()

        t = self.lookup_transform('odom', 'base_link', fail_immediately=False)
        assert t is not None

        init_pose = PoseStamped()
 
        # Create and fill the header with frame_id and timestamp
        header = Header()
        header.frame_id = 'map'
 
        # Get current ROS time and convert to Time message
        header.stamp = self.get_clock().now().to_msg()
 
        # Create Pose message and combine position and orientation
        pose = Pose()
        pose.position = Point(
            x=t.transform.translation.x,
            y=t.transform.translation.y,
            z=0.0
        )
        pose.orientation = t.transform.rotation
 
        # Combine header and pose into the final PoseStamped message
        init_pose.header = header
        init_pose.pose = pose

        self.init_pose = init_pose
        self.navigator.setInitialPose(init_pose)
        self.navigator.waitUntilNav2Active()

    def reset_world(self):
        future = self.reset_client.call_async(Empty.Request())
        rclpy.spin_until_future_complete(self, future)

    def lookup_dist_angle(self, name, force_wait):
        t = self.lookup_transform('base_link', name, fail_immediately=not force_wait)
        if t is None:
            return None, None, None

        dist = math.sqrt(t.transform.translation.x ** 2 + t.transform.translation.y ** 2)
        angle = math.atan2(t.transform.translation.y, t.transform.translation.x)

        sin_ = math.sin(angle)
        cos_ = math.cos(angle)

        return dist, sin_, cos_
    
    def get_obs_action(self, force_wait=False):
        dist, sin_, cos_ = self.lookup_dist_angle(self.goal_point_name, force_wait)
        
        # Flatten observation because imitation doesn't support dict obs
        obs = np.concatenate([
            np.array([dist]),
            np.array([sin_, cos_]),
            self.laser_data
        ])

        action = np.array(self.velocities)
        return obs, action

    def destroy_node(self):
        if self.navigator:
            self.navigator.destroy_node()
        if self.rviz:
            self.rviz.stdout = sys.stdout
            kill_recursive(self.rviz)
        super().destroy_node()
    