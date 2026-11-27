import io
import random
import string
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
import subprocess
import psutil

from pkg_my_navigation.navigation_controller import create_pose_stamped, spin_for
from pkg_my_navigation.navigator_base import NavigatorBase

def kill_recursive(process: subprocess.Popen):
    parent = psutil.Process(process.pid)
    procs_to_kill = parent.children(recursive=True) + [parent]
    for proc in procs_to_kill:
        proc.terminate()
    psutil.wait_procs(procs_to_kill)


class Nav2Navigator(Node, NavigatorBase):
    def __init__(self, name: str):
        super().__init__(name)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.navigator = BasicNavigator()

        self.rviz = subprocess.Popen(["ros2 launch turtlebot3_navigation2 navigation2.launch.py map:=./maps/map.yaml"], shell=True, stdout=subprocess.DEVNULL)
        spin_for(self, 2.0)

        # Setup initial pose
        self.init_pose = self.get_current_pose()
        self.navigator.setInitialPose(self.init_pose)
        self.navigator.waitUntilNav2Active()
    
    def get_current_pose(self):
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

        return init_pose

    def navigate(self, target_name: str):
        self.navigator.clearAllCostmaps()
        
        t = self.lookup_transform('map', target_name, fail_immediately=False)
        assert t is not None

        x = t.transform.translation.x
        y = t.transform.translation.y

        pose_msg = create_pose_stamped('map', x, y, self.get_clock().now().to_msg())
        path = self.navigator.getPath(self.init_pose, pose_msg)
        if not path:
            self.get_logger().info(f'No path found to ({x}, {y})')
            return False
        
        print(f"target: ({x}, {y}), name: {target_name}")

        nav_start = self.navigator.get_clock().now()
        self.navigator.goToPose(pose_msg)

        while rclpy.ok() and not self.navigator.isTaskComplete():
            feedback = self.navigator.getFeedback()
            if feedback:
                # it sometimes cannot finish automatically, cancel manually
                if feedback.distance_remaining < 0.1:
                    self.get_logger().info(f'Almost reached, terminating navigation')
                    self.navigator.cancelTask()
                    break
                
                now = self.navigator.get_clock().now()
                if now - nav_start > Duration(seconds=35.0):
                    self.get_logger().info(f'Navigation timeout, truncating navigation')
                    self.navigator.cancelTask()
                    return False
            
            spin_for(self, 1.0)
        
        return True
    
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

    def destroy_node(self):
        if self.navigator:
            self.navigator.destroy_node()
        if self.rviz:
            self.rviz.stdout = sys.stdout
            kill_recursive(self.rviz)
        super().destroy_node()
    