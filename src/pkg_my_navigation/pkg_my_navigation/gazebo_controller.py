import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped, Twist
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Empty
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
from tf2_ros import TransformException
from geometry_msgs.msg import Point, TransformStamped
from rclpy.time import Time
from rclpy.duration import Duration
import math
import numpy as np
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster

from pkg_my_navigation.navigation_controller import create_transform_stamped, spin_for


class GazeboController(Node):
    def __init__(self, name):
        super().__init__(name)

        self.reset_client = self.create_client(Empty, '/reset_world')
        self.unpause_client = self.create_client(Empty, '/unpause_physics')
        self.pause_client = self.create_client(Empty, '/pause_physics')
        self.laser_subscription = self.create_subscription(LaserScan, "/scan", self.record_scan, 1)
        self.laser_data = np.repeat(45.0, 360)
        self.laser_dirty = True
        self.has_collided = False
        self.vel_publisher = self.create_publisher(Twist, '/cmd_vel', 1)
        self.reset_time_publisher = self.create_publisher(TwistStamped, '/reset_time', 1)

        self.tf_static_broadcaster = StaticTransformBroadcaster(self)
        self.reset_buffer()

    def reset_buffer(self):
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

    # Stop the simulation
    def reset_simulation(self):
        self.future = self.reset_client.call_async(Empty.Request())
        rclpy.spin_until_future_complete(self, self.future)
        self.has_collided = False

    def pause_simulation(self):
        self.future = self.pause_client.call_async(Empty.Request())
        rclpy.spin_until_future_complete(self, self.future)

    def unpause_simulation(self):
        self.future = self.unpause_client.call_async(Empty.Request())
        rclpy.spin_until_future_complete(self, self.future)

    def publish_vel(self, linear: float, angular: float):
        ts = Twist()
        ts.linear.x = linear
        ts.angular.z = angular
        self.vel_publisher.publish(ts)
        rclpy.spin_once(self, timeout_sec=0.05)
        rclpy.spin_once(self, timeout_sec=0.05)
        rclpy.spin_once(self, timeout_sec=0.05)

    # Get distance to and angle of patrol point in robot local space
    def pull_patrol_point(self, name: str, force_wait: bool):
        rclpy.spin_once(self, timeout_sec=0.05)
        rclpy.spin_once(self, timeout_sec=0.05)
        rclpy.spin_once(self, timeout_sec=0.05)
        while True:
            try:
                t = self.tf_buffer.lookup_transform('base_link', name, Time())
                break
            except TransformException as ex:
                # self.get_logger().info(f'Could not relative transform robot to {name}: {ex}')
                if not force_wait:
                    return None, None, None, None
            
            spin_for(self, 0.1)

        dist = math.sqrt(t.transform.translation.x ** 2 + t.transform.translation.y ** 2)
        angle = math.atan2(t.transform.translation.y, t.transform.translation.x)

        sin_ = math.sin(angle)
        cos_ = math.cos(angle)
        if force_wait:
            while self.laser_dirty:
                spin_for(self, 0.1)
        self.laser_dirty = True

        return dist, sin_, cos_, self.laser_data
    
    def publish_point_transform(self, name: str, x: float, y: float):
        transform = create_transform_stamped(name, x, y, self.get_clock().now().to_msg())
        self.tf_static_broadcaster.sendTransform(transform)
        rclpy.spin_once(self, timeout_sec=0.05)
        rclpy.spin_once(self, timeout_sec=0.05)
        rclpy.spin_once(self, timeout_sec=0.05)
        
    def record_scan(self, scan_data: LaserScan):
        self.laser_data = np.array(scan_data.ranges)
        self.laser_dirty = False
        self.has_collided = np.any(self.laser_data < 0.125)
