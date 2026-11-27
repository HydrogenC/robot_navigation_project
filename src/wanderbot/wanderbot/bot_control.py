import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped, Twist
from sensor_msgs.msg import LaserScan
import math
import numpy as np

RAD2DEG = 180 / math.pi

class ObstacleAvoidance(Node):
    def __init__(self, name):
        super().__init__(name)
        #订阅雷达数据话题
        self.sub_laser = self.create_subscription(LaserScan, "/scan", self.register_scan, 1)
        #发布小车速度话题
        self.pub_vel = self.create_publisher(Twist, '/cmd_vel', 1)
        
        #设置参数
        self.declare_parameter("linear", 0.3) #线速度
        self.linear = self.get_parameter('linear').get_parameter_value().double_value
        self.declare_parameter("angular", 1.0) #角速度
        self.angular = self.get_parameter('angular').get_parameter_value().double_value
        self.declare_parameter("LaserAngle", 45.0) #雷达避障检测角度(-LaserAngle, LaserAngle)
        self.laser_angle = self.get_parameter('LaserAngle').get_parameter_value().double_value
        self.declare_parameter("ResponseDist", 0.55) #避障响应距离
        self.response_dist = self.get_parameter('ResponseDist').get_parameter_value().double_value

    # 停止小车
    def terminate(self):
        ts = Twist()
        ts.linear.x = 0.0
        ts.angular.z = 0.0
        self.pub_vel.publish(ts)

    def move_forward(self):
        ts = Twist()
        ts.linear.x = self.linear
        ts.angular.z = 0.0
        self.pub_vel.publish(ts)

        self.get_logger().info(f"Moving forward at speed {self.linear}")

    def turn(self, direction: int):
        ts = Twist()
        ts.linear.x = 0.0
        ts.angular.z = direction * self.angular
        self.pub_vel.publish(ts)

        self.get_logger().info(f"Turing {'right' if direction > 0 else 'left'} at angular speed {self.linear}")
    
    # 搜索某方向最窄的通道宽度
    def search_passage(self, ranges: np.array, center: int, angle_increment: float, max_width = 20):
        search_width = 1
        min_passage = 999999
        while search_width < max_width:
            min_dist = min(ranges[center - search_width], ranges[(center + search_width) % len(ranges)])
            passage = 2 * min_dist * math.sin(search_width * angle_increment)
            min_passage = min(passage, min_passage)
            search_width += 1
        
        return min_passage


    # TODO 雷达数据回调函数，实现小车的避障逻辑
    # 可以自由修改本函数和其他参数，或添加任何其他需要的函数和类变量，提供的代码仅作参考和提示用
    def register_scan(self, scan_data):
        if not isinstance(scan_data, LaserScan): return
        ranges = np.array(scan_data.ranges)

        hindered = False
        for dist in ranges:
            if dist <= self.response_dist:
                hindered = True
                break
        
        if not hindered:
            self.move_forward()
            return

        passages = []

        for i in range(len(ranges)):
            # 获得当前距离数据对应的角度
            angle = (scan_data.angle_min + scan_data.angle_increment * i) * RAD2DEG
            if angle > self.laser_angle and 360 - angle > self.laser_angle:
                continue

            passages.append((angle, self.search_passage(ranges, i, scan_data.angle_increment)))
        
        if passages[0][1] > 0.04:
            self.move_forward()
            return

        self.turn(1)

        
def main():
    rclpy.init()
    laser_avoid = ObstacleAvoidance("laser_avoidance")
    print ("laser avoidance started")
    try:
        rclpy.spin(laser_avoid)
    except KeyboardInterrupt:
        pass
    finally:
        laser_avoid.terminate()
        laser_avoid.destroy_node()