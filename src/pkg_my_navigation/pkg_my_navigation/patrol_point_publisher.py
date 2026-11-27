from patrol_interfaces.action import Patrol

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
import numpy as np
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster

from pkg_my_navigation.navigation_controller import create_transform_stamped

goals_per_publish = 5
counter = 0

def make_point(rng: np.random.Generator):
    point = rng.uniform([-2.4, -2.4], [2.4, 2.4], size=2)
    return point[0], point[1]


class PatrolPointPublisher(Node):

    def __init__(self):
        super().__init__('patrol_point_publisher')
        self.point_dict = {}
        self.tf_static_broadcaster = StaticTransformBroadcaster(self)

        self._action_client = ActionClient(self, Patrol, 'patrol_action')
        self._action_client.wait_for_server()
        

    def publish_point_transform(self, name: str, x: float, y: float):
        transform = create_transform_stamped(name, x, y, self.get_clock().now().to_msg())
        self.tf_static_broadcaster.sendTransform(transform)
        print(f"Published point {name} ({x:.2f}, {y:.2f})")

    def make_points(self, num_points: int):
        global counter
        point_coords = [make_point(np.random.default_rng()) for _ in range(num_points)]
        point_names = [f'point{i}' for i in range(counter, counter + num_points)]
        
        for name_, coord in zip(point_names, point_coords):
            self.publish_point_transform(name_, coord[0], coord[1])
            self.point_dict[name_] = coord
        
        counter += num_points
        return point_names

    def send_goal(self, num_points):
        goal_msg = Patrol.Goal()

        goal_msg.points = self.make_points(num_points)

        self._send_goal_future = self._action_client.send_goal_async(goal_msg, feedback_callback=self.feedback_callback)
        self._send_goal_future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().info('Goal rejected')
            return

        self.get_logger().info('Goal accepted')

        self._get_result_future = goal_handle.get_result_async()
        self._get_result_future.add_done_callback(self.get_result_callback)

    def get_result_callback(self, future):
        result = future.result().result
        self.get_logger().info(f'All points success: {result.all_success}')
        self.send_goal(goals_per_publish)

    
    def feedback_callback(self, feedback_msg):
        feedback = feedback_msg.feedback
        point = self.point_dict[feedback.point_arrived]
        if feedback.success:
            self.get_logger().info(f'Arrived point: {feedback.point_arrived} ({point[0]:.2f}, {point[1]:.2f})')
        else:
            self.get_logger().info(f'Failed to arrive point: {feedback.point_arrived} ({point[0]:.2f}, {point[1]:.2f})')


def main(args=None):
    rclpy.init(args=args)

    action_client = PatrolPointPublisher()

    action_client.send_goal(goals_per_publish)
    rclpy.spin(action_client)
    action_client.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()