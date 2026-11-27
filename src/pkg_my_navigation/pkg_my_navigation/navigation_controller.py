import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import LaserScan
from builtin_interfaces.msg import Time
from rclpy.duration import Duration
from rclpy.action import ActionServer
from geometry_msgs.msg import PoseStamped, Point, Quaternion, Pose, Twist, TransformStamped
from std_msgs.msg import Header

from pkg_my_navigation.navigator_base import NavigatorBase
from patrol_interfaces.action import Patrol

def create_transform_stamped(
    name: str,
    x: float,
    y: float,
    stamp: Time
) -> TransformStamped:
    transform = TransformStamped()
    transform.header.stamp = stamp
    transform.header.frame_id = 'odom'
    transform.child_frame_id = name
    transform.transform.translation.x = x
    transform.transform.translation.y = y
    transform.transform.translation.z = 0.0
    transform.transform.rotation.x = 0.0
    transform.transform.rotation.y = 0.0
    transform.transform.rotation.z = 0.0
    transform.transform.rotation.w = 1.0
    return transform

def create_pose_stamped(
    frame_id: str,
    x: float,
    y: float,
    stamp: Time
) -> PoseStamped:
    # Create the PoseStamped message object
    pose_stamped = PoseStamped()

    # Create and fill the header with frame_id and timestamp
    header = Header()
    header.frame_id = frame_id

    # Get current ROS time and convert to Time message
    header.stamp = stamp

    # Create and fill the position message with x, y, z coordinates
    position = Point(x=x, y=y, z=0.0)
    orientation = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)

    # Create Pose message and combine position and orientation
    pose = Pose()
    pose.position = position
    pose.orientation = orientation

    # Combine header and pose into the final PoseStamped message
    pose_stamped.header = header
    pose_stamped.pose = pose

    return pose_stamped

def spin_for(node: Node, duration: float):
    try:
        # Spin for exactly 1 second (processes all callbacks that arrive)
        end_time = node.get_clock().now() + Duration(seconds=duration)
        while rclpy.ok() and node.get_clock().now() < end_time:
            rclpy.spin_once(node, timeout_sec=0.01)   # small timeout keeps it responsive
    except Exception as e:
        node.get_logger().error(f"Error in spin_for: {e}")
        node.destroy_node()
        rclpy.shutdown()

class NavigationController(Node):
    def __init__(self, navigator: NavigatorBase):
        super().__init__('navigation_controller')

        self.action_server = ActionServer(self, Patrol, 'patrol_action', self.action_callback)
        self.navigator = navigator

    def action_callback(self, goal_handle):
        self.get_logger().info('Scheduling patrol task...')

        result = Patrol.Result()
        points = goal_handle.request.points
        point_index = 0
        result.all_success = True

        while rclpy.ok() and point_index < len(points):
            ret = self.navigator.navigate(points[point_index])

            feedback_msg = Patrol.Feedback()
            feedback_msg.point_arrived = points[point_index]
            feedback_msg.success = ret
            goal_handle.publish_feedback(feedback_msg)
            if not ret:
                result.all_success = False

            point_index += 1

        goal_handle.succeed()
        return result
    

def main(args=None):
    rclpy.init()

    use_rl_navigator = True

    if not use_rl_navigator:
        from pkg_my_navigation.nav2_navigator import Nav2Navigator

        # The stable and workable navigator
        navigator = Nav2Navigator('my_navigator')
    else:
        # These are also options, but they cannot work stably
        import stable_baselines3 as sb3
        # Load SAC model
        # model = sb3.SAC.load('./checkpoints/rl_model_11_20000_steps.zip')
        # Load BC-trained PPO model
        model = sb3.PPO.load('./checkpoints/bc_trained_5_ppo.zip')

        from pkg_my_navigation.rl_navigator import RlNavigator
        navigator = RlNavigator('my_navigator', model)

    try:
        navigation_controller = NavigationController(navigator)
        rclpy.spin(navigation_controller)
    finally:
        if navigation_controller:
            navigation_controller.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
