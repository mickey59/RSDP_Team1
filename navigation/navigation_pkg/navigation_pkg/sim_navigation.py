import math
import random
import threading
import time
import xml.etree.ElementTree as ET
from pathlib import Path

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GazeboNode
from nav_msgs.msg import OccupancyGrid, Odometry
from nav2_msgs.action import ComputePathToPose, FollowPath
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tf2_ros import TransformBroadcaster

RESOLUTION = 0.05
MAP_SIZE = 200
MAP_ORIGIN = -5.0
GOAL_CLEARANCE = 0.55


def read_obstacles(world_path):
    root = ET.parse(world_path).getroot()
    obstacles = []
    for model in root.findall('./world/model'):
        collision_box = model.find('./link/collision/geometry/box/size')
        if collision_box is None:
            continue
        pose = [float(value) for value in model.findtext('pose', '0 0 0 0 0 0').split()]
        size = [float(value) for value in collision_box.text.split()]
        if any(abs(angle) > 1e-9 for angle in pose[3:]):
            raise ValueError('Rotated obstacle boxes are not supported')
        obstacles.append((pose[0] - size[0] / 2, pose[0] + size[0] / 2,
                          pose[1] - size[1] / 2, pose[1] + size[1] / 2))
    if not obstacles:
        raise ValueError('No obstacle boxes found in the simulation world')
    return obstacles


def is_clear(x, y, obstacles, margin=0.0):
    return all(not (left - margin <= x <= right + margin and
                    bottom - margin <= y <= top + margin)
               for left, right, bottom, top in obstacles)


def read_arena_bounds(world_path):
    root = ET.parse(world_path).getroot()
    walls = {}
    for name in ('west', 'east', 'south', 'north'):
        model = root.find(f'./world/model[@name="wall_{name}"]')
        if model is None:
            raise ValueError(f'Missing arena wall: {name}')
        pose = [float(value) for value in model.findtext('pose').split()]
        size = [float(value) for value in model.findtext('./link/collision/geometry/box/size').split()]
        walls[name] = (pose, size)
    return (walls['west'][0][0] + walls['west'][1][0] / 2,
            walls['east'][0][0] - walls['east'][1][0] / 2,
            walls['south'][0][1] + walls['south'][1][1] / 2,
            walls['north'][0][1] - walls['north'][1][1] / 2)


def random_goal(obstacles, bounds, position):
    left, right, bottom, top = bounds
    if right - left <= 2 * GOAL_CLEARANCE or top - bottom <= 2 * GOAL_CLEARANCE:
        return None
    for _attempt in range(100):
        x = random.uniform(left + GOAL_CLEARANCE, right - GOAL_CLEARANCE)
        y = random.uniform(bottom + GOAL_CLEARANCE, top - GOAL_CLEARANCE)
        if (is_clear(x, y, obstacles, GOAL_CLEARANCE) and
                math.hypot(x - position[0], y - position[1]) >= 0.8):
            return x, y
    return None


def yaw_from_quaternion(quaternion):
    return math.atan2(2 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y),
                      1 - 2 * (quaternion.y ** 2 + quaternion.z ** 2))


class SimulationMap(Node):
    def __init__(self):
        super().__init__('simulation_map')
        world_path = Path(get_package_share_directory('navigation_pkg')) / 'worlds' / 'navigation_test.sdf'
        self.obstacles = read_obstacles(world_path)
        self.bounds = read_arena_bounds(world_path)
        self.pose_lock = threading.Lock()
        self.gazebo_pose = None
        self.odom = None
        self.state = 'idle'
        self.active_goal = None
        self.planner = ActionClient(self, ComputePathToPose, '/compute_path_to_pose')
        self.controller = ActionClient(self, FollowPath, '/follow_path')
        self.stop_publisher = self.create_publisher(Twist, '/cmd_vel', 10)
        self.map_publisher = self.create_publisher(
            OccupancyGrid, '/map', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                              reliability=ReliabilityPolicy.RELIABLE))
        self.transform_broadcaster = TransformBroadcaster(self)
        self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.gazebo_node = GazeboNode()
        self.gazebo_node.subscribe(Pose_V, '/world/navigation_test/dynamic_pose/info',
                                   self.gazebo_callback)
        self.create_timer(0.1, self.publish_transform)
        self.create_timer(1.0, self.choose_goal)
        self.publish_map()

    def publish_map(self):
        grid = OccupancyGrid()
        grid.header.frame_id = 'map'
        grid.header.stamp = self.get_clock().now().to_msg()
        grid.info.resolution = RESOLUTION
        grid.info.width = MAP_SIZE
        grid.info.height = MAP_SIZE
        grid.info.origin.position.x = MAP_ORIGIN
        grid.info.origin.position.y = MAP_ORIGIN
        grid.info.origin.orientation.w = 1.0
        left, right, bottom, top = self.bounds
        grid.data = []
        for row in range(MAP_SIZE):
            y = MAP_ORIGIN + (row + 0.5) * RESOLUTION
            for column in range(MAP_SIZE):
                x = MAP_ORIGIN + (column + 0.5) * RESOLUTION
                free = (left < x < right and bottom < y < top and
                        is_clear(x, y, self.obstacles, RESOLUTION / 2))
                grid.data.append(0 if free else 100)
        self.map_publisher.publish(grid)
        self.get_logger().info('Published obstacle map from Gazebo world')

    def gazebo_callback(self, message):
        for pose in message.pose:
            if pose.name == 'leo_rover':
                with self.pose_lock:
                    self.gazebo_pose = (pose.position.x, pose.position.y,
                                        yaw_from_quaternion(pose.orientation), time.monotonic())
                break

    def odom_callback(self, message):
        pose = message.pose.pose
        self.odom = (pose.position.x, pose.position.y,
                     yaw_from_quaternion(pose.orientation), time.monotonic())

    def publish_transform(self):
        with self.pose_lock:
            ground_truth = self.gazebo_pose
        odom = self.odom
        if ground_truth is None or odom is None:
            return
        if time.monotonic() - min(ground_truth[3], odom[3]) > 1.0:
            return
        angle = ground_truth[2] - odom[2]
        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = 'map'
        transform.child_frame_id = 'odom'
        transform.transform.translation.x = ground_truth[0] - (
            math.cos(angle) * odom[0] - math.sin(angle) * odom[1])
        transform.transform.translation.y = ground_truth[1] - (
            math.sin(angle) * odom[0] + math.cos(angle) * odom[1])
        transform.transform.rotation.z = math.sin(angle / 2)
        transform.transform.rotation.w = math.cos(angle / 2)
        self.transform_broadcaster.sendTransform(transform)

    def localization_is_fresh(self):
        with self.pose_lock:
            ground_truth = self.gazebo_pose
        return (ground_truth is not None and self.odom is not None and
                time.monotonic() - min(ground_truth[3], self.odom[3]) <= 1.0)

    def choose_goal(self):
        with self.pose_lock:
            ground_truth = self.gazebo_pose
        if not self.localization_is_fresh():
            if self.state == 'following' and self.active_goal is not None:
                self.get_logger().error('Localization lost; cancelling navigation')
                self.active_goal.cancel_goal_async()
                self.stop_publisher.publish(Twist())
                self.state = 'cancelling'
            return
        if self.state != 'idle' or not self.planner.server_is_ready() or not self.controller.server_is_ready():
            return
        destination = random_goal(self.obstacles, self.bounds, ground_truth)
        if destination is None:
            self.get_logger().error('No clear random destination found')
            return
        x, y = destination
        goal = ComputePathToPose.Goal()
        goal.goal = PoseStamped()
        goal.goal.header.frame_id = 'map'
        goal.goal.header.stamp = self.get_clock().now().to_msg()
        goal.goal.pose.position.x = x
        goal.goal.pose.position.y = y
        goal.goal.pose.orientation.w = 1.0
        goal.planner_id = 'GridBased'
        self.state = 'planning'
        self.get_logger().info(f'Planning to ({x:.2f}, {y:.2f})')
        self.planner.send_goal_async(goal).add_done_callback(self.plan_accepted)

    def plan_accepted(self, future):
        try:
            handle = future.result()
            if not handle.accepted:
                self.get_logger().warning('Planner rejected the goal')
                self.state = 'idle'
                return
            handle.get_result_async().add_done_callback(self.plan_finished)
        except Exception as error:
            self.get_logger().error(f'Planning request failed: {error}')
            self.state = 'idle'

    def plan_finished(self, future):
        try:
            response = future.result()
            if response.status != GoalStatus.STATUS_SUCCEEDED or not response.result.path.poses:
                self.get_logger().warning(f'No path to destination: {response.result.error_msg}')
                self.state = 'idle'
                return
            if not self.localization_is_fresh():
                self.get_logger().warning('Localization lost before starting path')
                self.state = 'idle'
                return
            goal = FollowPath.Goal()
            goal.path = response.result.path
            goal.controller_id = 'FollowPath'
            goal.goal_checker_id = 'goal_checker'
            goal.progress_checker_id = 'progress_checker'
            self.state = 'starting'
            self.controller.send_goal_async(goal).add_done_callback(self.follow_accepted)
        except Exception as error:
            self.get_logger().error(f'Planning failed: {error}')
            self.state = 'idle'

    def follow_accepted(self, future):
        try:
            self.active_goal = future.result()
            if not self.active_goal.accepted:
                self.get_logger().warning('Controller rejected the path')
                self.active_goal = None
                self.state = 'idle'
                return
            self.state = 'following'
            self.get_logger().info('Following path')
            self.active_goal.get_result_async().add_done_callback(self.follow_finished)
            if not self.localization_is_fresh():
                self.get_logger().error('Localization lost; cancelling navigation')
                self.active_goal.cancel_goal_async()
                self.stop_publisher.publish(Twist())
                self.state = 'cancelling'
        except Exception as error:
            self.get_logger().error(f'Controller request failed: {error}')
            self.active_goal = None
            self.state = 'idle'

    def follow_finished(self, future):
        try:
            response = future.result()
            if response.status == GoalStatus.STATUS_SUCCEEDED:
                self.get_logger().info('Reached destination')
            else:
                self.get_logger().warning(f'Path ended: {response.result.error_msg}')
        except Exception as error:
            self.get_logger().error(f'Path failed: {error}')
        self.active_goal = None
        self.stop_publisher.publish(Twist())
        self.state = 'idle'


def main(args=None):
    rclpy.init(args=args)
    node = SimulationMap()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            if node.active_goal is not None:
                node.active_goal.cancel_goal_async()
            node.stop_publisher.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()