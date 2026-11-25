import math
import random
import time
from collections import deque

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import ComputePathToPose, FollowPath
from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

GOAL_DISTANCE = 1.0
MIN_GOAL_DISTANCE = 0.35
GOAL_CLEARANCE = 0.4
FAILED_GOAL_CLEARANCE = 0.25
FAILED_GOAL_TIMEOUT = 30.0
NO_GOAL_RETRY_DELAY = 1.0
MAP_STOP_DISTANCE = 0.3
SETTLE_TIME = 0.5
LOCALIZATION_TIMEOUT = 1.0


def yaw_from_quaternion(quaternion):
    return math.atan2(2 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y),
                      1 - 2 * (quaternion.y ** 2 + quaternion.z ** 2))


def is_free_goal(grid, x, y, clearance=GOAL_CLEARANCE):
    info = grid.info
    if info.resolution <= 0 or len(grid.data) != info.width * info.height:
        return False
    origin = info.origin
    yaw = yaw_from_quaternion(origin.orientation)
    dx, dy = x - origin.position.x, y - origin.position.y
    column = math.floor((math.cos(yaw) * dx + math.sin(yaw) * dy) / info.resolution)
    row = math.floor((-math.sin(yaw) * dx + math.cos(yaw) * dy) / info.resolution)
    radius = math.ceil(clearance / info.resolution)
    for row_offset in range(-radius, radius + 1):
        for column_offset in range(-radius, radius + 1):
            if math.hypot(row_offset, column_offset) * info.resolution > clearance:
                continue
            grid_x, grid_y = column + column_offset, row + row_offset
            if not (0 <= grid_x < info.width and 0 <= grid_y < info.height):
                return False
            if grid.data[grid_y * info.width + grid_x] != 0:
                return False
    return True


def random_goal(grid, position, failed_goals=()):
    info = grid.info
    if info.resolution <= 0 or len(grid.data) != info.width * info.height:
        return None
    origin = info.origin
    yaw = yaw_from_quaternion(origin.orientation)
    cosine, sine = math.cos(yaw), math.sin(yaw)
    dx, dy = position[0] - origin.position.x, position[1] - origin.position.y
    start = (math.floor((cosine * dx + sine * dy) / info.resolution),
             math.floor((-sine * dx + cosine * dy) / info.resolution))

    def traversable(column, row):
        return (0 <= column < info.width and 0 <= row < info.height and
                0 <= grid.data[row * info.width + column] < 99)

    if not traversable(*start):
        return None
    pending = deque([start])
    visited = {start}
    candidates = []
    while pending:
        column, row = pending.popleft()
        local_x = (column + 0.5) * info.resolution
        local_y = (row + 0.5) * info.resolution
        x = origin.position.x + cosine * local_x - sine * local_y
        y = origin.position.y + sine * local_x + cosine * local_y
        distance = math.hypot(x - position[0], y - position[1])
        if (MIN_GOAL_DISTANCE <= distance <= GOAL_DISTANCE and
                all(math.hypot(x - goal[0], y - goal[1]) >= FAILED_GOAL_CLEARANCE
                    for goal in failed_goals)):
            candidates.append((x, y))
        for column_offset, row_offset in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            neighbor = column + column_offset, row + row_offset
            if neighbor not in visited and traversable(*neighbor):
                visited.add(neighbor)
                pending.append(neighbor)
    return random.choice(candidates) if candidates else None


class SimulationMap(Node):
    def __init__(self):
        super().__init__('simulation_map')
        self.state = 'idle'
        self.active_goal = None
        self.destination = None
        self.map = None
        self.costmap = None
        self.failed_goals = deque(maxlen=50)
        self.next_goal_attempt = 0.0
        self.map_sequence = 0
        self.odom = None
        self.last_position = None
        self.distance_since_stop = 0.0
        self.settled_since = None
        self.settled_map_sequence = None
        self.settled_map_time = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.planner = ActionClient(self, ComputePathToPose, '/compute_path_to_pose')
        self.controller = ActionClient(self, FollowPath, '/follow_path')
        self.stop_publisher = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(
            OccupancyGrid, '/map', self.map_callback,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=ReliabilityPolicy.RELIABLE))
        self.create_subscription(
            OccupancyGrid, '/global_costmap/costmap', self.costmap_callback,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=ReliabilityPolicy.RELIABLE))
        self.create_subscription(Odometry, '/odometry/filtered', self.odom_callback, 10)
        self.create_timer(0.1, self.update_navigation)

    def map_callback(self, message):
        if message.header.frame_id != 'map':
            return
        self.map = message
        self.map_sequence += 1

    def costmap_callback(self, message):
        if message.header.frame_id == 'map':
            self.costmap = message

    def remember_failed_goal(self):
        if self.destination is not None:
            self.failed_goals.append((time.monotonic(), self.destination))
        self.destination = None

    def odom_callback(self, message):
        now = time.monotonic()
        position = (message.pose.pose.position.x, message.pose.pose.position.y)
        if self.last_position is not None and self.state in ('starting', 'following', 'cancelling'):
            self.distance_since_stop += math.dist(position, self.last_position)
        self.last_position = position
        velocity = message.twist.twist
        self.odom = (now, math.hypot(velocity.linear.x, velocity.linear.y),
                     abs(velocity.angular.z))
        if (self.state == 'following' and self.active_goal is not None and
                self.distance_since_stop >= MAP_STOP_DISTANCE):
            self.get_logger().info('Travelled 0.3 m; stopping for a map update')
            self.state = 'cancelling'
            self.active_goal.cancel_goal_async()
            self.stop_publisher.publish(Twist())

    def localization_is_fresh(self):
        return self.odom is not None and time.monotonic() - self.odom[0] <= LOCALIZATION_TIMEOUT

    def robot_pose(self):
        try:
            transform = self.tf_buffer.lookup_transform('map', 'base_footprint', Time())
        except TransformException:
            return None
        translation = transform.transform.translation
        return translation.x, translation.y

    def update_navigation(self):
        if not self.localization_is_fresh():
            if self.state == 'following' and self.active_goal is not None:
                self.get_logger().error('Odometry lost; stopping navigation')
                self.state = 'cancelling'
                self.active_goal.cancel_goal_async()
                self.stop_publisher.publish(Twist())
            return
        if self.state == 'mapping':
            self.stop_publisher.publish(Twist())
            if self.odom[1] >= 0.02 or self.odom[2] >= 0.08:
                self.settled_since = None
                self.settled_map_sequence = None
                self.settled_map_time = None
                return
            if self.settled_since is None:
                self.settled_since = time.monotonic()
                return
            if time.monotonic() - self.settled_since < SETTLE_TIME:
                return
            if self.settled_map_sequence is None:
                self.settled_map_sequence = self.map_sequence
                self.settled_map_time = self.get_clock().now().nanoseconds
                return
            if (self.map_sequence > self.settled_map_sequence and
                    Time.from_msg(self.map.header.stamp).nanoseconds > self.settled_map_time):
                self.distance_since_stop = 0.0
                self.state = 'idle'
                self.get_logger().info('Received a fresh map; resuming exploration')
            return
        if (self.state != 'idle' or self.map is None or self.costmap is None or
                not self.planner.server_is_ready() or not self.controller.server_is_ready()):
            return
        now = time.monotonic()
        if now < self.next_goal_attempt:
            return
        while self.failed_goals and now - self.failed_goals[0][0] >= FAILED_GOAL_TIMEOUT:
            self.failed_goals.popleft()
        position = self.robot_pose()
        if position is None:
            return
        if self.destination is None or not is_free_goal(self.map, *self.destination):
            self.destination = random_goal(
                self.costmap, position, [goal for _stamp, goal in self.failed_goals])
            if self.destination is not None:
                self.get_logger().info(
                    f'New exploration goal: ({self.destination[0]:.2f}, {self.destination[1]:.2f})')
        if self.destination is None:
            self.next_goal_attempt = now + NO_GOAL_RETRY_DELAY
            self.get_logger().warning(
                'No reachable exploration goal in the current costmap; waiting for an update',
                throttle_duration_sec=10.0)
            return
        x, y = self.destination
        yaw = math.atan2(y - position[1], x - position[0])
        goal = ComputePathToPose.Goal()
        goal.goal = PoseStamped()
        goal.goal.header.frame_id = 'map'
        goal.goal.header.stamp = self.get_clock().now().to_msg()
        goal.goal.pose.position.x = x
        goal.goal.pose.position.y = y
        goal.goal.pose.orientation.z = math.sin(yaw / 2)
        goal.goal.pose.orientation.w = math.cos(yaw / 2)
        goal.planner_id = 'GridBased'
        self.state = 'planning'
        self.planner.send_goal_async(goal).add_done_callback(self.plan_accepted)

    def plan_accepted(self, future):
        try:
            handle = future.result()
            if not handle.accepted:
                raise RuntimeError('Planner rejected the goal')
            handle.get_result_async().add_done_callback(self.plan_finished)
        except Exception as error:
            self.get_logger().warning(f'Planning request failed: {error}')
            self.remember_failed_goal()
            self.state = 'idle'

    def plan_finished(self, future):
        try:
            response = future.result()
            if response.status != GoalStatus.STATUS_SUCCEEDED or not response.result.path.poses:
                raise RuntimeError(f'No path to destination: {response.result.error_msg}')
            if not self.localization_is_fresh():
                raise RuntimeError('Odometry lost before starting path')
            goal = FollowPath.Goal()
            goal.path = response.result.path
            goal.controller_id = 'FollowPath'
            goal.goal_checker_id = 'goal_checker'
            goal.progress_checker_id = 'progress_checker'
            self.state = 'starting'
            self.controller.send_goal_async(goal).add_done_callback(self.follow_accepted)
        except Exception as error:
            self.get_logger().warning(f'Planning failed: {error}')
            self.remember_failed_goal()
            self.state = 'idle'

    def follow_accepted(self, future):
        try:
            self.active_goal = future.result()
            if not self.active_goal.accepted:
                self.active_goal = None
                raise RuntimeError('Controller rejected the path')
            self.state = 'following'
            self.active_goal.get_result_async().add_done_callback(self.follow_finished)
            if not self.localization_is_fresh() or self.distance_since_stop >= MAP_STOP_DISTANCE:
                self.state = 'cancelling'
                self.active_goal.cancel_goal_async()
                self.stop_publisher.publish(Twist())
        except Exception as error:
            self.get_logger().warning(f'Controller request failed: {error}')
            self.remember_failed_goal()
            self.state = 'idle'

    def follow_finished(self, future):
        was_cancelling = self.state == 'cancelling'
        try:
            response = future.result()
            if response.status != GoalStatus.STATUS_SUCCEEDED and not was_cancelling:
                self.get_logger().warning(f'Path ended: {response.result.error_msg}')
                self.remember_failed_goal()
            elif not was_cancelling:
                self.destination = None
        except Exception as error:
            self.get_logger().warning(f'Path failed: {error}')
            self.remember_failed_goal()
        self.active_goal = None
        self.stop_publisher.publish(Twist())
        self.settled_since = None
        self.settled_map_sequence = None
        self.settled_map_time = None
        self.state = 'mapping' if was_cancelling or self.distance_since_stop >= MAP_STOP_DISTANCE else 'idle'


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