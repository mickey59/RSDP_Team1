import os
import copy
import threading
import time
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GazeboNode
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, PointCloud2, PointField

from rover_simulation.ground_truth_map import (
    HEIGHT, ORIGIN_X, ORIGIN_Y, RESOLUTION, WIDTH, boxes, color_cloud_data, rasterize,
)


class GroundTruthNode(Node):
    def __init__(self):
        super().__init__('ground_truth_map')
        self.declare_parameter('world', 'blocks')
        world = self.get_parameter('world').value
        if world not in ('blocks', 'simple', 'one_block'):
            raise ValueError(f'Ground truth does not support world: {world}')
        world_path = os.path.join(get_package_share_directory('rover_simulation_pkg'), 'worlds', world + '.sdf')
        self.shapes = boxes(world_path)
        root = ET.parse(world_path).getroot()
        self.dynamic_models = {model.get('name') for model in root.findall('./world/model')
                               if model.findtext('static', 'false').strip().lower() != 'true'}
        self.poses = {}
        self.last_pose_time = 0.0
        self.lock = threading.Lock()
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.map_publisher = self.create_publisher(OccupancyGrid, '/ground_truth/occupancy', qos)
        self.rviz_map_publisher = self.create_publisher(OccupancyGrid, '/ground_truth/occupancy_rviz', qos)
        self.color_publisher = self.create_publisher(Image, '/ground_truth/color', qos)
        self.rviz_color_publisher = self.create_publisher(PointCloud2, '/ground_truth/color_rviz', qos)
        self.gazebo = GazeboNode()
        if self.dynamic_models:
            self.gazebo.subscribe(Pose_V, f'/world/{world}/dynamic_pose/info', self.receive_poses)
        self.create_timer(1.0, self.publish_maps)

    def receive_poses(self, message):
        poses = {}
        for item in message.pose:
            if item.name in self.dynamic_models:
                position = item.position
                rotation = item.orientation
                poses[item.name] = ((position.x, position.y, position.z),
                                    (rotation.x, rotation.y, rotation.z, rotation.w))
        if self.dynamic_models.issubset(poses):
            with self.lock:
                self.poses = poses
                self.last_pose_time = time.monotonic()

    def publish_maps(self):
        with self.lock:
            if self.dynamic_models and (not self.dynamic_models.issubset(self.poses)
                                        or time.monotonic() - self.last_pose_time > 2.0):
                self.get_logger().warning('Waiting for current Gazebo model poses', throttle_duration_sec=5.0)
                return
            poses = dict(self.poses)
        occupancy, rgb = rasterize(self.shapes, poses)
        stamp = self.get_clock().now().to_msg()
        grid = OccupancyGrid()
        grid.header.frame_id = 'world'
        grid.header.stamp = stamp
        grid.info.map_load_time = stamp
        grid.info.resolution = RESOLUTION
        grid.info.width = WIDTH
        grid.info.height = HEIGHT
        grid.info.origin.position.x = ORIGIN_X
        grid.info.origin.position.y = ORIGIN_Y
        grid.info.origin.orientation.w = 1.0
        grid.data = occupancy
        image = Image()
        image.header = grid.header
        image.height = HEIGHT
        image.width = WIDTH
        image.encoding = 'rgb8'
        image.step = WIDTH * 3
        image.data = bytes(rgb)
        self.map_publisher.publish(grid)
        self.color_publisher.publish(image)
        rviz_grid = OccupancyGrid()
        rviz_grid.header.stamp = stamp
        rviz_grid.header.frame_id = 'odom'
        rviz_grid.info = copy.deepcopy(grid.info)
        rviz_grid.info.origin.position.z = 0.005
        rviz_grid.data = occupancy
        self.rviz_map_publisher.publish(rviz_grid)
        cloud = PointCloud2()
        cloud.header = rviz_grid.header
        cloud.height = HEIGHT
        cloud.width = WIDTH
        cloud.fields = [PointField(name=name, offset=offset, datatype=PointField.FLOAT32, count=1)
                for name, offset in (('x', 0), ('y', 4), ('z', 8), ('rgb', 12))]
        cloud.point_step = 16
        cloud.row_step = WIDTH * cloud.point_step
        cloud.is_dense = True
        cloud.data = bytes(color_cloud_data(rgb))
        self.rviz_color_publisher.publish(cloud)


def main(args=None):
    rclpy.init(args=args)
    node = GroundTruthNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()