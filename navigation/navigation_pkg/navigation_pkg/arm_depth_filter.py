from collections import deque
from copy import deepcopy
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformException, TransformListener

from navigation_pkg.robot_model import ARM_PREFIX, LINK_COLLISION_PROXIES

MASK_PADDING = 0.02
ROVER_HALF_LENGTH = 0.22
ROVER_HALF_WIDTH = 0.305
ROVER_PADDING = 0.10
MAX_IMAGE_WAIT = 1.0


def points_inside_collision(points, shape, dimensions, origin, padding):
    local = points - np.asarray(origin)
    if shape == 'box':
        half_size = np.asarray(dimensions) / 2.0 + padding
        return np.all(np.abs(local) <= half_size, axis=-1)
    if shape == 'cylinder':
        radius, length = dimensions
        return ((local[..., 0] ** 2 + local[..., 1] ** 2 <= (radius + padding) ** 2) &
                (np.abs(local[..., 2]) <= length / 2.0 + padding))
    raise ValueError(f'Unsupported collision shape: {shape}')


def transform_points(points, transform):
    rotation = transform.rotation
    x, y, z, w = rotation.x, rotation.y, rotation.z, rotation.w
    matrix = np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])
    translation = transform.translation
    return points @ matrix.T + (translation.x, translation.y, translation.z)


def mask_arm_depth(depth, camera_matrix, transforms, padding=MASK_PADDING):
    focal_x, focal_y = camera_matrix[0], camera_matrix[4]
    if focal_x <= 0 or focal_y <= 0:
        raise ValueError('Camera calibration has invalid focal lengths')
    valid = np.isfinite(depth) & (depth > 0)
    rows, columns = np.nonzero(valid)
    values = depth[rows, columns]
    points = np.column_stack(((columns - camera_matrix[2]) * values / focal_x,
                              (rows - camera_matrix[5]) * values / focal_y,
                              values))
    rover_points = transform_points(points, transforms['base_footprint'])
    masked = ((np.abs(rover_points[:, 0]) <= ROVER_HALF_LENGTH + ROVER_PADDING) &
              (np.abs(rover_points[:, 1]) <= ROVER_HALF_WIDTH + ROVER_PADDING))
    for link, (shape, dimensions, origin) in LINK_COLLISION_PROXIES.items():
        if shape == 'box':
            size = tuple(float(value) for value in dimensions['size'].split())
        else:
            size = (float(dimensions['radius']), float(dimensions['length']))
        offset = tuple(float(value) for value in origin.split())
        link_points = transform_points(points, transforms[ARM_PREFIX + link])
        masked |= points_inside_collision(link_points, shape, size, offset, padding)
    result = depth.copy()
    result[rows[masked], columns[masked]] = np.nan
    return result


class ArmDepthFilter(Node):
    def __init__(self):
        super().__init__('arm_depth_filter')
        self.camera_info = None
        self.pending = deque(maxlen=4)
        self.tf_buffer = Buffer(node=self)
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.publisher = self.create_publisher(
            Image, '/camera/depth/arm_filtered', qos_profile_sensor_data)
        self.create_subscription(
            CameraInfo, '/camera/camera_info', self.camera_info_callback,
            qos_profile_sensor_data)
        self.create_subscription(
            Image, '/camera/depth/image_raw', self.image_callback,
            qos_profile_sensor_data)
        self.create_timer(0.02, self.process_image)

    def camera_info_callback(self, message):
        self.camera_info = message

    def image_callback(self, message):
        self.pending.append((time.monotonic(), message))

    def process_image(self):
        if not self.pending or self.camera_info is None:
            return
        received, message = self.pending[0]
        if time.monotonic() - received > MAX_IMAGE_WAIT:
            self.pending.popleft()
            self.get_logger().warning('Dropping depth image without arm transforms',
                                      throttle_duration_sec=5.0)
            return
        if (message.width != self.camera_info.width or
                message.height != self.camera_info.height or
                message.header.frame_id != self.camera_info.header.frame_id):
            self.pending.popleft()
            self.get_logger().warning('Depth image does not match camera calibration',
                                      throttle_duration_sec=5.0)
            return
        try:
            stamp = Time.from_msg(message.header.stamp)
            transforms = {
                ARM_PREFIX + link: self.tf_buffer.lookup_transform(
                    ARM_PREFIX + link, message.header.frame_id, stamp).transform
                for link in LINK_COLLISION_PROXIES
            }
            transforms['base_footprint'] = self.tf_buffer.lookup_transform(
                'base_footprint', message.header.frame_id, stamp).transform
        except TransformException:
            return
        self.pending.popleft()
        if message.encoding not in ('32FC1', '16UC1'):
            self.get_logger().error(f'Unsupported depth encoding: {message.encoding}',
                                    throttle_duration_sec=5.0)
            return
        try:
            endian = '>' if message.is_bigendian else '<'
            dtype = np.dtype(endian + ('f4' if message.encoding == '32FC1' else 'u2'))
            data = bytearray(message.data)
            depth_view = np.ndarray((message.height, message.width), dtype=dtype,
                                    buffer=data, strides=(message.step, dtype.itemsize))
            scale = 1.0 if message.encoding == '32FC1' else 0.001
            depth = depth_view.astype(np.float32) * scale
            filtered = mask_arm_depth(depth, self.camera_info.k, transforms)
            masked = np.isfinite(depth) & (depth > 0) & np.isnan(filtered)
            depth_view[masked] = np.nan if message.encoding == '32FC1' else 0
            output = deepcopy(message)
            output.data = bytes(data)
            self.publisher.publish(output)
        except (ValueError, KeyError) as error:
            self.get_logger().error(f'Cannot filter depth image: {error}',
                                    throttle_duration_sec=5.0)


def main(args=None):
    rclpy.init(args=args)
    node = ArmDepthFilter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()