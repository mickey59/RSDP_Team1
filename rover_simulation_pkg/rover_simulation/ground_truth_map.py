import math
import struct
import xml.etree.ElementTree as ET


RESOLUTION = 0.01
ORIGIN_X = -2.6
ORIGIN_Y = -1.6
WIDTH = 520
HEIGHT = 320


def color_cloud_data(rgb):
    if len(rgb) != WIDTH * HEIGHT * 3:
        raise ValueError('Color data does not match the grid dimensions')
    data = bytearray(WIDTH * HEIGHT * 16)
    for row in range(HEIGHT):
        for column in range(WIDTH):
            index = row * WIDTH + column
            red, green, blue = rgb[index * 3:index * 3 + 3]
            color = (red << 16) | (green << 8) | blue
            struct.pack_into('<fffI', data, index * 16,
                             ORIGIN_X + (column + 0.5) * RESOLUTION,
                             ORIGIN_Y + (row + 0.5) * RESOLUTION, 0.0, color)
    return data


def pose(element):
    values = [float(value) for value in element.findtext('pose', '0 0 0 0 0 0').split()]
    if len(values) != 6 or any(abs(value) > 1e-9 for value in values[3:]):
        raise ValueError('Ground truth only supports axis-aligned SDF poses')
    return values[:3]


def boxes(world_path):
    root = ET.parse(world_path).getroot()
    result = []
    for model in root.findall('./world/model'):
        if model.get('name') == 'ground_plane':
            continue
        model_pose = pose(model)
        for link in model.findall('link'):
            link_pose = pose(link)
            for kind in ('collision', 'visual'):
                for shape in link.findall(kind):
                    size_text = shape.findtext('./geometry/box/size')
                    if size_text is None:
                        raise ValueError(f'Unsupported {kind} geometry in {model.get("name")}')
                    size = [float(value) for value in size_text.split()]
                    shape_pose = pose(shape)
                    center = [model_pose[axis] + link_pose[axis] + shape_pose[axis]
                              for axis in range(3)]
                    color_text = shape.findtext('./material/diffuse', '0.7 0.7 0.7 1')
                    color = tuple(round(max(0.0, min(1.0, float(value))) * 255)
                                  for value in color_text.split()[:3])
                    result.append((model.get('name'), kind, center, size, color, model_pose))
    return result


def rasterize(shapes, model_poses=None):
    occupancy = [0] * (WIDTH * HEIGHT)
    rgb = bytearray([179, 179, 179] * (WIDTH * HEIGHT))
    top = [0.0] * (WIDTH * HEIGHT)
    model_poses = model_poses or {}
    for name, kind, center, size, color, initial_pose in shapes:
        position, quaternion = model_poses.get(name, (initial_pose, (0.0, 0.0, 0.0, 1.0)))
        x, y, z, w = quaternion
        rotation = (
            (1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)),
            (2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)),
            (2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)),
        )
        relative = [center[axis] - initial_pose[axis] for axis in range(3)]
        center = [position[row] + sum(rotation[row][axis] * relative[axis] for axis in range(3))
                  for row in range(3)]
        extent = [sum(abs(rotation[row][axis]) * size[axis] / 2 for axis in range(3))
                  for row in range(3)]
        if kind == 'collision' and center[2] + extent[2] <= 0.02:
            continue
        start_x = max(0, math.floor((center[0] - extent[0] - ORIGIN_X) / RESOLUTION + 1e-9))
        end_x = min(WIDTH, math.ceil((center[0] + extent[0] - ORIGIN_X) / RESOLUTION - 1e-9))
        start_y = max(0, math.floor((center[1] - extent[1] - ORIGIN_Y) / RESOLUTION + 1e-9))
        end_y = min(HEIGHT, math.ceil((center[1] + extent[1] - ORIGIN_Y) / RESOLUTION - 1e-9))
        for row in range(start_y, end_y):
            for column in range(start_x, end_x):
                index = row * WIDTH + column
                if kind == 'collision':
                    occupancy[index] = 100
                else:
                    delta_x = ORIGIN_X + (column + 0.5) * RESOLUTION - center[0]
                    delta_y = ORIGIN_Y + (row + 0.5) * RESOLUTION - center[1]
                    lower, upper = -math.inf, math.inf
                    for axis in range(3):
                        offset = rotation[0][axis] * delta_x + rotation[1][axis] * delta_y
                        direction = rotation[2][axis]
                        if abs(direction) < 1e-12:
                            if abs(offset) > size[axis] / 2:
                                lower, upper = 1.0, 0.0
                                break
                        else:
                            ends = ((-size[axis] / 2 - offset) / direction,
                                    (size[axis] / 2 - offset) / direction)
                            lower = max(lower, min(ends))
                            upper = min(upper, max(ends))
                    height = center[2] + upper
                    if lower <= upper and height > top[index]:
                        top[index] = height
                        rgb[index * 3:index * 3 + 3] = bytes(color)
    return occupancy, rgb