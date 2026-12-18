"""Build the simulation robot description from the rover and MyCobot URDF."""

import math
import xml.etree.ElementTree as ET

from arm_control.tool_geometry import BRUSH_HANDLE_LENGTH, BRUSH_HEAD_OFFSET, BRUSH_TILT
from rover_simulation.arm_model import ARM_PREFIX, URDF_JOINT_NAMES

ARM_MOUNT_ORIGIN = '-0.08 0 0.156'
ARM_MOUNT_Z = 0.156
ARM_SUPPORT_POLE_BOTTOM_Z = 0.006
ARM_SUPPORT_POLE_HEIGHT = 0.14
ARM_SUPPORT_PLATE_SIZE = 0.11
ARM_SUPPORT_PLATE_THICKNESS = 0.01
STANDALONE_ARM_MOUNT_ORIGIN = '0.0615 0 0.036'
SIMULATED_JOINT_VELOCITY = '1.0'
LINK_MASSES = {
    'g_base': 0.14,
    'joint1': 0.12,
    'joint2': 0.12,
    'joint3': 0.11,
    'joint4': 0.10,
    'joint5': 0.08,
    'joint6': 0.06,
    'joint6_flange': 0.04,
}
LINK_COLLISION_PROXIES = {
    'g_base': ('cylinder', {'radius': '0.055', 'length': '0.06'},
               '0 0 -0.03'),
    'joint1': ('cylinder', {'radius': '0.04', 'length': '0.07'},
               '0 0 0'),
    'joint2': ('cylinder', {'radius': '0.035', 'length': '0.08'},
               '0 0 -0.04'),
    'joint3': ('box', {'size': '0.11 0.055 0.055'},
               '-0.055 0 0.03'),
    'joint4': ('box', {'size': '0.10 0.05 0.05'},
               '-0.05 0 0.03'),
    'joint5': ('box', {'size': '0.07 0.045 0.045'},
               '0 -0.02 -0.02'),
    'joint6': ('box', {'size': '0.055 0.04 0.04'},
               '0 0 -0.02'),
    'joint6_flange': ('box', {'size': '0.04 0.04 0.03'},
                      '0 0 -0.01'),
}
LEO_COLLISION_BOXES = {
    'base_link': ('0.311 0.283 0.098', '-0.0225 0 -0.043'),
    'rocker_L_link': ('0.368 0.101 0.164', '0 0.0005 -0.0318'),
    'rocker_R_link': ('0.368 0.101 0.164', '0 0.0005 -0.0318'),
}
VISUAL_MESH_OVERRIDES = {
    'joint1': ('package://mycobot_description/urdf/mycobot_280_m5/joint1.dae',
               '0 0 0', '0 0 -1.5708'),
    'joint5': ('package://mycobot_description/urdf/mycobot_280_m5/joint5.dae',
               '0 0 -0.03356', '-1.5708 0 0'),
}

RAMP_ANGLE = math.radians(7.0)
RAMP_RISE = 0.030
RAMP_RUN = RAMP_RISE / math.tan(RAMP_ANGLE)
RAMP_FLAT_LENGTH = 0.150
RAMP_TOTAL_LENGTH = RAMP_FLAT_LENGTH + RAMP_RUN
RAMP_FRONT_X = 0.14136
RAMP_WIDTH = 0.080
RAMP_THICKNESS = 0.003
RAMP_INNER_WIDTH = 0.071
RAMP_WALL_HEIGHT = 0.010
RAMP_FLOOR_Z = -0.027


def add_ramp_geometry(robot):
    base = robot.find('./link[@name="base_link"]')
    if base is None:
        raise ValueError('rover description has no base_link')

    center_x = RAMP_FRONT_X + RAMP_WIDTH / 2
    low_end_y = -RAMP_TOTAL_LENGTH / 2
    slope_start_y = low_end_y + RAMP_FLAT_LENGTH
    slope_length = RAMP_RUN / math.cos(RAMP_ANGLE)
    slope_y = slope_start_y + RAMP_RUN / 2
    slope_z = RAMP_FLOOR_Z + RAMP_RISE / 2
    sine, cosine = math.sin(RAMP_ANGLE), math.cos(RAMP_ANGLE)
    parts = [
        ('flat_floor', (center_x, low_end_y + (RAMP_FLAT_LENGTH + 0.006) / 2,
                        RAMP_FLOOR_Z - RAMP_THICKNESS / 2),
         (RAMP_WIDTH, RAMP_FLAT_LENGTH + 0.006, RAMP_THICKNESS), 0.0),
        ('slope_floor', (center_x, slope_y + sine * RAMP_THICKNESS / 2,
                         slope_z - cosine * RAMP_THICKNESS / 2),
         (RAMP_INNER_WIDTH, slope_length, RAMP_THICKNESS), RAMP_ANGLE),
        ('bottom_stop', (center_x, low_end_y + RAMP_THICKNESS / 2,
                         RAMP_FLOOR_Z + RAMP_WALL_HEIGHT / 2),
         (RAMP_INNER_WIDTH, RAMP_THICKNESS, RAMP_WALL_HEIGHT), 0.0),
    ]
    for side, side_x in (('front', RAMP_FRONT_X + RAMP_THICKNESS / 2),
                         ('rear', RAMP_FRONT_X + RAMP_WIDTH - RAMP_THICKNESS / 2)):
        parts.append((f'{side}_flat_wall',
                      (side_x, low_end_y + RAMP_FLAT_LENGTH / 2,
                       RAMP_FLOOR_Z + RAMP_WALL_HEIGHT / 2),
                      (RAMP_THICKNESS, RAMP_FLAT_LENGTH, RAMP_WALL_HEIGHT), 0.0))
        parts.append((f'{side}_slope_wall',
                      (side_x, slope_y - sine * RAMP_WALL_HEIGHT / 2,
                       slope_z + cosine * RAMP_WALL_HEIGHT / 2),
                      (RAMP_THICKNESS, slope_length, RAMP_WALL_HEIGHT), RAMP_ANGLE))

    for name, position, size, roll in parts:
        for kind in ('visual', 'collision'):
            element = ET.SubElement(base, kind, {'name': f'ramp_{name}_{kind}'})
            ET.SubElement(element, 'origin', {
                'xyz': ' '.join(f'{value:.9f}' for value in position),
                'rpy': f'{roll:.9f} 0 0',
            })
            geometry = ET.SubElement(element, 'geometry')
            ET.SubElement(geometry, 'box', {
                'size': ' '.join(f'{value:.9f}' for value in size),
            })
            if kind == 'visual':
                material = ET.SubElement(element, 'material', {'name': 'ramp_wood'})
                ET.SubElement(material, 'color', {'rgba': '0.70 0.53 0.32 1'})


def add_arm_support(robot):
    base = robot.find('./link[@name="base_link"]')
    pole_center_z = ARM_SUPPORT_POLE_BOTTOM_Z + ARM_SUPPORT_POLE_HEIGHT / 2
    plate_center_z = ARM_MOUNT_Z - ARM_SUPPORT_PLATE_THICKNESS / 2
    supports = [
        (f'pole_{x_index}_{y_index}', (x, y, pole_center_z),
         (0.014, 0.014, ARM_SUPPORT_POLE_HEIGHT))
        for x_index, x in enumerate((-0.12, -0.04))
        for y_index, y in enumerate((-0.04, 0.04))
    ]
    supports.append((
        'top_plate', (-0.08, 0, plate_center_z),
        (ARM_SUPPORT_PLATE_SIZE, ARM_SUPPORT_PLATE_SIZE, ARM_SUPPORT_PLATE_THICKNESS),
    ))

    for name, position, size in supports:
        for kind in ('visual', 'collision'):
            element = ET.SubElement(base, kind, {'name': f'arm_support_{name}_{kind}'})
            ET.SubElement(element, 'origin', {
                'xyz': ' '.join(f'{value:.3f}' for value in position),
                'rpy': '0 0 0',
            })
            geometry = ET.SubElement(element, 'geometry')
            ET.SubElement(geometry, 'box', {
                'size': ' '.join(f'{value:.3f}' for value in size),
            })
            if kind == 'visual':
                material = ET.SubElement(element, 'material', {'name': 'arm_support'})
                ET.SubElement(material, 'color', {'rgba': '0.35 0.35 0.35 1'})


def add_brush(robot):
    flange = robot.find(f'./link[@name="{ARM_PREFIX}joint6_flange"]')
    if flange is None:
        raise ValueError('arm description has no joint6 flange')

    handle_length = BRUSH_HANDLE_LENGTH
    brush_head_height = 0.03
    brush_head_width = 0.06
    brush_head_thickness = 0.015
    tilt = BRUSH_TILT
    rotation = f'{-tilt:.9f} 0 0'

    for kind in ('visual', 'collision'):
        handle = ET.SubElement(flange, kind, {'name': f'brush_handle_{kind}'})
        ET.SubElement(handle, 'origin', {
            'xyz': f'0 {handle_length / 2 * math.sin(tilt):.9f} '
                   f'{handle_length / 2 * math.cos(tilt):.9f}',
            'rpy': rotation,
        })
        geometry = ET.SubElement(handle, 'geometry')
        ET.SubElement(geometry, 'cylinder', {'radius': '0.003', 'length': str(handle_length)})
        if kind == 'visual':
            material = ET.SubElement(handle, 'material', {'name': 'brush_handle'})
            ET.SubElement(material, 'color', {'rgba': '0.7 0.48 0.24 1'})

        head = ET.SubElement(flange, kind, {'name': f'brush_head_{kind}'})
        ET.SubElement(head, 'origin', {
            'xyz': ' '.join(f'{value:.9f}' for value in BRUSH_HEAD_OFFSET),
            'rpy': rotation,
        })
        geometry = ET.SubElement(head, 'geometry')
        ET.SubElement(geometry, 'box', {
            'size': f'{brush_head_width:.3f} {brush_head_height:.3f} '
                    f'{brush_head_thickness:.3f}',
        })
        if kind == 'visual':
            material = ET.SubElement(head, 'material', {'name': 'brush_bristles'})
            ET.SubElement(material, 'color', {'rgba': '0.12 0.12 0.12 1'})


def configure_camera_mount(robot):
    camera = robot.find('./link[@name="camera_frame"]')
    joint = robot.find('./joint[@name="camera_joint"]/origin')
    if camera is None or joint is None:
        raise ValueError('rover description has no camera mount')
    joint.set('xyz', '0.05 0.20 0.06')
    joint.set('rpy', '0 0 -0.523599')
    visual = ET.SubElement(camera, 'visual')
    geometry = ET.SubElement(visual, 'geometry')
    ET.SubElement(geometry, 'box', {'size': '0.04 0.08 0.03'})
    material = ET.SubElement(visual, 'material', {'name': 'camera_housing'})
    ET.SubElement(material, 'color', {'rgba': '0.15 0.15 0.15 1'})


def add_simulation_inertial(link, mass):
    """Add a small positive inertial tensor when an arm link has none."""
    if link.find('inertial') is not None:
        return
    inertial = ET.SubElement(link, 'inertial')
    ET.SubElement(inertial, 'origin', {'xyz': '0 0 0', 'rpy': '0 0 0'})
    ET.SubElement(inertial, 'mass', {'value': str(mass)})
    ET.SubElement(inertial, 'inertia', {
        'ixx': '0.0001', 'ixy': '0', 'ixz': '0',
        'iyy': '0.0001', 'iyz': '0', 'izz': '0.0001',
    })


def replace_collision_mesh(link, link_name):
    """Use a primitive collision proxy while preserving the original visual."""
    for collision in link.findall('collision'):
        link.remove(collision)
    shape, dimensions, origin = LINK_COLLISION_PROXIES[link_name]
    collision = ET.SubElement(link, 'collision')
    ET.SubElement(collision, 'origin', {
        'xyz': origin, 'rpy': '0 0 0'})
    geometry = ET.SubElement(collision, 'geometry')
    ET.SubElement(geometry, shape, dimensions)


def replace_incompatible_visual_mesh(link, link_name):
    """Use a triangle-based 280 mesh when Ogre rejects polygon-only DAEs."""
    replacement = VISUAL_MESH_OVERRIDES.get(link_name)
    if replacement is None:
        return
    filename, xyz, rpy = replacement
    for visual in link.findall('./visual'):
        mesh = visual.find('./geometry/mesh')
        if mesh is None:
            continue
        mesh.set('filename', filename)
        origin = visual.find('origin')
        if origin is None:
            origin = ET.SubElement(visual, 'origin')
        origin.set('xyz', xyz)
        origin.set('rpy', rpy)


def replace_unsupported_rover_collisions(robot):
    """Use simple proxies for DAE/STL collisions unsupported by DART."""
    for link in robot.findall('link'):
        mesh_collisions = [
            collision for collision in link.findall('collision')
            if collision.find('./geometry/mesh') is not None]
        if not mesh_collisions:
            continue
        for collision in mesh_collisions:
            link.remove(collision)
        proxy = LEO_COLLISION_BOXES.get(link.get('name'))
        if proxy is not None:
            size, origin = proxy
            collision = ET.SubElement(link, 'collision')
            ET.SubElement(collision, 'origin', {
                'xyz': origin, 'rpy': '0 0 0'})
            geometry = ET.SubElement(collision, 'geometry')
            ET.SubElement(geometry, 'box', {'size': size})


def merge_mycobot_description(rover_description, arm_urdf_path, standalone=False):
    """Attach the repository's 280Pi model and Gazebo joint controllers."""
    rover = ET.fromstring(rover_description)
    if not standalone:
        rocker = rover.find('./joint[@name="rocker_R_joint"]')
        if rocker is not None:
            mimic = rocker.find('mimic')
            if mimic is not None:
                rocker.remove(mimic)
        replace_unsupported_rover_collisions(rover)
        add_ramp_geometry(rover)
        add_arm_support(rover)
        configure_camera_mount(rover)
    arm = ET.parse(arm_urdf_path).getroot()

    for link in arm.findall('link'):
        original_name = link.get('name')
        add_simulation_inertial(link, LINK_MASSES[original_name])
        if original_name == 'g_base':
            for element in link.findall('visual') + link.findall('collision'):
                link.remove(element)
        else:
            replace_collision_mesh(link, original_name)
        replace_incompatible_visual_mesh(link, original_name)
        link.set('name', ARM_PREFIX + original_name)
        rover.append(link)

    for joint in arm.findall('joint'):
        original_name = joint.get('name')
        if original_name in URDF_JOINT_NAMES.values():
            limit = joint.find('limit')
            if limit is not None and float(limit.get('velocity', '0')) <= 0:
                limit.set('velocity', SIMULATED_JOINT_VELOCITY)
        joint.set('name', ARM_PREFIX + original_name)
        for endpoint in ('parent', 'child'):
            link = joint.find(endpoint)
            link.set('link', ARM_PREFIX + link.get('link'))
        rover.append(joint)

    add_brush(rover)

    mount = ET.SubElement(rover, 'joint', {
        'name': 'mycobot_mount_joint', 'type': 'fixed'})
    ET.SubElement(mount, 'parent', {'link': 'base_link'})
    ET.SubElement(mount, 'child', {'link': ARM_PREFIX + 'g_base'})
    ET.SubElement(mount, 'origin', {
        'xyz': STANDALONE_ARM_MOUNT_ORIGIN if standalone else ARM_MOUNT_ORIGIN,
        'rpy': '0 0 0'})

    for urdf_joint in URDF_JOINT_NAMES.values():
        full_joint_name = ARM_PREFIX + urdf_joint
        gazebo = ET.SubElement(rover, 'gazebo')
        plugin = ET.SubElement(gazebo, 'plugin', {
            'filename': 'gz-sim-joint-position-controller-system',
            'name': 'gz::sim::systems::JointPositionController',
        })
        ET.SubElement(plugin, 'joint_name').text = full_joint_name
        ET.SubElement(plugin, 'topic').text = (
            f'/model/leo_rover/joint/{full_joint_name}/cmd_pos')
        ET.SubElement(plugin, 'p_gain').text = '20'
        ET.SubElement(plugin, 'i_gain').text = '10'
        ET.SubElement(plugin, 'd_gain').text = '0.05'
        ET.SubElement(plugin, 'cmd_max').text = '20'
        ET.SubElement(plugin, 'cmd_min').text = '-20'

    gazebo = ET.SubElement(rover, 'gazebo')
    plugin = ET.SubElement(gazebo, 'plugin', {
        'filename': 'gz-sim-joint-state-publisher-system',
        'name': 'gz::sim::systems::JointStatePublisher',
    })
    ET.SubElement(plugin, 'topic').text = '/arm/joint_states'
    for urdf_joint in URDF_JOINT_NAMES.values():
        ET.SubElement(plugin, 'joint_name').text = ARM_PREFIX + urdf_joint

    return ET.tostring(rover, encoding='unicode')
