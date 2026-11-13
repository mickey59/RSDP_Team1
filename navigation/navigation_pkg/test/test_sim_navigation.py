from pathlib import Path
import threading
from types import SimpleNamespace
import xml.etree.ElementTree as ET

import pytest
import yaml

from navigation_pkg.sim_navigation import (
    GOAL_CLEARANCE, SimulationMap, is_clear, random_goal, read_arena_bounds, read_obstacles,
)


WORLD = Path(__file__).resolve().parents[1] / 'worlds' / 'navigation_test.sdf'


def test_obstacle_map_matches_simulation_world():
    obstacles = read_obstacles(WORLD)
    assert len(obstacles) == 7
    assert is_clear(0.0, 0.0, obstacles, 0.4)
    assert not is_clear(-1.2, 0.9, obstacles)
    assert not is_clear(0.0, 0.95, obstacles)
    assert not is_clear(1.2, -0.9, obstacles)
    assert not is_clear(2.525, 0.0, obstacles)
    assert not is_clear(0.0, 0.85, obstacles, 0.1)


def test_random_goals_stay_inside_smaller_arena():
    obstacles = read_obstacles(WORLD)
    left, right, bottom, top = bounds = read_arena_bounds(WORLD)
    assert right - left == pytest.approx(5.0)
    assert top - bottom == pytest.approx(3.0)
    for _attempt in range(100):
        goal = random_goal(obstacles, bounds, (0.0, 0.0))
        assert goal is not None
        x, y = goal
        assert left + GOAL_CLEARANCE <= x <= right - GOAL_CLEARANCE
        assert bottom + GOAL_CLEARANCE <= y <= top - GOAL_CLEARANCE
        assert is_clear(x, y, obstacles, GOAL_CLEARANCE)


def test_internal_wall_dimensions():
    root = ET.parse(WORLD).getroot()
    for model in root.findall('./world/model'):
        if model.get('name', '').startswith('obstacle_'):
            size = [float(value) for value in
                    model.findtext('./link/collision/geometry/box/size').split()]
            assert sorted(size[:2]) == pytest.approx([0.05, 0.75])


def test_all_walls_are_40cm_tall_and_rest_on_ground():
    root = ET.parse(WORLD).getroot()
    walls = [model for model in root.findall('./world/model')
             if model.get('name', '').startswith(('wall_', 'obstacle_'))]
    assert len(walls) == 7
    for wall in walls:
        pose = [float(value) for value in wall.findtext('pose').split()]
        for geometry in ('collision', 'visual'):
            size = [float(value) for value in
                    wall.findtext(f'./link/{geometry}/geometry/box/size').split()]
            assert size[2] == pytest.approx(0.4)
            assert pose[2] == pytest.approx(size[2] / 2)


def test_rotated_obstacles_are_rejected(tmp_path):
    world = tmp_path / 'world.sdf'
    world.write_text(
        '<sdf><world><model><pose>0 0 0 0 0 1</pose><link><collision>'
        '<geometry><box><size>1 1 1</size></box></geometry>'
        '</collision></link></model></world></sdf>'
    )
    with pytest.raises(ValueError, match='Rotated'):
        read_obstacles(world)


def test_localization_requires_fresh_ground_truth_and_odometry(monkeypatch):
    monkeypatch.setattr('navigation_pkg.sim_navigation.time.monotonic', lambda: 10.0)
    state = SimpleNamespace(pose_lock=threading.Lock(),
                            gazebo_pose=(0.0, 0.0, 0.0, 9.5),
                            odom=(0.0, 0.0, 0.0, 9.5))
    assert SimulationMap.localization_is_fresh(state)
    state.gazebo_pose = (0.0, 0.0, 0.0, 8.0)
    assert not SimulationMap.localization_is_fresh(state)
    state.gazebo_pose = (0.0, 0.0, 0.0, 9.5)
    state.odom = None
    assert not SimulationMap.localization_is_fresh(state)


def test_front_depth_camera_feeds_both_costmaps():
    package_dir = WORLD.parents[1]
    robot = ET.parse(package_dir / 'robot_description' / 'leo_rgbd.urdf.xacro').getroot()
    sensor = robot.find('./gazebo[@reference="camera_frame"]/sensor[@name="front_depth"]')
    assert sensor is not None
    assert sensor.get('type') == 'depth_camera'
    assert sensor.findtext('topic') == '/camera/depth/image_raw'
    assert sensor.findtext('gz_frame_id') == 'camera_optical_frame'
    with (package_dir / 'config' / 'sim_nav2.yaml').open() as config_file:
        config = yaml.safe_load(config_file)
    for costmap in ('global_costmap', 'local_costmap'):
        params = config[costmap][costmap]['ros__parameters']
        assert 'obstacle_layer' in params['plugins']
        source = params['obstacle_layer']['front_depth']
        assert source['topic'] == '/camera/depth/points'
        assert source['data_type'] == 'PointCloud2'
        assert source['marking'] and source['clearing']
        assert source['expected_update_rate'] > 0