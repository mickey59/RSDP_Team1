import importlib.util
from pathlib import Path

from launch import LaunchContext
from launch.actions import IncludeLaunchDescription
import pytest
import yaml


PACKAGE_DIR = Path(__file__).resolve().parents[1]
LAUNCH_PATH = PACKAGE_DIR / 'launch' / 'leo_slam.launch.py'
SPEC = importlib.util.spec_from_file_location('leo_slam_launch', LAUNCH_PATH)
leo_slam_launch = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(leo_slam_launch)
MONO_SPEC = importlib.util.spec_from_file_location(
    'leo_mono_slam_launch', PACKAGE_DIR / 'launch' / 'leo_mono_slam.launch.py')
leo_mono_slam_launch = importlib.util.module_from_spec(MONO_SPEC)
MONO_SPEC.loader.exec_module(leo_mono_slam_launch)


def transform_context():
    context = LaunchContext()
    context.launch_configurations.update({
        'publish_camera_tf': 'false',
        'publish_imu_tf': 'false',
    })
    return context


def test_sensor_transforms_are_disabled_by_default():
    assert leo_slam_launch.sensor_transforms(transform_context()) == []


@pytest.mark.parametrize('bad_value', ['', 'nan', 'inf', 'invalid'])
def test_sensor_transform_requires_finite_measurements(bad_value):
    context = transform_context()
    context.launch_configurations.update({
        'publish_camera_tf': 'true',
        'camera_frame': 'camera_link',
        **{'camera_' + component: '0' for component in
           ('x', 'y', 'z', 'roll', 'pitch', 'yaw')},
    })
    context.launch_configurations['camera_x'] = bad_value
    with pytest.raises(RuntimeError, match='camera_x'):
        leo_slam_launch.sensor_transforms(context)


def test_sensor_transform_accepts_measured_values():
    context = transform_context()
    context.launch_configurations.update({
        'publish_imu_tf': 'true',
        'imu_frame': 'imu_link',
        **{'imu_' + component: '0' for component in
           ('x', 'y', 'z', 'roll', 'pitch', 'yaw')},
    })
    assert len(leo_slam_launch.sensor_transforms(context)) == 1


def test_ekf_sensor_configuration():
    with (PACKAGE_DIR / 'config' / 'ekf.yaml').open() as config_file:
        parameters = yaml.safe_load(config_file)['ekf_filter_node']['ros__parameters']
    assert parameters['odom0'] == '/odom'
    assert parameters['imu0'] == '/imu/data'
    assert len(parameters['odom0_config']) == len(parameters['imu0_config']) == 15
    assert parameters['odom0_config'][6]
    assert parameters['imu0_config'][11]


def test_monocular_launch_uses_motion_triangulation(monkeypatch):
    monkeypatch.setattr(leo_mono_slam_launch, 'get_package_share_directory',
                        lambda package: str(PACKAGE_DIR))
    description = leo_mono_slam_launch.generate_launch_description()
    included = next(entity for entity in description.entities
                    if isinstance(entity, IncludeLaunchDescription))
    arguments = dict(included.launch_arguments)
    assert arguments['depth'] == 'false'
    assert '--Mem/StereoFromMotion true' in arguments['rtabmap_args']
    assert '--Mem/DepthAsMask false' in arguments['rtabmap_args']
    assert '--RGBD/CreateOccupancyGrid false' in arguments['rtabmap_args']
    assert '--Rtabmap/ImagesAlreadyRectified false' in arguments['rtabmap_args']
