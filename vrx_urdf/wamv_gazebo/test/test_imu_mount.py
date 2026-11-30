"""The WAM-V IMU must be rigid while retaining its scoped Gazebo sensor name."""
import subprocess
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from pathlib import Path


def test_imu_mount(tmp_path):
    share = Path(get_package_share_directory('wamv_gazebo'))
    urdf = tmp_path / 'wamv.urdf'
    urdf.write_bytes(subprocess.check_output([
        'xacro', str(share / 'urdf/wamv_gazebo.urdf.xacro'),
        'namespace:=test_boat', 'imu_enabled:=true',
    ]))
    model = ET.fromstring(subprocess.check_output(['gz', 'sdf', '-p', str(urdf)])).find('model')
    joint = model.find("joint[@name='test_boat/imu_wamv_joint']")
    assert joint is not None
    assert joint.get('type') == 'fixed'
    assert joint.findtext('parent') == 'test_boat/base_link'
    assert joint.findtext('child') == 'test_boat/imu_wamv_link'
    sensor = model.find("link[@name='test_boat/imu_wamv_link']/sensor[@name='imu_wamv_sensor']")
    assert sensor is not None and sensor.get('type') == 'imu'
