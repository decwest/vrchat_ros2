"""Read the RGB-D subset shared with Gazebo from an expanded URDF."""
import math
from typing import NamedTuple
import xml.etree.ElementTree as ET


def scan_height(value, camera):
    """Parse optional min,max in metres relative to base_footprint."""
    if not value:
        return None
    if not camera:
        raise ValueError("Depth scan height requires an RGB-D camera")
    try:
        bounds = tuple(map(float, value.split(",")))
    except ValueError as exc:
        raise ValueError("Expected depth_scan_height=min,max in metres") from exc
    if len(bounds) != 2 or not all(map(math.isfinite, bounds)) or bounds[0] >= bounds[1]:
        raise ValueError("Expected finite depth_scan_height=min,max with min < max")
    return bounds


class Camera(NamedTuple):
    mount: str
    width: int
    height: int
    hfov: float
    near: float
    far: float


def camera_from_urdf(xml):
    root = ET.fromstring(xml)
    if root.tag != 'robot' or any('xacro' in node.tag for node in root.iter()):
        raise ValueError("Expand the Xacro to URDF first")
    sensors = [(g.get('reference'), s) for g in root.findall('gazebo')
               for s in g.findall("sensor[@type='rgbd_camera']")]
    if len(sensors) != 1 or sensors[0][1].find('pose') is not None:
        raise ValueError("Expected one rgbd_camera mounted via a fixed joint")
    mount, sensor = sensors[0]
    if not mount or mount not in {link.get('name') for link in root.findall('link')}:
        raise ValueError("Unknown RGB-D reference link")
    camera = Camera(mount, int(sensor.findtext('camera/image/width', '0')),
                    int(sensor.findtext('camera/image/height', '0')),
                    float(sensor.findtext('camera/horizontal_fov', 'nan')),
                    float(sensor.findtext('camera/clip/near', 'nan')),
                    float(sensor.findtext('camera/clip/far', 'nan')))
    if (camera.width, camera.height) not in ((80, 60), (160, 120)):
        raise ValueError("Supported RGB-D sizes: 80x60 or 160x120")
    if not 0 < camera.hfov < math.pi or not .05 <= camera.near < camera.far <= 8:
        raise ValueError("Expected 0 < horizontal_fov < pi and 0.05 <= near < far <= 8 m")
    return camera
