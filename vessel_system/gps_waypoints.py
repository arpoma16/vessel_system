"""Read geographic mission waypoints and project them into local WGS84 ENU."""

import math
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import yaml


def waypoint_config(world):
    share = Path(get_package_share_directory('vessel_system'))
    return str(share / 'config' / 'waypoints' / f'{world}.yaml')


def local_scales(latitude):
    phi = math.radians(latitude)
    eccentricity_squared = 6.69437999014e-3
    denominator = math.sqrt(1 - eccentricity_squared * math.sin(phi)**2)
    east = 6378137.0 * math.cos(phi) / denominator
    north = 6378137.0 * (1 - eccentricity_squared) / denominator**3
    return math.radians(east), math.radians(north)


def gps_to_enu(latitude, longitude, origin):
    east, north = local_scales(origin[0])
    delta_longitude = (longitude - origin[1] + 180.0) % 360.0 - 180.0
    return delta_longitude * east, (latitude - origin[0]) * north


class GpsHome:
    """Per-robot geodetic home taken from the robot's own first GPS fix.

    Odometry is in the Gazebo world frame, so the home pairs the first fix with
    the odometry position at that moment. After that, any latitude/longitude
    (a route waypoint or a later fix) maps to the same world frame as odometry,
    with no origin coming from a YAML file.
    """

    def __init__(self):
        self.home = None
        self.local = None
        self._fix = None
        self._odom = None

    @property
    def ready(self):
        return self.home is not None

    def on_fix(self, latitude, longitude):
        if self.home is None and math.isfinite(latitude) and math.isfinite(longitude):
            self._fix = (latitude, longitude)
            self._capture()

    def on_odom(self, x, y):
        if self.home is None and math.isfinite(x) and math.isfinite(y):
            self._odom = (x, y)
            self._capture()

    def _capture(self):
        if self._fix is not None and self._odom is not None:
            self.home, self.local = self._fix, self._odom

    def to_local(self, latitude, longitude):
        east, north = gps_to_enu(latitude, longitude, self.home)
        return self.local[0] + east, self.local[1] + north


def _coordinate(value, name):
    if (isinstance(value, bool) or not isinstance(value, (int, float))
            or not math.isfinite(value)):
        raise ValueError(f'{name} must be a finite number')
    return float(value)


def _position(mapping):
    latitude = _coordinate(mapping['latitude'], 'latitude')
    longitude = _coordinate(mapping['longitude'], 'longitude')
    if not -90.0 < latitude < 90.0 or not -180.0 <= longitude <= 180.0:
        raise ValueError('latitude or longitude is out of range for local ENU')
    return latitude, longitude


def load_route(path, namespace, *, with_depth=False):
    """Return the selected route as raw (latitude, longitude[, depth]) tuples.

    The YAML ``origin`` is ignored: each robot takes its home from its own GPS.
    """
    try:
        with open(path, encoding='utf-8') as stream:
            mission = yaml.safe_load(stream)
        route = mission['routes'][namespace]
        if not isinstance(route, list) or not route:
            raise ValueError('route must contain at least one waypoint')
        points = []
        for waypoint in route:
            point = _position(waypoint)
            if with_depth:
                depth = _coordinate(waypoint['depth'], 'depth')
                if depth < 0:
                    raise ValueError('depth is positive down and must be nonnegative')
                point = (*point, depth)
            points.append(point)
        return points
    except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError) as exc:
        raise ValueError(f'Cannot load route {namespace!r} from {path}: {exc}') from exc


def load_waypoints(path, namespace, *, with_depth=False):
    """Return the common world origin and the selected route in local metres."""
    try:
        with open(path, encoding='utf-8') as stream:
            mission = yaml.safe_load(stream)
        origin = _position(mission['origin'])
        route = mission['routes'][namespace]
        if not isinstance(route, list) or not route:
            raise ValueError('route must contain at least one waypoint')
        points = []
        for waypoint in route:
            xy = gps_to_enu(*_position(waypoint), origin)
            if with_depth:
                depth = _coordinate(waypoint['depth'], 'depth')
                if depth < 0:
                    raise ValueError('depth is positive down and must be nonnegative')
                xy = (*xy, depth)
            points.append(xy)
        return origin, points
    except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError) as exc:
        raise ValueError(f'Cannot load route {namespace!r} from {path}: {exc}') from exc
