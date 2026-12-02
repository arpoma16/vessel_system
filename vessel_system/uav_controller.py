#!/usr/bin/env python3
"""Local UAV controller for the Gazebo X500 quadrotor.

This module is configured specifically for the X500. It manages waypoint
flight and deck-assisted takeoff, and publishes velocity setpoints.

Gazebo's multicopter controller and motor systems handle stabilization
and actuator mixing.
"""

import math

import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.node import Node
from rclpy.parameter import Parameter

from .gps_waypoints import GpsHome, load_route, waypoint_config

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Float64
from std_srvs.srv import SetBool
from sensor_msgs.msg import NavSatFix
from muav_gcs_interfaces.srv import LoadMission


class X500WaypointManager(Node):

    def __init__(self, deck_demo=False):
        super().__init__('deck_takeoff' if deck_demo else 'x500_waypoint_manager')
        self.wait_for_deck = self.declare_parameter('wait_for_deck', deck_demo).value
        self.takeoff_only = self.declare_parameter('takeoff_only', deck_demo).value
        use_odometry = self.declare_parameter('use_odometry', self.wait_for_deck).value
        if self.wait_for_deck and not use_odometry:
            raise ValueError('Deck-assisted takeoff requires use_odometry=true')

        vehicle = self.declare_parameter('vehicle_name', 'x500').value
        route = self.declare_parameter('route_name', vehicle).value
        path = self.declare_parameter('waypoint_file', '').value
        coordinates = self.declare_parameter('waypoints_xy', Parameter.Type.DOUBLE_ARRAY).value
        # Home from the drone's own first GPS fix (no YAML origin). The route is
        # lat/lon until the home is known; waypoints stays None while pending.
        self.home = GpsHome()
        self.route = None
        self.waypoints = None
        # Per-waypoint height (m) of a mission loaded by the GCS; None = takeoff_altitude.
        self.altitudes = None
        # auto_start: fly the YAML / waypoints_xy mission at launch (as before).
        # Otherwise the drone hovers with no mission until the GCS loads and starts one.
        self.auto_start = self.declare_parameter('auto_start', True).value
        self.running = self.auto_start
        if self.takeoff_only or not self.auto_start:
            self.waypoints = []
        elif path or coordinates is None:
            self.route = load_route(path or waypoint_config('cadiz_bay'), route)
        else:
            if not coordinates or len(coordinates) % 2 or not all(map(math.isfinite, coordinates)):
                raise ValueError('waypoints_xy must contain finite ENU x/y pairs')
            self.waypoints = list(zip(coordinates[::2], coordinates[1::2]))
        self.return_to_takeoff = self.declare_parameter('return_to_takeoff', False).value

        # ------------------------------------------------------------
        # State
        # ------------------------------------------------------------
        self.position = None
        self.yaw = 0.0

        self.current_wp = 0

        self.takeoff_altitude = self.declare_parameter('takeoff_altitude', 10.0).value

        self.takeoff_delay = self.declare_parameter('takeoff_delay', 0.0).value
        self.takeoff_ready_at = None
        self.takeoff_bow_radius = self.declare_parameter('takeoff_bow_radius', 0.0).value
        self.vessel_bow_offset = self.declare_parameter('vessel_bow_offset', 0.0).value
        self.takeoff_vessel_radius = self.declare_parameter('takeoff_vessel_radius', 0.0).value
        self.column_orbit_radius = self.declare_parameter('column_orbit_radius', 0.0).value
        self.takeoff_xy = None
        self.takeoff_released = max(self.takeoff_bow_radius, self.takeoff_vessel_radius) <= 0.0
        if self.wait_for_deck:
            self.deck_pose = None
            self.drone_odometry = None
            self.deck_settled_since = None
            self.deck_released = False
            self.deck_offset_x = self.declare_parameter('deck_offset_x', -2.5).value
            self.deck_offset_y = self.declare_parameter('deck_offset_y', 0.0).value
            self.deck_climb = self.declare_parameter('deck_climb', 5.0).value
            self.deck_height_min = self.declare_parameter('deck_height_min', 0.8).value
            self.deck_height_max = self.declare_parameter('deck_height_max', 1.4).value
            self.deck_settle_time = self.declare_parameter('deck_settle_time', 0.5).value
        if self.wait_for_deck or not self.takeoff_released:
            vessel_topic = self.declare_parameter('vessel_odom_topic', '/tug_boat/odometry').value
            self.create_subscription(
                Odometry, vessel_topic, self.vessel_odom_callback,
                qos_profile_sensor_data if self.wait_for_deck else 10,
            )
        self.takeoff_done = False
        self.finished = False

        # Tolerances
        self.position_tolerance = self.declare_parameter('position_tolerance', 3.0).value
        self.altitude_tolerance = 0.15 if self.takeoff_only else 0.5

        # Velocity limits
        self.max_horizontal_velocity = self.declare_parameter(
            'max_horizontal_velocity', 3.0).value
        self.max_vertical_velocity = 1.0    # m/s

        # Proportional gain
        self.kp_xy = 0.5
        self.kp_z = 0.8 if self.takeoff_only else 0.5

        # ------------------------------------------------------------
        # ROS interfaces
        # ------------------------------------------------------------
        self.cmd_pub = self.create_publisher(
            Twist,
            f'/{vehicle}/cmd_vel',
            10
        )

        self.enable_pub = self.create_publisher(
            Bool,
            f'/{vehicle}/enable',
            10
        )

        # Compass heading for the GCS: degrees, 0 = north, 90 = east, [-180, 180].
        self.heading_pub = self.create_publisher(Float64, f'/{vehicle}/heading', 10)
        # Mission interface for the GCS (muav_gcs_interfaces + std_srvs).
        self.create_service(
            LoadMission, f'/{vehicle}/offboard/mission_load', self.load_mission_callback)
        self.create_service(
            SetBool, f'/{vehicle}/offboard/mission/start_stop', self.start_stop_callback)

        # Both are subscribed: each one feeds the home. use_odometry only picks
        # which one drives self.position (declared once, above).
        self.use_odometry = use_odometry
        self.odom_sub = self.create_subscription(
            Odometry, f'/{vehicle}/odometry', self.odom_callback,
            qos_profile_sensor_data if self.wait_for_deck else 10,
        )
        self.position_sub = self.create_subscription(
            NavSatFix, f'/{vehicle}/gps/fix', self.gps_callback, 10)

        # 10 Hz control loop
        self.timer = self.create_timer(
            0.1,
            self.control_loop
        )

        self.get_logger().info('X500 waypoint manager started')

        if self.waypoints is not None:
            self.log_waypoints()

    def log_waypoints(self):
        if self.column_orbit_radius <= 0.0:
            for i, (x, y) in enumerate(self.waypoints):
                self.get_logger().info(f'WP{i}: E={x:.1f} m N={y:.1f} m')

    def resolve_route(self):
        # The route is lat/lon; it becomes local metres once the home is known.
        if self.route is None or not self.home.ready:
            return
        self.waypoints = [self.home.to_local(lat, lon) for lat, lon in self.route]
        self.route = None
        self.get_logger().info(
            f'Home GPS {self.home.home[0]:.6f}, {self.home.home[1]:.6f}')
        self.log_waypoints()

    # ------------------------------------------------------------
    # GPS -> local ENU (world frame, same as odometry)
    # ------------------------------------------------------------
    def gps_callback(self, msg):

        if all(map(math.isfinite, (msg.latitude, msg.longitude, msg.altitude))):
            self.home.on_fix(msg.latitude, msg.longitude)
            if not self.use_odometry and self.home.ready:
                self.position = (*self.home.to_local(msg.latitude, msg.longitude), msg.altitude)
            self.resolve_route()

    def odom_callback(self, msg):
        position = msg.pose.pose.position
        if all(map(math.isfinite, (position.x, position.y, position.z))):
            self.home.on_odom(position.x, position.y)
            # The yaw is needed in both modes: velocities go out in the vehicle heading
            # frame, and the GCS gets the heading.
            self.yaw = self.yaw_from_quaternion(msg.pose.pose.orientation)
            heading = 90.0 - math.degrees(self.yaw)
            self.heading_pub.publish(Float64(data=(heading + 180.0) % 360.0 - 180.0))
            if self.use_odometry:
                self.position = (position.x, position.y, position.z)
            if self.wait_for_deck:
                self.drone_odometry = msg
            self.resolve_route()

    # ------------------------------------------------------------
    # Mission interface (GCS)
    # ------------------------------------------------------------
    def mission_done(self):
        return self.waypoints is not None and self.current_wp >= len(self.waypoints)

    def altitude_for(self, index):
        if self.altitudes is not None and index < len(self.altitudes):
            return self.altitudes[index]
        return self.takeoff_altitude

    def load_mission_callback(self, request, response):
        response.success = False
        if self.running and not self.mission_done():
            self.get_logger().error('Mission rejected: stop the running mission first')
            return response
        if not self.home.ready:
            self.get_logger().error('Mission rejected: GPS home not captured yet')
            return response
        # LoadMission.srv declares `Mission request`: the waypoints are in request.request.
        # NavSatFix altitude of a drone: height in metres above the world origin.
        points = [(wp.latitude, wp.longitude, wp.altitude) for wp in request.request.waypoint]
        if not points or not all(
                math.isfinite(lat) and math.isfinite(lon) and math.isfinite(alt)
                and -90.0 < lat < 90.0 and -180.0 <= lon <= 180.0 and alt >= 1.0
                for lat, lon, alt in points):
            self.get_logger().error(
                'Mission rejected: empty or invalid waypoints (altitude must be >= 1 m)')
            return response
        # Yaw, speed and the other LoadMission fields are ignored for now.
        self.route = None
        self.waypoints = [self.home.to_local(lat, lon) for lat, lon, _ in points]
        self.altitudes = [alt for _, _, alt in points]
        self.current_wp = 0
        self.finished = False
        self.running = False  # loaded but stopped until Start
        self.get_logger().info(f'Mission loaded: {len(self.waypoints)} waypoints (stopped)')
        response.success = True
        return response

    def start_stop_callback(self, request, response):
        response.success = False
        if request.data:
            if self.route is not None or not self.waypoints or self.mission_done():
                self.get_logger().error('Start rejected: no mission loaded or it already finished')
                return response
            self.running = True
            self.get_logger().info('Mission started')
        else:
            self.running = False  # the control loop hovers in place
            self.get_logger().info('Mission stopped')
        response.success = True
        return response

    @staticmethod
    def yaw_from_quaternion(q):
        return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))

    def vessel_odom_callback(self, msg):
        if self.wait_for_deck:
            self.deck_pose = msg
        if self.takeoff_released:
            return
        pose = msg.pose.pose
        if self.takeoff_vessel_radius > 0.0:
            radius = math.hypot(pose.position.x, pose.position.y)
            if radius <= self.takeoff_vessel_radius:
                self.takeoff_released = True
                self.get_logger().info(f'Takeoff released: vessel at {radius:.2f} m from the tower axis')
            return
        yaw = self.yaw_from_quaternion(pose.orientation)
        bow_x = pose.position.x + self.vessel_bow_offset * math.cos(yaw)
        bow_y = pose.position.y + self.vessel_bow_offset * math.sin(yaw)
        radius = math.hypot(bow_x, bow_y)
        if radius <= self.takeoff_bow_radius:
            self.takeoff_released = True
            self.get_logger().info(f'Takeoff released: vessel bow {radius:.2f} m from world origin')

    def deck_is_ready(self):
        if self.deck_pose is None or self.drone_odometry is None:
            return False
        if not (self.cmd_pub.get_subscription_count() and self.enable_pub.get_subscription_count()):
            return False

        vessel = self.deck_pose
        drone = self.drone_odometry
        hull = vessel.pose.pose.position
        position = drone.pose.pose.position
        yaw = self.yaw_from_quaternion(vessel.pose.pose.orientation)
        dx, dy = position.x - hull.x, position.y - hull.y
        forward = math.cos(yaw) * dx + math.sin(yaw) * dy
        lateral = -math.sin(yaw) * dx + math.cos(yaw) * dy
        relative_speed_z = drone.twist.twist.linear.z - vessel.twist.twist.linear.z
        on_deck = (
            abs(forward - self.deck_offset_x) < 1.0
            and abs(lateral - self.deck_offset_y) < 1.0
            and self.deck_height_min < position.z - hull.z < self.deck_height_max
            and abs(relative_speed_z) < 0.15
        )
        if not on_deck:
            self.deck_settled_since = None
            return False

        stamp = drone.header.stamp
        now = stamp.sec + stamp.nanosec * 1e-9
        if self.deck_settled_since is None or now < self.deck_settled_since:
            self.deck_settled_since = now
            return False
        if now - self.deck_settled_since < self.deck_settle_time:
            return False

        self.takeoff_altitude = position.z + self.deck_climb
        self.get_logger().info(f'X500 on deck. Climbing {self.deck_climb:.1f} m.')
        return True

    # ------------------------------------------------------------
    # Publish enable
    # ------------------------------------------------------------
    def enable_drone(self):

        msg = Bool()
        msg.data = True

        self.enable_pub.publish(msg)

    # ------------------------------------------------------------
    # Publish velocity
    # ------------------------------------------------------------
    def publish_velocity(self, vx, vy, vz):

        msg = Twist()

        # Gazebo accepts horizontal velocity in the vehicle heading frame.
        cos_yaw, sin_yaw = math.cos(self.yaw), math.sin(self.yaw)
        msg.linear.x = cos_yaw * vx + sin_yaw * vy
        msg.linear.y = -sin_yaw * vx + cos_yaw * vy
        msg.linear.z = vz

        msg.angular.x = 0.0
        msg.angular.y = 0.0
        msg.angular.z = 0.0

        self.cmd_pub.publish(msg)

    # ------------------------------------------------------------
    # Clamp
    # ------------------------------------------------------------
    def clamp(self, value, minimum, maximum):

        return max(minimum, min(maximum, value))

    # ------------------------------------------------------------
    # Control loop
    # ------------------------------------------------------------
    def control_loop(self):

        if self.position is None or self.waypoints is None:
            self.get_logger().info(
                'Waiting for position and GPS home...',
                throttle_duration_sec=2.0
            )
            return

        if not self.running:
            # No running mission: stay enabled and hover in place.
            self.enable_drone()
            self.publish_velocity(0.0, 0.0, 0.0)
            return

        if self.takeoff_ready_at is None:
            self.takeoff_ready_at = self.get_clock().now().nanoseconds + int(
                self.takeoff_delay * 1e9
            )
        if self.get_clock().now().nanoseconds < self.takeoff_ready_at:
            return

        if not self.takeoff_released:
            return
        if self.wait_for_deck and not self.deck_released:
            if not self.deck_is_ready():
                return
            self.deck_released = True

        self.enable_drone()
        x, y, z = self.position

        # --------------------------------------------------------
        # TAKEOFF
        # --------------------------------------------------------
        if not self.takeoff_done or self.takeoff_only:
            if self.return_to_takeoff and self.takeoff_xy is None:
                self.takeoff_xy = (x, y)
            elif self.column_orbit_radius > 0.0 and self.takeoff_xy is None:
                self.takeoff_xy = (x, y)
                angle = math.atan2(y, x)
                self.waypoints = [
                    (
                        self.column_orbit_radius * math.cos(angle + math.tau * step / 16),
                        self.column_orbit_radius * math.sin(angle + math.tau * step / 16),
                    )
                    for step in range(17)
                ] + [self.takeoff_xy]
                self.get_logger().info(f'Column orbit planned from takeoff point ({x:.2f}, {y:.2f})')

            error_z = self.altitude_for(self.current_wp) - z

            if not self.takeoff_done and abs(error_z) < self.altitude_tolerance:

                self.takeoff_done = True

                self.get_logger().info(f'Takeoff complete: altitude={z:.2f} m')
                if not self.takeoff_only:
                    self.publish_velocity(0.0, 0.0, 0.0)
                    return

            vz = self.kp_z * error_z

            vz = self.clamp(
                vz,
                -self.max_vertical_velocity,
                self.max_vertical_velocity
            )

            self.publish_velocity(
                0.0,
                0.0,
                vz
            )

            self.get_logger().info(
                f'Takeoff: altitude={z:.2f} '
                f'target={self.altitude_for(self.current_wp):.2f}',
                throttle_duration_sec=1.0
            )

            return

        # --------------------------------------------------------
        # ALL WAYPOINTS COMPLETED
        # --------------------------------------------------------
        if self.current_wp >= len(self.waypoints):
            if self.takeoff_xy is not None:
                home_x, home_y = self.takeoff_xy
                self.publish_velocity(
                    self.clamp(self.kp_xy * (home_x - x), -1.0, 1.0),
                    self.clamp(self.kp_xy * (home_y - y), -1.0, 1.0),
                    self.clamp(self.kp_z * (self.takeoff_altitude - z), -1.0, 1.0),
                )
                if not self.finished:
                    self.finished = True
                    self.get_logger().info('Route complete. Hovering above the takeoff point.')
                return

            if not self.finished:

                self.finished = True

                self.publish_velocity(
                    0.0,
                    0.0,
                    0.0
                )

                self.get_logger().info(
                    'All waypoints completed.'
                )

            return

        # --------------------------------------------------------
        # CURRENT WAYPOINT
        # --------------------------------------------------------
        target_x, target_y = self.waypoints[self.current_wp]

        error_x = target_x - x
        error_y = target_y - y

        distance = math.sqrt(
            error_x ** 2 +
            error_y ** 2
        )

        # --------------------------------------------------------
        # Waypoint reached
        # --------------------------------------------------------
        if distance < self.position_tolerance:
            if self.takeoff_xy is None:
                self.publish_velocity(0.0, 0.0, 0.0)

            self.get_logger().info(
                f'WP{self.current_wp} reached '
                f'(distance={distance:.2f} m)'
            )

            self.current_wp += 1

            return

        # --------------------------------------------------------
        # Proportional velocity controller
        # --------------------------------------------------------
        vx = self.kp_xy * error_x
        vy = self.kp_xy * error_y

        # Limit horizontal speed
        speed = math.sqrt(
            vx ** 2 +
            vy ** 2
        )

        if speed > self.max_horizontal_velocity:

            scale = (
                self.max_horizontal_velocity /
                speed
            )

            vx *= scale
            vy *= scale

        # Maintain altitude
        vz = self.kp_z * (
            self.altitude_for(self.current_wp) - z
        )

        vz = self.clamp(
            vz,
            -self.max_vertical_velocity,
            self.max_vertical_velocity
        )

        self.publish_velocity(
            vx,
            vy,
            vz
        )

        self.get_logger().info(
            f'WP{self.current_wp}: '
            f'pos=({x:.1f}, {y:.1f}, {z:.1f}) '
            f'error=({error_x:.1f}, {error_y:.1f}) '
            f'd={distance:.1f} m',
            throttle_duration_sec=1.0
        )


def main(args=None, *, deck_demo=False):

    rclpy.init(args=args)

    node = X500WaypointManager(deck_demo)

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        if rclpy.ok():
            node.publish_velocity(0.0, 0.0, 0.0)
        node.destroy_node()
        rclpy.try_shutdown()


def main_deck(args=None):
    main(args, deck_demo=True)


if __name__ == '__main__':
    main()
