import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import NavSatFix
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Point
import math

from .gps_waypoints import gps_to_enu, load_waypoints, waypoint_config
from .surface_models import declare_model, model_namespace

class WaypointManager(Node):
    def __init__(self):
        super().__init__('waypoint_manager_node')
        model, profile = declare_model(self)
        namespace = model_namespace(model)
        self.use_gps = self.declare_parameter('use_gps', profile['use_gps']).value
        
        path = self.declare_parameter('waypoint_file', '').value
        coordinates = self.declare_parameter('waypoints_xy', Parameter.Type.DOUBLE_ARRAY).value
        self.origin = (36.509513, -6.263074)
        if path or coordinates is None:
            world = 'viana_port' if namespace == 'nautilus' else 'cadiz_bay'
            self.origin, self.waypoints = load_waypoints(path or waypoint_config(world), namespace)
        else:
            if not coordinates or len(coordinates) % 2 or not all(map(math.isfinite, coordinates)):
                raise ValueError('waypoints_xy must contain finite x/y pairs')
            self.waypoints = list(zip(coordinates[::2], coordinates[1::2]))

        self.current_wp_index = 0
        self.r_acceptance = self.declare_parameter(
            'acceptance_radius', 15.0 if self.use_gps else 0.35).value
        self.max_arrival_speed = self.declare_parameter('max_arrival_speed', 0.08).value
        self.speed = 0.0
        
        # Posizione attuale
        self.current_x = 0.0
        self.current_y = 0.0
        self.position_received = False
        
        # TOPIC AGGIORNATI
        if self.use_gps:
            topic = self.declare_parameter('gps_topic', f'/{namespace}/gps/fix').value
            self.position_sub = self.create_subscription(NavSatFix, topic, self.gps_callback, 10)
        else:
            topic = self.declare_parameter('odom_topic', f'/{namespace}/odometry').value
            self.position_sub = self.create_subscription(Odometry, topic, self.odom_callback, 10)
        self.target_pub = self.create_publisher(Point, f'/{namespace}/target_waypoint', 10)
        
        self.timer = self.create_timer(0.1, self.check_waypoint_loop)

    def gps_callback(self, msg):
        if not all(map(math.isfinite, (msg.latitude, msg.longitude))):
            return
        # Converti la posizione GPS attuale nei metri locali (così non abbiamo drift!)
        self.current_x, self.current_y = gps_to_enu(msg.latitude, msg.longitude, self.origin)
        self.position_received = True

    def odom_callback(self, msg):
        position = msg.pose.pose.position
        velocity = msg.twist.twist.linear
        self.current_x, self.current_y = position.x, position.y
        self.speed = math.hypot(velocity.x, velocity.y)
        self.position_received = True

    def check_waypoint_loop(self):
        if not self.position_received or self.current_wp_index >= len(self.waypoints):
            return
            
        wp_x, wp_y = self.waypoints[self.current_wp_index]
        
        distanza = math.sqrt((wp_x - self.current_x)**2 + (wp_y - self.current_y)**2)
        
        if distanza <= self.r_acceptance and (self.use_gps or self.speed <= self.max_arrival_speed):
            self.get_logger().info(f'Waypoint {self.current_wp_index} raggiunto!')
            self.current_wp_index += 1
            if self.current_wp_index == len(self.waypoints):
                self.get_logger().info('Missione waypoint completata.')
                return
            wp_x, wp_y = self.waypoints[self.current_wp_index]
        
        target_msg = Point()
        target_msg.x = float(wp_x)
        target_msg.y = float(wp_y)
        self.target_pub.publish(target_msg)

def main(args=None):
    rclpy.init(args=args)
    node = WaypointManager()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
