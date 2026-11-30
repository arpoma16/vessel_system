import rclpy
from rclpy.node import Node
from actuator_msgs.msg import Actuators


class TestDriver(Node):
    def __init__(self):
        super().__init__('test_driver')
        
        self.motor_pub = self.create_publisher(
            Actuators, '/vessel_v2/command/motor_speed', 10)
        self.timer = self.create_timer(0.5, self.timer_callback)

    def timer_callback(self):
        # 20 kN per motor against the forward full scale of 30 kN.
        command = Actuators()
        command.velocity = [2.0 / 3.0, 2.0 / 3.0]
        self.motor_pub.publish(command)


def main(args=None):
    rclpy.init(args=args)
    node = TestDriver()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
