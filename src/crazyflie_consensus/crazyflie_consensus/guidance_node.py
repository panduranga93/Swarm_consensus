import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray

from crazyflie_consensus import config

class GuidanceNode(Node):
    def __init__(self):
        super().__init__('guidance_node')
        self.get_logger().info("Initializing ROS 2 Guidance Node...")
        
        # Declare dynamic ROS 2 parameters with defaults from config
        self.declare_parameter('center_x', config.TARGET_CENTER_X)
        self.declare_parameter('center_y', config.TARGET_CENTER_Y)
        self.declare_parameter('radius', config.TARGET_RADIUS)
        self.declare_parameter('altitude', config.TARGET_ALTITUDE)
        self.declare_parameter('omega', config.TARGET_OMEGA)
        
        # Publish guidance target parameters at 10Hz
        self.guidance_pub = self.create_publisher(Float64MultiArray, '/swarm/guidance', 10)
        self.timer = self.create_timer(0.1, self.publish_guidance)

    def publish_guidance(self):
        """Read parameters and publish array: [center_x, center_y, radius, altitude, omega]"""
        cx = self.get_parameter('center_x').get_parameter_value().double_value
        cy = self.get_parameter('center_y').get_parameter_value().double_value
        radius = self.get_parameter('radius').get_parameter_value().double_value
        altitude = self.get_parameter('altitude').get_parameter_value().double_value
        omega = self.get_parameter('omega').get_parameter_value().double_value
        
        msg = Float64MultiArray()
        msg.data = [cx, cy, radius, altitude, omega]
        self.guidance_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = GuidanceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Guidance Node shutting down.")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

if __name__ == '__main__':
    main()
