import time
import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Twist
from std_msgs.msg import Float64MultiArray

from crazyflie_consensus import config

class ControlDroneState:
    def __init__(self, drone_id):
        self.id = drone_id
        self.x = 0.0
        self.y = 0.0
        self.z = 0.0
        self.yaw = 0.0
        self.last_update_time = 0.0

    @property
    def is_fresh(self):
        """Returns True if telemetry has been updated within the last 0.5 seconds."""
        return (time.time() - self.last_update_time) < 0.5


class SwarmConsensusControlNode(Node):
    def __init__(self):
        super().__init__('control_node')
        self.get_logger().info("Initializing ROS 2 Swarm Consensus Control Node...")
        
        # Swarm Guidance Parameters (Center, Radius, Altitude, Omega)
        self.center_x = config.TARGET_CENTER_X
        self.center_y = config.TARGET_CENTER_Y
        self.target_radius = config.TARGET_RADIUS
        self.target_altitude = config.TARGET_ALTITUDE
        self.omega = config.TARGET_OMEGA
        
        # Telemetry State representation for sorting
        self.drones = {
            1: ControlDroneState(1),
            2: ControlDroneState(2),
            3: ControlDroneState(3)
        }
        
        # Subscriptions
        self.pose_subs = []
        for d_id in self.drones.keys():
            topic_name = f'/cf{d_id}/pose'
            cb = lambda msg, idx=d_id: self.pose_callback(msg, idx)
            self.pose_subs.append(self.create_subscription(PoseStamped, topic_name, cb, 10))
            
        self.guidance_sub = self.create_subscription(
            Float64MultiArray, '/swarm/guidance', self.guidance_callback, 10)
            
        # Command Publishers
        self.cmd_pubs = {}
        for d_id in self.drones.keys():
            topic_name = f'/cf{d_id}/cmd_vel'
            self.cmd_pubs[d_id] = self.create_publisher(Twist, topic_name, 10)
            
        # Control loop executions at 25Hz
        self.control_timer = self.create_timer(config.CONTROL_LOOP_DT, self.control_loop)

    def pose_callback(self, msg, d_id):
        """Callback to store incoming telemetry poses for each drone."""
        drone = self.drones[d_id]
        drone.x = msg.pose.position.x
        drone.y = msg.pose.position.y
        drone.z = msg.pose.position.z
        
        # Extract packed yaw from Quaternion orientation components
        drone.yaw = math.degrees(2.0 * math.atan2(msg.pose.orientation.z, msg.pose.orientation.w))
        drone.last_update_time = time.time()

    def guidance_callback(self, msg):
        """Updates internal target guidance coordinates dynamically."""
        if len(msg.data) >= 5:
            self.center_x = msg.data[0]
            self.center_y = msg.data[1]
            self.target_radius = msg.data[2]
            self.target_altitude = msg.data[3]
            self.omega = msg.data[4]

    def control_loop(self):
        """Calculates Kuramoto consensus laws and publishes Twist velocities at 25Hz."""
        # Filter drones that have active and fresh telemetry
        active_drones = [d for d in self.drones.values() if d.is_fresh]
        if not active_drones:
            return
            
        # Sort in consistent circle graph sequence
        active_drones.sort(key=lambda d: d.id)
        N = len(active_drones)
        
        # Target angle separation offset
        desired_phase = (2 * math.pi) / N if N > 1 else 0.0
        
        for i, drone in enumerate(active_drones):
            # Compute polar coordinates relative to the dynamic center
            dx = drone.x - self.center_x
            dy = drone.y - self.center_y
            drone_r = math.sqrt(dx**2 + dy**2)
            drone_theta = math.atan2(dy, dx)
            
            # Neighbors details
            prev_drone = active_drones[(i - 1) % N]
            next_drone = active_drones[(i + 1) % N]
            
            dx_next = next_drone.x - self.center_x
            dy_next = next_drone.y - self.center_y
            next_theta = math.atan2(dy_next, dx_next)
            
            dx_prev = prev_drone.x - self.center_x
            dy_prev = prev_drone.y - self.center_y
            prev_theta = math.atan2(dy_prev, dx_prev)
            
            # Math A: Proportional radius controller
            v_r = -config.K_R * (drone_r - self.target_radius)
            
            # Math B: Kuramoto phase consensus
            if N > 1:
                diff_next = drone_theta - next_theta - desired_phase
                diff_prev = drone_theta - prev_theta + desired_phase
                v_theta = self.omega - config.K_C * (math.sin(diff_next) + math.sin(diff_prev))
            else:
                v_theta = self.omega
                
            # Math C: Altitude tracking controller
            v_z = -config.K_Z * (drone.z - self.target_altitude)
            
            # Convert polar values back to Cartesian velocities
            vx = v_r * math.cos(drone_theta) - drone_r * v_theta * math.sin(drone_theta)
            vy = v_r * math.sin(drone_theta) + drone_r * v_theta * math.cos(drone_theta)
            vz = v_z
            
            # Target Yaw orientation logic (drone faces tangent of trajectory circle)
            target_yaw = math.degrees(drone_theta + (math.pi / 2.0))
            target_yaw = (target_yaw + 180) % 360 - 180
            
            yaw_error = target_yaw - drone.yaw
            yaw_error = (yaw_error + 180) % 360 - 180
            yaw_rate = int(config.K_YAW * yaw_error)
            
            # Clamp limits
            vx = max(-0.6, min(0.6, vx))
            vy = max(-0.6, min(0.6, vy))
            vz = max(-0.4, min(0.4, vz))
            yaw_rate = max(-60, min(60, yaw_rate))
            
            # Publish twist message
            cmd_msg = Twist()
            cmd_msg.linear.x = vx
            cmd_msg.linear.y = vy
            cmd_msg.linear.z = vz
            cmd_msg.angular.z = float(yaw_rate)
            self.cmd_pubs[drone.id].publish(cmd_msg)


def main(args=None):
    rclpy.init(args=args)
    node = SwarmConsensusControlNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Control Node shutting down.")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

if __name__ == '__main__':
    main()
