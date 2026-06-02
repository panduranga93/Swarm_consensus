import os
import sys
import time
import math
import threading
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Twist
from std_srvs.srv import Trigger

# Import Crazyflie python libraries
import cflib.crtp
from cflib.crazyflie.log import LogConfig
from cflib.crazyflie.swarm import CachedCfFactory
from cflib.crazyflie.swarm import Swarm

from crazyflie_consensus import config

cflib.crtp.init_drivers()

class DroneState:
    def __init__(self, uri, drone_id):
        self.uri = uri
        self.id = drone_id
        self.cf = None
        self.is_connected = False
        self.is_active = True
        
        # Telemetry variables
        self.x = 0.0
        self.y = 0.0
        self.z = 0.0
        self.yaw = 0.0
        self.battery = 0.0
        
        # Command variables
        self.cmd_vx = 0.0
        self.cmd_vy = 0.0
        self.cmd_vz = 0.0
        self.cmd_yaw_rate = 0.0
        self.last_cmd_time = 0.0

    def log_callback(self, timestamp, data, logconf):
        """Asynchronous callback triggered when telemetry packets arrive."""
        self.x = data['stateEstimate.x']
        self.y = data['stateEstimate.y']
        self.z = data['stateEstimate.z']
        self.yaw = data['stateEstimate.yaw']
        self.battery = data['pm.vbat']

    def setup_logging(self):
        """Sets up and starts the 50Hz telemetry logging configuration."""
        log_config = LogConfig(name=f'SwarmLog_{self.id}', period_in_ms=int(1000 / config.LOG_POSITION_FREQ))
        log_config.add_variable('stateEstimate.x', 'float')
        log_config.add_variable('stateEstimate.y', 'float')
        log_config.add_variable('stateEstimate.z', 'float')
        log_config.add_variable('stateEstimate.yaw', 'float')
        log_config.add_variable('pm.vbat', 'float')
        
        try:
            self.cf.log.add_config(log_config)
            log_config.data_received_cb.add_callback(self.log_callback)
            log_config.start()
        except Exception as e:
            print(f"[CF-{self.id}] Failed to start logging: {e}")


class CrazyflieBridgeNode(Node):
    def __init__(self):
        super().__init__('navigation_node')
        self.get_logger().info("Initializing ROS 2 Navigation Bridge Node...")
        
        # State tracking: "LOCKED", "TAKEOFF", "ACTIVE", "LANDING"
        self.flight_state = "LOCKED"
        
        # Instantiate drone state structures
        self.drone_states = {}
        for idx, uri in enumerate(config.DRONE_URIS):
            d_id = idx + 1
            self.drone_states[uri] = DroneState(uri, d_id)
            
        # Create Pose Publishers
        self.pose_publishers = {}
        for uri, state in self.drone_states.items():
            topic_name = f'/cf{state.id}/pose'
            self.pose_publishers[uri] = self.create_publisher(PoseStamped, topic_name, 10)
            
        # Create Command Velocity Subscribers
        self.subscribers = []
        for uri, state in self.drone_states.items():
            topic_name = f'/cf{state.id}/cmd_vel'
            # Bind the callback using default argument to capture current uri loop variable
            cb = lambda msg, u=uri: self.cmd_vel_callback(msg, u)
            self.subscribers.append(self.create_subscription(Twist, topic_name, cb, 10))
            
        # Services for Takeoff and Landing
        self.takeoff_srv = self.create_service(Trigger, '/swarm/takeoff', self.takeoff_callback)
        self.land_srv = self.create_service(Trigger, '/swarm/land', self.land_callback)
        
        # Central Swarm Connection Management
        self.factory = CachedCfFactory(rw_cache='./cache')
        self.swarm = None
        self.swarm_connected = False
        
        # Start connection in a separate thread to prevent blocking ROS 2 initialization
        self.connect_thread = threading.Thread(target=self.manage_swarm_lifecycle)
        self.connect_thread.daemon = True
        self.connect_thread.start()
        
        # Periodic 50Hz control and safety check loop
        self.timer_dt = 1.0 / config.LOG_POSITION_FREQ
        self.control_timer = self.create_timer(self.timer_dt, self.timer_loop)
        
        # Periodic 2Hz GCS screen logger
        self.log_timer = self.create_timer(0.5, self.print_gcs_hud)

    def manage_swarm_lifecycle(self):
        """Central swarm thread that manages radio connection, EKF reset, and keeps radio active."""
        self.get_logger().info("Connecting to physical Crazyflie swarm via cflib Swarm...")
        try:
            self.swarm = Swarm(config.DRONE_URIS, factory=self.factory)
            self.swarm.__enter__()
            
            # Reset Estimators
            self.get_logger().info("Resetting EKF estimators...")
            self.swarm.reset_estimators()
            time.sleep(1.5)
            
            # Bind Handles and start telemetry log configurations
            for uri, scf in self.swarm._cfs.items():
                state = self.drone_states[uri]
                state.cf = scf.cf
                state.is_connected = True
                try:
                    state.cf.param.set_value('commander.enHighLevel', 1)
                except Exception:
                    pass
                state.setup_logging()
                
            self.get_logger().info("Checking sensor calibration & Lighthouse sweep locks...")
            converged_start = time.time()
            while True:
                converged = True
                for state in self.drone_states.values():
                    if abs(state.x) < 0.001 and abs(state.y) < 0.001:
                        converged = False
                if converged:
                    self.get_logger().info("EKF Estimators converged successfully!")
                    break
                if time.time() - converged_start > 12.0:
                    self.get_logger().warning("EKF convergence timeout. Proceeding anyway.")
                    break
                time.sleep(0.5)
                
            self.swarm_connected = True
            
            # Keep swarm active and running until node shutdown
            while rclpy.ok() and self.swarm_connected:
                time.sleep(0.1)
                
        except Exception as e:
            self.get_logger().error(f"Swarm connection lifecycle crashed: {e}")
            self.swarm_connected = False
        finally:
            self.shutdown_swarm()

    def shutdown_swarm(self):
        """Clears connections and turns off motors."""
        if self.swarm:
            self.get_logger().info("Disarming motors and disconnecting Swarm...")
            for state in self.drone_states.values():
                if state.cf:
                    try:
                        state.cf.commander.send_stop_setpoint()
                    except Exception:
                        pass
            try:
                self.swarm.__exit__(None, None, None)
            except Exception:
                pass
            self.swarm = None

    def cmd_vel_callback(self, msg, uri):
        """Callback for incoming velocity commands from the Control node."""
        state = self.drone_states.get(uri)
        if state:
            state.cmd_vx = msg.linear.x
            state.cmd_vy = msg.linear.y
            state.cmd_vz = msg.linear.z
            state.cmd_yaw_rate = msg.angular.z
            state.last_cmd_time = time.time()

    def takeoff_callback(self, request, response):
        """ROS 2 Service callback to trigger swarm vertical takeoff."""
        if not self.swarm_connected:
            response.success = False
            response.message = "Swarm is not connected!"
            return response
            
        if self.flight_state != "LOCKED":
            response.success = False
            response.message = f"Cannot takeoff from state: {self.flight_state}"
            return response
            
        self.get_logger().info("Initiating takeoff sequence service call...")
        self.takeoff_thread = threading.Thread(target=self.run_takeoff_sequence)
        self.takeoff_thread.start()
        
        response.success = True
        response.message = "Takeoff sequence initiated."
        return response

    def run_takeoff_sequence(self):
        """Ramps altitude target up to config altitude smoothly over 3.5s."""
        self.flight_state = "TAKEOFF"
        duration = 3.5
        steps = int(duration * 20)  # 20 Hz
        for step in range(steps):
            if not rclpy.ok() or self.flight_state != "TAKEOFF":
                return
            target_h = min(config.TARGET_ALTITUDE, (step / steps) * config.TARGET_ALTITUDE * 1.1)
            for uri, state in self.drone_states.items():
                if state.cf and state.is_active:
                    try:
                        state.cf.commander.send_hover_setpoint(0.0, 0.0, 0.0, target_h)
                    except Exception:
                        pass
            time.sleep(0.05)
            
        self.flight_state = "ACTIVE"
        self.get_logger().info("Takeoff complete. Swarm consensus controller engaging.")

    def land_callback(self, request, response):
        """ROS 2 Service callback to trigger swarm vertical landing."""
        if self.flight_state not in ["TAKEOFF", "ACTIVE"]:
            response.success = False
            response.message = f"Cannot land from state: {self.flight_state}"
            return response
            
        self.get_logger().info("Initiating landing sequence service call...")
        self.land_thread = threading.Thread(target=self.run_landing_sequence)
        self.land_thread.start()
        
        response.success = True
        response.message = "Landing sequence initiated."
        return response

    def run_landing_sequence(self):
        """Ramps altitude target down to 0.04m smoothly over 3.0s and stops."""
        self.flight_state = "LANDING"
        duration = 3.0
        steps = int(duration * 20)  # 20 Hz
        for step in range(steps):
            if not rclpy.ok():
                return
            target_h = max(0.04, config.TARGET_ALTITUDE * (1.0 - (step / steps)))
            for uri, state in self.drone_states.items():
                if state.cf and state.is_active:
                    try:
                        state.cf.commander.send_hover_setpoint(0.0, 0.0, 0.0, target_h)
                    except Exception:
                        pass
            time.sleep(0.05)
            
        for uri, state in self.drone_states.items():
            if state.cf:
                try:
                    state.cf.commander.send_stop_setpoint()
                except Exception:
                    pass
                    
        self.flight_state = "LOCKED"
        self.get_logger().info("Swarm landed safely and motors locked.")

    def timer_loop(self):
        """Main 50Hz safety supervisor and telemetry publication loop."""
        if not self.swarm_connected:
            return
            
        # 1. Publish Telemetry
        now = self.get_clock().now().to_msg()
        for uri, state in self.drone_states.items():
            if state.is_connected:
                msg = PoseStamped()
                msg.header.stamp = now
                msg.header.frame_id = "lighthouse_world"
                msg.pose.position.x = state.x
                msg.pose.position.y = state.y
                msg.pose.position.z = state.z
                # Pack simple yaw to orientation w component for simplicity
                msg.pose.orientation.z = math.sin(math.radians(state.yaw) / 2.0)
                msg.pose.orientation.w = math.cos(math.radians(state.yaw) / 2.0)
                self.pose_publishers[uri].publish(msg)
                
        # 2. Check geofence constraints on active drones
        for uri, state in self.drone_states.items():
            if state.is_connected and state.is_active and self.flight_state in ["TAKEOFF", "ACTIVE"]:
                # Check spatial cage limits
                if (state.x < config.GEOFENCE_X_MIN or state.x > config.GEOFENCE_X_MAX or
                    state.y < config.GEOFENCE_Y_MIN or state.y > config.GEOFENCE_Y_MAX or
                    state.z > config.GEOFENCE_Z_MAX or state.z < config.GEOFENCE_Z_MIN):
                    
                    self.get_logger().error(f"[GEOFENCE] Breach on Drone {state.id}! Pose: [{state.x:.2f}, {state.y:.2f}, {state.z:.2f}]. DISARMING.")
                    state.is_active = False
                    if state.cf:
                        try:
                            state.cf.commander.send_stop_setpoint()
                        except Exception:
                            pass
                            
                # Check low battery
                if state.battery < config.MIN_BATTERY_VOLTAGE:
                    self.get_logger().error(f"[BATTERY] Drone {state.id} low battery ({state.battery:.2f}V). Landing Swarm.")
                    if self.flight_state in ["TAKEOFF", "ACTIVE"]:
                        self.run_landing_sequence()

        # 3. Command Execution Phase (during active flight)
        if self.flight_state == "ACTIVE":
            now_time = time.time()
            for uri, state in self.drone_states.items():
                if state.cf and state.is_active:
                    # Watchdog timeout: if no command received for > 0.5s, safety clamp velocities to zero
                    if now_time - state.last_cmd_time > 0.5:
                        vx, vy, vz, yaw_rate = 0.0, 0.0, 0.0, 0
                    else:
                        vx = state.cmd_vx
                        vy = state.cmd_vy
                        vz = state.cmd_vz
                        yaw_rate = int(state.cmd_yaw_rate)
                        
                    try:
                        state.cf.commander.send_velocity_world_setpoint(vx, vy, vz, yaw_rate)
                    except Exception as e:
                        self.get_logger().error(f"Failed sending cmd to CF-{state.id}: {e}")

    def print_gcs_hud(self):
        """Prints high-visibility HUD lines to the console."""
        if not self.swarm_connected:
            print("[SWARM] Waiting for radio connections...                      ", end='\r')
            return
            
        states_str = []
        for state in sorted(self.drone_states.values(), key=lambda d: d.id):
            status = "OK" if state.is_active else "BREACH/CUT"
            states_str.append(f"CF-{state.id} ({status}): [{state.x:.2f}, {state.y:.2f}, {state.z:.2f}]m V={state.battery:.2f}V")
        
        status_line = f"[State: {self.flight_state}] | " + " | ".join(states_str)
        print(status_line.ljust(125), end='\r')


def main(args=None):
    rclpy.init(args=args)
    node = CrazyflieBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Keyboard Interrupt detected. Exiting.")
    finally:
        node.shutdown_swarm()
        node.destroy_node()
        rclpy.try_shutdown()

if __name__ == '__main__':
    main()
