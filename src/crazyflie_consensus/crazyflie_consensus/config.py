# ==============================================================================
# Crazyflie 3-Drone Circular Consensus Swarm Configuration
# ==============================================================================
import math

# 1. Drone Radio Identifiers (URIs)
DRONE_URIS = [
    "radio://0/80/2M/E7E7E7E731", # Drone 1
    "radio://0/80/2M/E7E7E7E732", # Drone 2
    "radio://0/80/2M/E7E7E7E733", # Drone 3
]

# 2. Consensus Orbit Trajectory (Physical Coordinates in Meters)
TARGET_CENTER_X = 0.0      # X coordinate of the circle center
TARGET_CENTER_Y = 0.0      # Y coordinate of the circle center
TARGET_RADIUS = 0.5        # Radius of the circle (meters)
TARGET_ALTITUDE = 0.5      # Hover flight altitude (meters)
TARGET_OMEGA = 0.30        # Target angular velocity of rotation (rad/s)

# Desired Phase Separation between consecutive drones (in radians)
DESIRED_PHASE_OFFSET = 2.0 * math.pi / 3.0 

# 3. Controller Gains
K_R = 1.25    # Radial Proportional Gain
K_C = 0.80    # Angular Consensus Proportional Gain
K_Z = 1.50    # Altitude Proportional Gain
K_YAW = 2.0   # Yaw Proportional Gain

# 4. Failsafes and Bounding Cage (Crucial for Swarm Safety)
GEOFENCE_X_MIN = -0.90
GEOFENCE_X_MAX =  0.90
GEOFENCE_Y_MIN = -0.90
GEOFENCE_Y_MAX =  0.90
GEOFENCE_Z_MIN =  0.08  # Cutoff just above ground floor
GEOFENCE_Z_MAX =  0.90  # Ceil limit

# Battery safety
MIN_BATTERY_VOLTAGE = 3.10  # Volts

# 5. Timing and Control Frequencies
LOG_POSITION_FREQ = 50  # Frequency of EKF telemetry logging (Hz)
CONTROL_LOOP_FREQ = 25  # Frequency of consensus calculations & commands (Hz)
CONTROL_LOOP_DT = 1.0 / CONTROL_LOOP_FREQ
