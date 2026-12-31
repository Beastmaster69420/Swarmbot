
# ============================================================
# SWARMBOT CONFIGURATION
# ============================================================

# Camera
CAMERA_INDEX = 0
CAMERA_BACKEND = "auto"
CAMERA_WIDTH = 640
CAMERA_HEIGHT = 480

# Arena dimensions (mm)
ARENA_WIDTH_MM = 600.0
ARENA_HEIGHT_MM = 900.0

# ArUco markers
ARUCO_DICT = "DICT_4X4_50"

CORNER_IDS = [0, 1, 2, 3]
BOT_IDS = [10, 11, 12]

OBSTACLE_IDS = set(range(20, 30))
GOAL_IDS = set(range(30, 40))
OBJECT_IDS = {40, 41, 42}

# ============================================================
# OBJECT DIMENSIONS
# ============================================================

# Confirmed physical dimensions of each movable cube.
OBJECT_SIZE_MM = 50.0
OBJECT_LENGTH_MM = 50.0
OBJECT_WIDTH_MM = 50.0
OBJECT_HEIGHT_MM = 50.0

# ============================================================
# ESP32 COMMUNICATION
# ============================================================

BOT_IPS = {
    10: "10.57.122.218",
    11: "10.57.122.227",
    12: "10.57.122.213",
}

ESP_CMD_PORT = 8888
PYTHON_TEL_PORT = 8889
ESP_DISCOVERY_PORT = 4210
DISCOVERY_INTERVAL = 5.0

# ============================================================
# MOVEMENT
# ============================================================

CONTROL_HZ = 25.0
BASE_PWM = 190
GOAL_TOLERANCE_MM = 65.0
LOOKAHEAD_MM = 180.0
OBSTACLE_RADIUS_MM = 180.0

# ============================================================
# BATTERY
# ============================================================

REF_VOLTAGE = 6.60
MIN_SAFE_VOLTAGE = 6.30

# ============================================================
# PLANNING
# ============================================================

GRID_RES_MM = 50.0

# ============================================================
# MULTI-ROBOT PLANNING
# ============================================================

# Robot footprint and clearance (millimetres)
ROBOT_RADIUS_MM = 35.0
OBSTACLE_CLEARANCE_MM = 35.0
ROBOT_CLEARANCE_MM = 25.0
ARENA_BOUNDARY_CLEARANCE_MM = 35.0

# Observation freshness limits (seconds)
MAX_CAMERA_AGE = 0.25
MAX_CALIBRATION_AGE = 0.50
MAX_OBSTACLE_AGE = 0.25
MAX_GOAL_AGE = 0.50
MAX_BOT_POSE_AGE = 0.40
MAX_OBJECT_POSE_AGE = 0.40
MAX_SAFETY_TELEMETRY_AGE = 1.00

# Planning limits
MAX_PLANNING_TIME = 2.0
MAX_PATH_LENGTH_MM = 3000.0
GOAL_ASSIGNMENT_MAX_DISTANCE_MM = 1200.0
