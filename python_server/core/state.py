import threading
import time
from dataclasses import dataclass, field
from typing import Optional

from config import BOT_IPS, OBJECT_IDS


# A goal marker can temporarily disappear for this long before
# its stored coordinates are removed from the vision state.
GOAL_MEMORY_SECONDS = 3.0


@dataclass
class BotState:
    bot_id: int
    ip: str

    # Vision tracking: millimetres and radians
    x: float = 0.0
    y: float = 0.0
    theta: float = 0.0

    visible: bool = False
    last_seen: float = 0.0

    # Battery and telemetry
    v_batt: float = 8.0
    last_telem: float = 0.0

    # Robot safety status
    armed: Optional[bool] = None
    low_voltage_cutoff: Optional[bool] = None
    last_command: str = "UNKNOWN"
    last_command_time: float = 0.0
    last_safety_telem: float = 0.0

    # Planning
    path: list = field(default_factory=list)
    goal: Optional[tuple] = None
    last_plan_obstacles: list = field(default_factory=list)

    # Motor commands
    pwm_l: int = 0
    pwm_r: int = 0


@dataclass
class ObjectState:
    object_id: int

    # Object centre in arena coordinates (millimetres)
    x: float = 0.0
    y: float = 0.0

    # Object orientation in radians
    theta: float = 0.0

    # Vision status
    visible: bool = False
    last_seen: float = 0.0

    # Assigned robot and goal
    assigned_bot_id: Optional[int] = None
    assigned_goal_id: Optional[int] = None

    # Object movement verification
    previous_x: Optional[float] = None
    previous_y: Optional[float] = None


@dataclass
class SystemState:
    lock: threading.RLock = field(default_factory=threading.RLock)

    bots: dict = field(default_factory=dict)
    objects: dict = field(default_factory=dict)

    obstacles: dict = field(default_factory=dict)

    # Goal ID -> (x, y)
    # Coordinates are retained briefly when a marker is not detected.
    physical_goals: dict = field(default_factory=dict)

    # Goal ID -> Unix timestamp of that specific marker's last detection.
    physical_goal_last_seen: dict = field(default_factory=dict)

    # Observation freshness
    camera_frame_time: float = 0.0
    obstacles_last_seen: float = 0.0
    goals_last_seen: float = 0.0
    objects_last_seen: float = 0.0

    obstacles_frame_id: int = 0
    goals_frame_id: int = 0
    objects_frame_id: int = 0

    # Arena calibration
    homography: object = None
    calibration_last_seen: float = 0.0

    # Camera
    latest_frame: object = None
    latest_frame_jpg: Optional[bytes] = None
    frame_id: int = 0

    # Existing control state
    running: bool = False
    algorithm: str = "ASTAR_PURE_PURSUIT"
    constant_speed_mode: bool = True
    base_pwm: int = 190
    replan_requested: bool = False

    manual_bot_id: int = 10
    manual_cmd: tuple = (0, 0)

    virtual_goal: Optional[tuple] = None

    # Logging
    logging_active: bool = False
    log_file: object = None
    log_writer: object = None

    # Camera status
    camera_running: bool = False
    camera_status: str = "Not started"

    started_at: float = field(default_factory=time.time)


def create_system_state():
    system = SystemState()

    for bot_id, ip in BOT_IPS.items():
        system.bots[bot_id] = BotState(
            bot_id=bot_id,
            ip=ip
        )

    for object_id in OBJECT_IDS:
        system.objects[object_id] = ObjectState(
            object_id=object_id
        )

    return system


state = create_system_state()