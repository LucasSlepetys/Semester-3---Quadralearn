"""Centralized Raspberry Pi constants, tunable defaults, and runtime configuration."""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any

try:
    from .coordinator.tasks import ManualGoalConfig, ManualTeleopConfig
    from .esp32_comm.esp32_interface import Esp32InterfaceConfig
    from .navigation.navigator import NavigationConfig
    from .pc_comm.telemetry_sender import SenderConfig
    from .pc_comm.teleop_receiver import TeleopReceiverConfig
    from .point_memory.point_cloud_memory import ObstacleMemoryConfig
except ImportError:
    from rpi.coordinator.tasks import (
        ManualGoalConfig,
        ManualTeleopConfig,
    )  # pyright: ignore[reportMissingImports]
    from rpi.esp32_comm.esp32_interface import (
        Esp32InterfaceConfig,
    )  # pyright: ignore[reportMissingImports]
    from rpi.navigation.navigator import (
        NavigationConfig,
    )  # pyright: ignore[reportMissingImports]
    from rpi.pc_comm.telemetry_sender import (
        SenderConfig,
    )  # pyright: ignore[reportMissingImports]
    from rpi.pc_comm.teleop_receiver import (
        TeleopReceiverConfig,
    )  # pyright: ignore[reportMissingImports]
    from rpi.point_memory.point_cloud_memory import (
        ObstacleMemoryConfig,
    )  # pyright: ignore[reportMissingImports]

__all__ = [
    "CAMERA_FLOOR_HEIGHT_M",
    "CAMERA_X_OFFSET_M",
    "CHASSIS_HALF_LENGTH_M",
    "CHASSIS_HALF_WIDTH_M",
    "DEFAULT_BIND_IP",
    "DEFAULT_CMD_PORT",
    "DEFAULT_PC_IP",
    "DEFAULT_RPI_IP",
    "DEFAULT_TELEMETRY_PORT",
    "DEFAULT_TELEOP_PORT",
    "FRONT_EDGE_OFFSET_M",
    "FULL_FOOTPRINT_HALF_WIDTH_M",
    "NOMINAL_BODY_HEIGHT_M",
    "CameraConfig",
    "RobotConfig",
    "default_esp32_config",
    "default_manual_goal_config",
    "default_memory_config",
    "default_navigation_config",
    "default_telemetry_config",
    "default_teleop_config",
    "default_teleop_receiver_config",
]

# --- Network & Port Defaults ---
DEFAULT_PC_IP: str = "172.20.10.10"  # PC host running `pc.main` 2D visualizer
DEFAULT_RPI_IP: str = "172.20.10.7"  # Raspberry Pi host IP reference
DEFAULT_BIND_IP: str = "0.0.0.0"  # Local bind IP for RPi servers (DHCP-safe)
DEFAULT_TELEMETRY_PORT: int = 5005  # Outbound UDP port for PC telemetry stream
DEFAULT_TELEOP_PORT: int = 5006  # Inbound UDP port for PC keyboard teleop
DEFAULT_CMD_PORT: int = 5007  # Inbound HTTP JSON command server port

# --- ESP32-Synced CAD Geometry (body frame B: +X fwd, +Y left, +Z up) ---
NOMINAL_BODY_HEIGHT_M: float = 0.150  # Standing body-origin height above floor [m]
CHASSIS_HALF_LENGTH_M: float = 0.1515  # Chassis shell half-length along +X [m]
CHASSIS_HALF_WIDTH_M: float = 0.0660  # Chassis shell half-width along +Y [m]
FULL_FOOTPRINT_HALF_WIDTH_M: float = 0.135  # Standing foot center + ball radius [m]
CAMERA_X_OFFSET_M: float = 0.1687  # Pi Camera forward offset from body center [m]
CAMERA_FLOOR_HEIGHT_M: float = (
    0.1932  # Pi Camera height above floor (0.150 + 0.0432) [m]
)
FRONT_EDGE_OFFSET_M: float = 0.21  # Front-most sensor tip (TF-Luna) along +X [m]

_ALLOWED_INITIAL_MODES = ("idle", "autonomous", "manual_goal", "teleop")


def _check_finite(val: Any, name: str, *, positive: bool = False) -> None:
    if (
        isinstance(val, bool)
        or not isinstance(val, (int, float))
        or not math.isfinite(val)
    ):
        raise ValueError(f"{name} must be finite, got {val!r}")
    if positive and val <= 0.0:
        raise ValueError(f"{name} must be > 0, got {val!r}")


def _check_int(val: Any, name: str, lo: int, hi: int | None = None) -> None:
    if isinstance(val, bool) or not isinstance(val, int):
        raise TypeError(f"{name} must be an int, got {val!r}")
    if val < lo or (hi is not None and val > hi):
        raise ValueError(f"{name} out of range [{lo}, {hi}], got {val!r}")


@dataclass(frozen=True)
class CameraConfig:
    """Mounting geometry and vision parameters for CameraInterface."""

    cam_height_m: float = CAMERA_FLOOR_HEIGHT_M  # Camera lens height above floor [m]
    cam_pitch_rad: float = math.radians(32.0)  # Downward camera pitch mount angle [rad]
    cam_roll_rad: float = 0.0  # Static camera roll mount offset [rad]
    cam_x_offset_m: float = CAMERA_X_OFFSET_M  # Forward camera offset in body frame [m]
    rotate_180: bool = True  # True when camera module is mounted upside down [bool]
    target_marker_id: int | None = (
        None  # Specific ArUco ID to track, or None for any [id]
    )
    marker_size_m: float = 0.047  # Physical ArUco square side length [m]
    target_hz: float = 8.0  # Background capture and vision loop rate [Hz]
    lab_low: tuple[int, int, int] = (
        40,
        186,
        0,
    )  # Lower 8-bit CIELAB red-tape bound [L,a,b]
    lab_high: tuple[int, int, int] = (
        255,
        255,
        255,
    )  # Upper 8-bit CIELAB red-tape bound [L,a,b]
    min_contour_area_px: float = 300.0  # Minimum red-tape contour area to accept [px^2]
    contour_step_px: int = 8  # Uniform arc-length sampling stride along contours [px]
    floor_grid_res_m: float = (
        0.02  # 2D floor grid cell size for boundary downsampling [m]
    )
    min_range_m: float = 0.18  # Minimum accepted forward projection distance [m]
    max_range_m: float = 1.20  # Maximum accepted forward projection distance [m]
    max_lateral_m: float = 0.80  # Maximum accepted lateral projection distance [m]

    def __post_init__(self) -> None:
        for name in (
            "cam_height_m",
            "marker_size_m",
            "target_hz",
            "floor_grid_res_m",
            "min_contour_area_px",
            "max_lateral_m",
        ):
            _check_finite(getattr(self, name), name, positive=True)
        for name in (
            "cam_pitch_rad",
            "cam_roll_rad",
            "cam_x_offset_m",
            "min_range_m",
            "max_range_m",
        ):
            _check_finite(getattr(self, name), name)
        if not (0.0 <= self.min_range_m < self.max_range_m):
            raise ValueError(
                f"Expected 0 <= min_range_m < max_range_m, got {self.min_range_m!r}, {self.max_range_m!r}"
            )
        _check_int(self.contour_step_px, "contour_step_px", 1)


def default_esp32_config() -> Esp32InterfaceConfig:
    return Esp32InterfaceConfig(
        poll_hz=15.0,  # Background ESP32 UART polling rate [Hz]
        max_esp_age_us=250_000,  # Max ESP32 sample age before rejecting [us]
        max_cache_age_s=0.80,  # Max cached telemetry age on RPi [s]
        enable_imu=True,  # Poll IMU orientation and gyro snapshots [bool]
        enable_odometry=True,  # Poll grounded leg-kinematics odometry [bool]
        enable_luna=False,  # Poll TF-Luna LiDAR snapshots (opt-in) [bool]
        luna_poll_divider=1,  # UART worker serializes all reads. Drain every cycle.  # Poll TF-Luna once every N worker ticks [ticks]
    )


def default_memory_config() -> ObstacleMemoryConfig:
    return ObstacleMemoryConfig(
        t_decay_s=120.0,  # Max age of stored obstacle/boundary points [s]
        memory_max_range_m=2.0,  # Max body-frame radius to accept/keep points [m]
        r_merge_m=0.01,  # Spatial deduplication merge radius [m]
        max_obstacle_points=500,  # Hard capacity cap for LiDAR obstacle buffer [pts]
        max_boundary_points=500,  # Hard capacity cap for camera boundary buffer [pts]
        odometry_shifting=True,  # Shift stored points with ESP32 odometry deltas [bool]
        lidar_sweep_s=4.5,  # Max LiDAR age when odometry_shifting is False [s]
    )


def default_navigation_config() -> NavigationConfig:
    return NavigationConfig(
        # Shared & Geometry
        max_forward_m_s=0.015,  # Crawl fallback until gait acknowledgment [m/s]
        max_turn_rad_s=0.060,  # Crawl fallback until gait acknowledgment [rad/s]
        robot_half_width_m=FULL_FOOTPRINT_HALF_WIDTH_M,  # Standing footprint half-width [m]
        front_edge_offset_m=FRONT_EDGE_OFFSET_M,  # Body center to front sensor tip [m]
        min_front_x_m=CHASSIS_HALF_LENGTH_M,  # Ignore under-chassis/torso points in frontal check [m]
        sensor_timeout_s=1.0,  # Max allowed sensor staleness before FAULT_STOP [s]
        avoidance_phase=1,  # 1 = Walk-Stop-Turn, 2 = VFH+ [1|2]
        scan_duration_s=3.2,  # 1.5 s each way for the installed TF-Luna pan.
        hard_stop_m=0.15,  # Hard stop clearance ahead of front_edge_offset_m [m]
        safety_margin_m=0.01,  # Extra lateral inflation beyond robot_half_width_m [m]
        odometry_shifting=True,  # Whether memory points shift with odometry [bool]
        # Straight-Line Yaw Compensation
        enable_yaw_compensation=True,  # Hold latched odom yaw during straight SEARCH [bool]
        yaw_kp=1.0,  # Proportional gain for straight-line yaw error [rad/s per rad]
        max_yaw_correction_rad_s=0.05,  # Clamp on straight-line yaw correction [rad/s]
        # Goal Approach
        entry_debounce_frames=2,  # Consecutive ArUco frames to enter APPROACH [frames]
        t_lost_timeout_s=3.0,  # Timeout to drop lost goal outside blind zone [s]
        cam_blind_trigger_m=0.40,  # Range below which odom propagates blind goal [m]
        # ArUco coordinates are measured from the chassis origin, not the nose.
        arrival_threshold_m=FRONT_EDGE_OFFSET_M + 0.225,  # Distance to declare GOAL_REACHED [m]
        goal_blocked_arrival_m=FRONT_EDGE_OFFSET_M + 0.225,  # Max distance to accept blocked GOAL_REACHED [m]
        # Phase 1: Walk-Stop-Turn
        braking_horizon_s=2.3,  # Time budget for scanning, UART and landing
        min_walk_m_s=0.032,  # Stop before a smaller step becomes ineffective
        settle_s=0.65,
        blocked_confirm_s=0.6,
        target_hold_s=0.55,
        phase1_stop_dist_m=0.20,  # Slowdown/stop clearance ahead of front edge [m]
        phase1_resume_dist_m=0.30,  # Post-scan clearance required to resume [m]
        phase1_min_turn_deg=45.0,  # Minimum pivot angle [deg]
        phase1_max_turn_deg=60.0,  # Maximum pivot angle [deg]
        phase1_kp_turn=1.0,  # Proportional turn gain toward goal bearing [1/s]
        phase1_gradual_slowdown=True,  # Brake on the way to the stop distance [bool]
        phase1_goal_align_tol_deg=10.0,  # Heading error above which robot turns in place [deg]
        # Phase 2: VFH+ & Billiard Sweep
        use_billiard_sweep=True,  # Enable billiard heading bounces in SEARCH [bool]
        vfh_blind_pivot_step_deg=45.0,  # Fallback pivot step when odom unavailable [deg]
        range_gate_m=0.40,  # VFH histogram range gate ahead of front edge [m]
        num_sectors=36,  # Polar histogram sector count over [-90, +90] deg [count]
        min_valley_deg=10.0,  # Minimum contiguous free valley width [deg]
        dead_end_fov_deg=75.0,  # Half-FOV checked for valid forward valleys [deg]
        max_walk_steer_deg=75.0,  # Steer angle where VFH forward speed tapers to 0 [deg]
        w_target=1.0,  # VFH cost weight on alignment with target_yaw [unitless]
        w_prev=0.2,  # VFH cost weight on continuity with previous heading [unitless]
        kp_turn=1.0,  # VFH proportional steering gain [1/s]
        billiard_bounce_deg=130.0,  # Billiard bounce turn angle at walls [deg]
        tabu_half_angle_deg=30.0,  # Half-width of recently visited tabu headings [deg]
        tabu_history_size=2,  # Number of recent reverse headings kept tabu [count]
    )


def default_manual_goal_config() -> ManualGoalConfig:
    return ManualGoalConfig(
        default_speed_m_s=0.015,  # Default linear speed for manual goals [m/s]
        default_turn_rad_s=0.060,  # Default yaw rate for manual turns [rad/s]
        max_speed_m_s=0.016,  # Upper speed clamp for manual goals [m/s]
        max_turn_rad_s=0.065,  # Upper yaw-rate clamp for manual goals [rad/s]
        distance_tolerance_m=0.02,  # Closed-loop distance completion tolerance [m]
        angle_tolerance_rad=0.05,  # Closed-loop yaw completion tolerance [rad]
        enable_yaw_compensation=True,  # Stabilize straight manual walks with odom yaw [bool]
        yaw_kp=1.0,  # Proportional gain for straight-line yaw hold [rad/s per rad]
        max_yaw_correction_rad_s=0.045,  # Clamp on straight-line yaw correction [rad/s]
        prefer_odom_yaw=True,  # Prefer closed-loop odom yaw on pure turns when live [bool]
        open_loop_distance_scale=1.0,  # Multiplier on open-loop walk time (Stage 6 ~1.25)
        odom_distance_scale=1.0,  # Multiplier on raw odom travel (Stage 6 ~1.39)
    )


def default_teleop_config() -> ManualTeleopConfig:
    return ManualTeleopConfig(
        max_forward_m_s=0.015,  # Forward/backward teleop speed limit [m/s]
        max_turn_rad_s=0.060,  # Yaw turn teleop speed limit [rad/s]
        deadman_timeout_s=0.40,  # Zero motion if no teleop UDP packet arrives [s]
    )


def default_teleop_receiver_config() -> TeleopReceiverConfig:
    return TeleopReceiverConfig(
        bind_ip=DEFAULT_BIND_IP,  # Local UDP bind IP for teleop receiver [ip]
        port=DEFAULT_TELEOP_PORT,  # Local UDP port for PC teleop packets [port]
        max_packet_bytes=1024,  # Maximum accepted teleop UDP payload size [bytes]
    )


def default_telemetry_config() -> SenderConfig:
    return SenderConfig(
        pc_ip=DEFAULT_PC_IP,  # Target PC IPv4 running `pc.main` visualizer [ip]
        port=DEFAULT_TELEMETRY_PORT,  # Target PC UDP telemetry port [port]
    )


@dataclass(frozen=True)
class RobotConfig:
    """Top-level Raspberry Pi configuration aggregating all subsystem configs."""

    loop_hz: float = 10.0
    default_gait: str = "trot"
    trot_percent: int = 100
    sensor_grace_s: float = 2.5
    status_timeout_s: float = 2.5
    operator_timeout_s: float = 2.5
    dry_run: bool = (
        False  # Run perception/planning without sending locomotion commands [bool]
    )
    initial_mode: str = "idle"  # Startup mode: idle, autonomous, manual_goal, teleop
    enable_telemetry: bool = (
        True  # Stream UDP telemetry packets to PC visualizer [bool]
    )
    enable_teleop: bool = True  # Listen for PC keyboard UDP teleop commands [bool]
    enable_cmd_server: bool = True  # Start local HTTP JSON command server [bool]
    cmd_bind_ip: str = DEFAULT_BIND_IP  # Local bind IP for HTTP command server [ip]
    cmd_port: int = DEFAULT_CMD_PORT  # Local TCP port for HTTP command server [port]
    esp32_port: str = "/dev/serial0"  # Serial device path for ESP32 UART link [path]
    esp32_baud: int = 115200  # ESP32 UART serial baud rate [bps]
    esp32: Esp32InterfaceConfig = field(
        default_factory=default_esp32_config
    )  # ESP32 link & polling
    camera: CameraConfig = field(
        default_factory=CameraConfig
    )  # Pi Camera mount & vision
    memory: ObstacleMemoryConfig = field(
        default_factory=default_memory_config
    )  # Spatial point memory
    navigation: NavigationConfig = field(
        default_factory=default_navigation_config
    )  # Autonomous nav
    manual_goal: ManualGoalConfig = field(
        default_factory=default_manual_goal_config
    )  # Manual goals
    teleop: ManualTeleopConfig = field(
        default_factory=default_teleop_config
    )  # Teleop limits
    teleop_receiver: TeleopReceiverConfig = field(
        default_factory=default_teleop_receiver_config
    )  # Teleop UDP
    telemetry: SenderConfig | None = field(
        default_factory=default_telemetry_config
    )  # PC telemetry UDP

    def __post_init__(self) -> None:
        _check_finite(self.loop_hz, "loop_hz", positive=True)
        _check_int(self.trot_percent, "trot_percent", 1, 100)
        if self.default_gait not in ("crawl", "trot"):
            raise ValueError("default_gait must be crawl or trot")
        _check_finite(self.operator_timeout_s, "operator_timeout_s", positive=True)
        _check_finite(self.sensor_grace_s, "sensor_grace_s", positive=True)
        _check_finite(self.status_timeout_s, "status_timeout_s", positive=True)
        _check_int(self.esp32_baud, "esp32_baud", 1)
        _check_int(self.cmd_port, "cmd_port", 1, 65535)
        if self.initial_mode not in _ALLOWED_INITIAL_MODES:
            raise ValueError(
                f"initial_mode must be in {_ALLOWED_INITIAL_MODES}, got {self.initial_mode!r}"
            )
