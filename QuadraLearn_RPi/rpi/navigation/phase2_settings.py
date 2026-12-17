"""Phase 2 only. Edit here and restart rpi.main. Distances in metres, times in seconds."""
from __future__ import annotations

import math
from dataclasses import dataclass, fields


@dataclass(frozen=True)
class Phase2Settings:
    # Expo setup. Start the BODY CENTRE at the centre, nose square to the far side.
    arena_length_m: float = 1.50   # Inside tape to inside tape along the initial heading
    arena_width_m: float = 1.50    # Left to right
    cell_m: float = 0.05           # Smaller shows finer search areas on the PC
    goal_radius_m: float = 0.15    # Horizontal circle around the lens, any heading
    odom_scale: float = 1.58        # Actual / reported trot travel, measured on a straight run
    obstacle_memory_s: float = 30.0  # Max age since last hit. Clear sweeps can erase sooner.
    lidar_priority_m: float = 0.50 # From sensor face. Farther hits only influence route preference.

    # Extra space beyond physical dimensions. Zero extra margin is valid.
    padding_m: float = 0.02      # Each side beyond the feet. Smaller admits narrower lanes.
    front_clearance_m: float = 0.045  # Beyond nose for MDF, plus room for stopping
    boundary_clearance_m: float = 0.020  # Beyond the robot for tape
    scan_s: float = 4.2           # Initial scan. One full return cycle at 2 s each way
    brake_s: float = 1.15         # Travel budget for delayed pose, command and landing
    goal_memory_s: float = 40.0   # Seek the last sighting, then explore again
    progress_window_s: float = 3.0  # Weak travel prompts a new heading, never ends the task

    # TF-Luna. A pass is one direction of travel of the pan servo.
    lidar_line_points: int = 3       # Different returns for a face. Higher rejects short faces.
    lidar_line_error_m: float = 0.015 # Allowed scatter on either side of the fitted line
    lidar_line_gap_m: float = 0.095   # Larger joins more widely spaced points
    lidar_line_gap_deg: float = 9.0   # Split if a sector is missing
    lidar_line_span_m: float = 0.035  # Shortest supported face
    lidar_match_m: float = 0.045      # Same edge on another pass
    lidar_edge_passes: int = 2        # Repeated sightings for a thin MDF edge
    lidar_miss_passes: int = 3        # Clear passes before erasing a hit
    lidar_candidate_s: float = 8.5    # Unconfirmed evidence only

    def __post_init__(self):
        # Validate independent quantities, without coupling unrelated tuning knobs.
        for f in fields(self):
            value = getattr(self, f.name)
            if isinstance(value, bool) or not math.isfinite(value) or value < 0:
                raise ValueError(f"{f.name} must be a non-negative finite number")
        for key in ("arena_width_m", "arena_length_m", "cell_m", "odom_scale"):
            if not getattr(self, key):
                raise ValueError(f"{key} must be positive")
        for name, minimum in (("lidar_line_points", 3), ("lidar_edge_passes", 2),
                              ("lidar_miss_passes", 1)):
            count = getattr(self, name)
            if type(count) is not int or count < minimum:
                raise ValueError(f"{name} needs at least {minimum} independent samples")
