"""Standalone test suite and live 2D visual simulation for ObstacleMemory.

Runs deterministic automated logic checks on ``obstacle_memory.py`` first, then
opens ``PointCloudVisualizer`` for a 20-second scripted 2D arena simulation.
"""

from __future__ import annotations

import math
import sys
import time
from pathlib import Path
from typing import Optional, Tuple

import numpy as np

_REPO_ROOT = str(Path(__file__).resolve().parent.parent)
if _REPO_ROOT not in sys.path:
    sys.path.insert(0, _REPO_ROOT)

from pc.visualize_point_cloud import PointCloudVisualizer
from rpi.point_memory.obstacle_memory import (
    TAG_BOUNDARY,
    TAG_OBSTACLE,
    MemorySnapshot,
    ObstacleMemory,
    ObstacleMemoryConfig,
    OdomPose,
    compute_planar_delta,
    transform_points_inverse,
)

# ============================================================================
# Configuration Constants
# ============================================================================

# Main simulation loop rate (20 Hz) and quadruped kinematic limits (SI units).
LOOP_DT_S: float = 0.05
FORWARD_SPEED_M_S: float = 0.04
TURN_RATE_RAD_S: float = math.radians(10.0)

# Scripted phase end times [s].
PHASE1_END_S: float = 4.0  # Stationary scan
PHASE2_END_S: float = 8.0  # Walk forward +0.20 m
PHASE3_END_S: float = 14.0  # In-place left turn +90 deg
PHASE4_END_S: float = 20.0  # Sensors OFF (decay & empty plot)

# Synthetic sensor envelopes (body frame).
LIDAR_SWEEP_PERIOD_S: float = 8.0  # Full back-and-forth cycle (4.0 s per 180 deg sweep)
LIDAR_RAYS_PER_TICK: int = 3  # ~60 Hz laser pulses during a 20 Hz loop tick
LIDAR_MIN_RANGE_M: float = 0.25
LIDAR_MAX_RANGE_M: float = 0.80

CAMERA_PERIOD_TICKS: int = 2  # 5 Hz camera at 20 Hz loop (every 0.20 s)
CAMERA_HALF_FOV_RAD: float = math.radians(30.0)
CAMERA_MIN_RANGE_M: float = 0.18
CAMERA_MAX_RANGE_M: float = 0.50


# ============================================================================
# Automated Logic Checks
# ============================================================================


def _check_odometry_transforms_and_wrapping() -> None:
    """Verify forward/turn signs, +/-pi yaw wrapping, and duplicate timestamp skipping."""
    # Direct geometry helper sign checks.
    fwd = transform_points_inverse(np.array([[1.0, 0.0]]), dx=0.2, dy=0.0, dtheta=0.0)
    assert np.allclose(fwd, [[0.8, 0.0]], atol=1e-9), f"forward shift wrong: {fwd}"

    turned = transform_points_inverse(
        np.array([[1.0, 0.0]]), dx=0.0, dy=0.0, dtheta=math.pi / 2.0
    )
    assert np.allclose(
        turned, [[0.0, -1.0]], atol=1e-9
    ), f"left turn shift wrong: {turned}"

    # Yaw wrap across +pi / -pi must produce +/-2 deg, never +/-358 deg.
    _, _, dtheta_ccw = compute_planar_delta(
        OdomPose(0.0, 0.0, math.radians(179.0), 0.0),
        OdomPose(0.0, 0.0, math.radians(-179.0), 0.1),
    )
    assert math.isclose(
        dtheta_ccw, math.radians(2.0), abs_tol=1e-9
    ), f"CCW wrap wrong: {dtheta_ccw}"

    _, _, dtheta_cw = compute_planar_delta(
        OdomPose(0.0, 0.0, math.radians(-179.0), 0.0),
        OdomPose(0.0, 0.0, math.radians(179.0), 0.1),
    )
    assert math.isclose(
        dtheta_cw, math.radians(-2.0), abs_tol=1e-9
    ), f"CW wrap wrong: {dtheta_cw}"

    # Full update() path: forward shift, duplicate-timestamp skip, and 90 deg left turn.
    memory = ObstacleMemory(ObstacleMemoryConfig(memory_max_range_m=2.0))
    memory.update(0.0, OdomPose(0.0, 0.0, 0.0, 0.0), lidar_points=[[1.0, 0.0, 0.0]])

    snap = memory.update(0.1, OdomPose(0.2, 0.0, 0.0, 0.1))
    assert np.allclose(
        snap.xy, [[0.8, 0.0]], atol=1e-9
    ), f"odom walk shift wrong: {snap.xy}"

    # Repeating the same odom timestamp must not double-shift.
    snap = memory.update(0.2, OdomPose(0.4, 0.0, 0.0, 0.1))
    assert np.allclose(
        snap.xy, [[0.8, 0.0]], atol=1e-9
    ), f"stale odom shifted points: {snap.xy}"

    # Reset and verify +90 deg left turn via update().
    memory.reset()
    memory.update(0.0, OdomPose(0.0, 0.0, 0.0, 0.0), lidar_points=[[1.0, 0.0, 0.0]])
    snap = memory.update(0.1, OdomPose(0.0, 0.0, math.pi / 2.0, 0.1))
    assert np.allclose(
        snap.xy, [[0.0, -1.0]], atol=1e-9
    ), f"odom turn shift wrong: {snap.xy}"


def _check_range_gate_and_nan_rejection() -> None:
    """Verify out-of-range points and NaN rows are discarded on entry."""
    memory = ObstacleMemory(ObstacleMemoryConfig(memory_max_range_m=0.8))
    snap = memory.update(
        t_now=1.0,
        lidar_points=[
            [0.5, 0.0, 1.0],
            [0.9, 0.0, 1.0],  # beyond 0.8 m
            [float("nan"), 0.1, 1.0],  # NaN x
        ],
        camera_points=[
            [0.4, -0.2],
            [0.6, 0.6],  # distance ~0.85 m > 0.8 m
            [0.2, float("nan")],  # NaN y
        ],
        camera_timestamp=1.0,
    )
    obs = snap.xy[snap.tags == TAG_OBSTACLE]
    bnd = snap.xy[snap.tags == TAG_BOUNDARY]
    assert np.allclose(
        obs, [[0.5, 0.0]], atol=1e-9
    ), f"unexpected obstacle points: {obs}"
    assert np.allclose(
        bnd, [[0.4, -0.2]], atol=1e-9
    ), f"unexpected boundary points: {bnd}"


def _check_deduplication_and_buffer_isolation() -> None:
    """Verify r_merge_m overwrites closest hit, collapses intra-batch dupes, and isolates buffers."""
    memory = ObstacleMemory(
        ObstacleMemoryConfig(r_merge_m=0.03, memory_max_range_m=1.0)
    )
    memory.update(0.0, lidar_points=[[0.50, 0.0, 0.0], [0.54, 0.0, 0.0]])

    # 0.525 is 0.015 m from 0.54 and 0.025 m from 0.50 -> must overwrite 0.54 in place.
    snap = memory.update(1.0, lidar_points=[[0.525, 0.0, 1.0]])
    assert len(snap.xy) == 2, f"expected 2 points after merge, got {len(snap.xy)}"
    assert np.allclose(
        snap.xy, [[0.50, 0.0], [0.525, 0.0]], atol=1e-9
    ), f"wrong merge coords: {snap.xy}"
    assert np.allclose(
        snap.timestamps, [0.0, 1.0], atol=1e-9
    ), f"wrong merge timestamps: {snap.timestamps}"

    # Intra-batch duplicates within r_merge_m must also collapse cleanly.
    memory.reset()
    snap = memory.update(
        t_now=0.5,
        lidar_points=[[0.40, 0.0, 0.1], [0.41, 0.0, 0.2], [0.415, 0.0, 0.3]],
    )
    assert len(snap.xy) == 1, f"intra-batch duplicates did not merge: {snap.xy}"
    assert np.allclose(snap.xy, [[0.415, 0.0]], atol=1e-9)
    assert math.isclose(snap.timestamps[0], 0.3, abs_tol=1e-9)

    # Identical (x, y) across obstacle and boundary buffers must never merge.
    memory.reset()
    snap = memory.update(
        t_now=0.5,
        lidar_points=[[0.40, 0.10, 0.5]],
        camera_points=[[0.40, 0.10]],
        camera_timestamp=0.5,
    )
    assert len(snap.xy) == 2, f"obstacle and boundary merged across buffers: {snap.xy}"
    assert sorted(snap.tags.tolist()) == [
        TAG_OBSTACLE,
        TAG_BOUNDARY,
    ], f"unexpected tags: {snap.tags}"


def _check_camera_frame_deduplication() -> None:
    """Verify repeating camera_timestamp does not re-ingest or refresh boundary points."""
    memory = ObstacleMemory(ObstacleMemoryConfig(memory_max_range_m=1.0))
    memory.update(1.0, camera_points=[[0.4, 0.0]], camera_timestamp=1.0)

    # Same timestamp with shifted coordinate must be ignored.
    snap = memory.update(2.0, camera_points=[[0.6, 0.0]], camera_timestamp=1.0)
    assert np.allclose(
        snap.xy, [[0.4, 0.0]], atol=1e-9
    ), f"duplicate camera frame ingested: {snap.xy}"
    assert np.allclose(
        snap.timestamps, [1.0], atol=1e-9
    ), f"duplicate camera frame refreshed t: {snap.timestamps}"


def _check_decay_refresh_and_split_caps() -> None:
    """Verify time decay, age reset on merge, oldest-first capping, and independent caps."""
    memory = ObstacleMemory(
        ObstacleMemoryConfig(t_decay_s=4.5, r_merge_m=0.02, memory_max_range_m=1.0)
    )
    memory.update(0.0, lidar_points=[[0.30, 0.0, 0.0], [0.50, 0.0, 0.0]])

    # Refresh the first point at t=3.0; leave the second point untouched.
    memory.update(3.0, lidar_points=[[0.305, 0.0, 3.0]])

    # At t=4.6 the untouched point (age 4.6 > 4.5) expires; the refreshed one (age 1.6) survives.
    snap = memory.update(4.6)
    assert len(snap.xy) == 1, f"expected only refreshed point to survive, got {snap.xy}"
    assert np.allclose(snap.xy, [[0.305, 0.0]], atol=1e-9)

    # Oldest-first capping even when index 0 was refreshed in place.
    capped = ObstacleMemory(
        ObstacleMemoryConfig(
            max_obstacle_points=3,
            max_boundary_points=2,
            r_merge_m=0.01,
            memory_max_range_m=1.0,
        )
    )
    capped.update(
        0.0, lidar_points=[[0.10, 0.0, 0.0], [0.20, 0.0, 0.1], [0.30, 0.0, 0.2]]
    )
    capped.update(0.3, lidar_points=[[0.10, 0.0, 0.3]])  # Refresh index 0 in place
    snap = capped.update(
        0.4, lidar_points=[[0.40, 0.0, 0.4]]
    )  # 4th point -> must evict t=0.1 (x=0.20)
    obs_x = sorted(snap.xy[:, 0].round(3).tolist())
    assert obs_x == [
        0.1,
        0.3,
        0.4,
    ], f"oldest timestamp was not evicted: x={obs_x}, t={snap.timestamps}"

    # Filling the boundary buffer past its cap must never evict obstacle points.
    many_tape = [[0.10 + 0.05 * i, 0.20] for i in range(6)]
    snap = capped.update(0.5, camera_points=many_tape, camera_timestamp=0.5)
    assert (
        int(np.sum(snap.tags == TAG_OBSTACLE)) == 3
    ), "boundary overflow evicted obstacle points"
    assert int(np.sum(snap.tags == TAG_BOUNDARY)) == 2, "boundary cap was not enforced"


def _check_immutability_reset_and_empty_inputs() -> None:
    """Verify read-only snapshot arrays, full reset(), and graceful empty/None handling."""
    memory = ObstacleMemory(ObstacleMemoryConfig(memory_max_range_m=1.0))
    snap = memory.update(
        t_now=1.0,
        odom_pose=OdomPose(0.0, 0.0, 0.0, 1.0),
        lidar_points=[[0.4, 0.0, 1.0]],
        camera_points=[[0.5, 0.1]],
        camera_timestamp=1.0,
    )
    assert memory.get_active_points() is snap
    for name, arr in (
        ("xy", snap.xy),
        ("timestamps", snap.timestamps),
        ("tags", snap.tags),
    ):
        assert arr.flags.writeable is False, f"snapshot.{name} is writeable"
        try:
            arr[0] = 0
        except ValueError:
            pass
        else:
            raise AssertionError(f"writing to snapshot.{name} did not raise ValueError")

    # reset() clears both buffers plus saved odometry pose and last camera timestamp.
    memory.reset()
    empty_snap = memory.get_active_points()
    assert (
        len(empty_snap.xy) == 0
        and len(empty_snap.timestamps) == 0
        and len(empty_snap.tags) == 0
    )

    # Same camera_timestamp (1.0) must be accepted again after reset(), and the first
    # post-reset odom pose must be saved without shifting newly added points.
    snap = memory.update(
        t_now=2.0,
        odom_pose=OdomPose(5.0, 5.0, 1.2, 2.0),
        camera_points=[[0.5, 0.1]],
        camera_timestamp=1.0,
    )
    assert np.allclose(
        snap.xy, [[0.5, 0.1]], atol=1e-9
    ), f"reset() did not clear odom/camera state: {snap.xy}"

    # None and empty inputs must never raise.
    memory.reset()
    snap = memory.update(
        t_now=3.0,
        odom_pose=None,
        lidar_points=None,
        camera_points=None,
        camera_timestamp=None,
    )
    assert snap.xy.shape == (0, 2)
    snap = memory.update(
        t_now=3.1,
        odom_pose=None,
        lidar_points=[],
        camera_points=np.empty((0, 2)),
        camera_timestamp=3.1,
    )
    assert snap.xy.shape == (0, 2)


def run_unit_checks() -> None:
    """Run all deterministic automated logic checks against obstacle_memory.py."""
    checks = [
        (
            "Odometry transform signs & yaw wrapping",
            _check_odometry_transforms_and_wrapping,
        ),
        ("Entry range gate & NaN rejection", _check_range_gate_and_nan_rejection),
        (
            "Spatial deduplication (r_merge_m) & buffer isolation",
            _check_deduplication_and_buffer_isolation,
        ),
        ("Camera frame deduplication", _check_camera_frame_deduplication),
        (
            "Time decay (t_decay_s) & oldest-first split caps",
            _check_decay_refresh_and_split_caps,
        ),
        (
            "Immutability, reset(), and empty inputs",
            _check_immutability_reset_and_empty_inputs,
        ),
    ]
    for label, check_fn in checks:
        check_fn()
        print(f"PASS: {label}")


# ============================================================================
# Synthetic Arena & Sensor Simulator Helpers
# ============================================================================


def world_to_body(world_xy: np.ndarray, pose: OdomPose) -> np.ndarray:
    """Transform (N, 2) static world points [m] into the robot's body frame (+X fwd, +Y left)."""
    dx = world_xy[:, 0] - pose.x
    dy = world_xy[:, 1] - pose.y
    cos_yaw = math.cos(pose.yaw)
    sin_yaw = math.sin(pose.yaw)
    body_x = cos_yaw * dx + sin_yaw * dy
    body_y = -sin_yaw * dx + cos_yaw * dy
    return np.column_stack((body_x, body_y))


def _segments_world_to_body(segments_world: np.ndarray, pose: OdomPose) -> np.ndarray:
    """Transform (K, 2, 2) world wall segments [m] into the robot's body frame."""
    flat = world_to_body(segments_world.reshape(-1, 2), pose)
    return flat.reshape(-1, 2, 2)


def _ray_hit_distance(
    ray_x: float, ray_y: float, seg_a: np.ndarray, seg_b: np.ndarray
) -> Optional[float]:
    """Return smallest positive t where ray t*(ray_x, ray_y) hits any segment [seg_a, seg_b]."""
    seg_d = seg_b - seg_a
    denom = ray_x * seg_d[:, 1] - ray_y * seg_d[:, 0]
    non_parallel = np.abs(denom) > 1e-12
    if not np.any(non_parallel):
        return None

    a = seg_a[non_parallel]
    d = seg_d[non_parallel]
    den = denom[non_parallel]

    t = (a[:, 0] * d[:, 1] - a[:, 1] * d[:, 0]) / den
    u = (a[:, 0] * ray_y - a[:, 1] * ray_x) / den
    hits = (t > 1e-9) & (u >= -1e-9) & (u <= 1.0 + 1e-9)
    if not np.any(hits):
        return None
    return float(np.min(t[hits]))


def make_arena() -> Tuple[np.ndarray, np.ndarray]:
    """Build a static arena: one solid 20x20 cm obstacle box and two red tape lines.

    Returns (obstacle_segments_world, boundary_world_xy):
      obstacle_segments_world: (K, 2, 2) solid wall segments [[x1, y1], [x2, y2]] [m]
      boundary_world_xy:       (M, 2) floor-tape sample points [x, y] [m]
    """
    # Solid 20x20 cm obstacle box in the front-left quadrant: x in [0.50, 0.70], y in [0.15, 0.35].
    # All 4 walls are modeled so back faces are naturally occluded by the closer facing walls.
    c0, c1, c2, c3 = (0.50, 0.15), (0.50, 0.35), (0.70, 0.35), (0.70, 0.15)
    obstacle_segments_world = np.array(
        [[c0, c1], [c1, c2], [c2, c3], [c3, c0]], dtype=np.float64
    )

    # Red boundary tape: front line at x = 0.75 m and left line at y = 0.60 m.
    front_tape_y = np.linspace(-0.60, 0.60, 49)
    front_tape = np.column_stack((np.full_like(front_tape_y, 0.75), front_tape_y))
    left_tape_x = np.linspace(-0.40, 0.75, 47)
    left_tape = np.column_stack((left_tape_x, np.full_like(left_tape_x, 0.60)))
    boundary_world_xy = np.vstack((front_tape, left_tape))

    return obstacle_segments_world, boundary_world_xy


def simulate_lidar(
    obstacle_segments_world: np.ndarray, pose: OdomPose, t_now: float
) -> np.ndarray:
    """Raycast a +/-90 deg sweeping LiDAR returning only closest unobstructed hits (N, 3) [x, y, t]."""
    segs_body = _segments_world_to_body(obstacle_segments_world, pose)
    seg_a, seg_b = segs_body[:, 0, :], segs_body[:, 1, :]

    # Emit LIDAR_RAYS_PER_TICK evenly spaced pulses over the current tick (~60 Hz TF-Luna).
    if t_now <= 0.0:
        ray_times = [0.0]
    else:
        t_start = t_now - LOOP_DT_S
        ray_times = [
            t_start + (i + 1) * (LOOP_DT_S / LIDAR_RAYS_PER_TICK)
            for i in range(LIDAR_RAYS_PER_TICK)
        ]

    hits = []
    for t_ray in ray_times:
        beam_angle = (math.pi / 2.0) * math.sin(
            2.0 * math.pi * t_ray / LIDAR_SWEEP_PERIOD_S
        )
        dir_x = math.cos(beam_angle)
        dir_y = math.sin(beam_angle)
        hit_r = _ray_hit_distance(dir_x, dir_y, seg_a, seg_b)
        if hit_r is not None and LIDAR_MIN_RANGE_M <= hit_r <= LIDAR_MAX_RANGE_M:
            hits.append((hit_r * dir_x, hit_r * dir_y, t_ray))

    if not hits:
        return np.empty((0, 3), dtype=np.float64)
    return np.asarray(hits, dtype=np.float64)


def simulate_camera(
    boundary_world_xy: np.ndarray, obstacle_segments_world: np.ndarray, pose: OdomPose
) -> np.ndarray:
    """Simulate camera red-tape points within +/-35 deg FOV, excluding points occluded by obstacles."""
    body_xy = world_to_body(boundary_world_xy, pose)
    ranges = np.hypot(body_xy[:, 0], body_xy[:, 1])
    bearings = np.abs(np.arctan2(body_xy[:, 1], body_xy[:, 0]))

    vis_mask = (
        (ranges >= CAMERA_MIN_RANGE_M)
        & (ranges <= CAMERA_MAX_RANGE_M)
        & (bearings <= CAMERA_HALF_FOV_RAD)
    )
    candidates = body_xy[vis_mask]
    if len(candidates) == 0:
        return candidates

    segs_body = _segments_world_to_body(obstacle_segments_world, pose)
    seg_a, seg_b = segs_body[:, 0, :], segs_body[:, 1, :]

    unobstructed = []
    for pt in candidates:
        # Ray t * pt reaches pt at t = 1; any obstacle hit with 0 < t < 1 blocks line of sight.
        hit_t = _ray_hit_distance(float(pt[0]), float(pt[1]), seg_a, seg_b)
        if hit_t is None or hit_t >= 1.0 - 1e-6:
            unobstructed.append(pt)

    if not unobstructed:
        return np.empty((0, 2), dtype=np.float64)
    return np.asarray(unobstructed, dtype=np.float64)


# ============================================================================
# Live Visual Simulation
# ============================================================================


def _phase_for_time(t_sim: float) -> Tuple[int, str]:
    """Return (phase_index, description) for the given simulation time [s]."""
    if t_sim <= PHASE1_END_S:
        return 1, "Phase 1 (0.0-4.0 s): Stationary scan (LiDAR + Camera ON)"
    if t_sim <= PHASE2_END_S:
        return 2, "Phase 2 (4.0-8.0 s): Walking forward +0.20 m at 0.05 m/s"
    if t_sim <= PHASE3_END_S:
        return 3, "Phase 3 (8.0-14.0 s): Turning left +90 deg in place at 15 deg/s"
    return 4, "Phase 4 (14.0-20.0 s): Sensors OFF (decay & empty-plot check)"


def run_visual_simulation() -> None:
    """Run the 20 Hz, 4-phase synthetic arena demo in PointCloudVisualizer."""
    cfg = ObstacleMemoryConfig()
    memory = ObstacleMemory(cfg)
    viz = PointCloudVisualizer(max_range_m=cfg.memory_max_range_m)
    obstacle_segments_world, boundary_world_xy = make_arena()

    x, y, yaw = 0.0, 0.0, 0.0
    last_phase = 0
    latest_cam_pts: Optional[np.ndarray] = None
    latest_cam_t: Optional[float] = None

    total_steps = int(round(PHASE4_END_S / LOOP_DT_S)) + 1
    next_wall_t = time.monotonic()

    try:
        for step in range(total_steps):
            if not viz.is_open():
                print("Window closed by user; stopping simulation.")
                break

            t_sim = round(step * LOOP_DT_S, 6)
            phase, phase_msg = _phase_for_time(t_sim)
            if phase != last_phase:
                print(phase_msg)
                last_phase = phase

            # Advance synthetic odometry according to the active phase.
            if phase == 2:
                x += FORWARD_SPEED_M_S * LOOP_DT_S * math.cos(yaw)
                y += FORWARD_SPEED_M_S * LOOP_DT_S * math.sin(yaw)
            elif phase == 3:
                yaw += TURN_RATE_RAD_S * LOOP_DT_S

            pose = OdomPose(x=x, y=y, yaw=yaw, timestamp=t_sim)

            # Sensors active in Phases 1-3; switched OFF in Phase 4.
            if phase <= 3:
                lidar_pts: Optional[np.ndarray] = simulate_lidar(
                    obstacle_segments_world, pose, t_sim
                )
                if step % CAMERA_PERIOD_TICKS == 0:
                    latest_cam_pts = simulate_camera(
                        boundary_world_xy, obstacle_segments_world, pose
                    )
                    latest_cam_t = t_sim
                cam_pts, cam_t = latest_cam_pts, latest_cam_t
            else:
                lidar_pts, cam_pts, cam_t = None, None, None

            snapshot: MemorySnapshot = memory.update(
                t_now=t_sim,
                odom_pose=pose,
                lidar_points=lidar_pts,
                camera_points=cam_pts,
                camera_timestamp=cam_t,
            )
            viz.update(snapshot)

            next_wall_t += LOOP_DT_S
            remaining = next_wall_t - time.monotonic()
            if remaining > 0.0:
                time.sleep(remaining)
            else:
                next_wall_t = time.monotonic()

        if viz.is_open():
            print("Simulation complete. Close the window to exit.")
            while viz.is_open():
                viz.update(memory.get_active_points())
                time.sleep(LOOP_DT_S)
    except KeyboardInterrupt:
        pass
    finally:
        # Confirm close() and a subsequent update() on a closed viewer are safe no-ops.
        viz.close()
        viz.update(memory.get_active_points())


# ============================================================================
# Main Entry Point
# ============================================================================

if __name__ == "__main__":
    run_unit_checks()
    run_visual_simulation()
