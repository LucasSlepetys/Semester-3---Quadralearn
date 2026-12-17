"""Persistent Raspberry Pi coordinator, telemetry, teleop, and HTTP command runtime."""

from __future__ import annotations

import argparse
import dataclasses
import logging
import math
import queue
import sys
import threading
import time
from collections.abc import Callable, Sequence
from typing import Any

try:
    from rpi.config import RobotConfig
    from rpi.coordinator.runtime_monitor import OperationLog, OperatorWatch, SearchChecks
    from rpi.contracts import (
        PointTag, PointCloud, GoalObservation, MotionCommand, OdomPose,
        SystemEvent,
        SystemState,
        SystemStatus,
        TaskRequest,
    )
    from rpi.coordinator import (
        AutonomousSearchTask,
        BaseTask,
        ManualGoalTask,
        ManualTeleopTask,
        SensorSnapshot,
        SequenceTask,
        SystemCoordinator,
        build_routine_steps,
    )
    from rpi.esp32_comm.esp32_interface import Esp32Interface
    from rpi.navigation import AutonomousNavigator, NavigationConfig
    from rpi.pc_comm import CommandServer, RPiTeleopReceiver, RPiWifiSender
    from rpi.pc_comm.teleop_receiver import trot_teleop_limits
    from rpi.point_memory.point_cloud_memory import ObstacleMemory
except ImportError:
    from config import RobotConfig
    from coordinator.runtime_monitor import OperationLog, OperatorWatch, SearchChecks  # pyright: ignore[reportMissingImports]
    from contracts import (
        PointTag, PointCloud, GoalObservation, MotionCommand, OdomPose,
        SystemEvent,
        SystemState,
        SystemStatus,
        TaskRequest,
    )  # pyright: ignore[reportMissingImports]
    from coordinator import (  # pyright: ignore[reportMissingImports]
        AutonomousSearchTask,
        BaseTask,
        ManualGoalTask,
        ManualTeleopTask,
        SensorSnapshot,
        SequenceTask,
        SystemCoordinator,
        build_routine_steps,
    )
    from esp32_comm.esp32_interface import (
        Esp32Interface,
    )  # pyright: ignore[reportMissingImports]
    from navigation import (
        AutonomousNavigator,
        NavigationConfig,
    )  # pyright: ignore[reportMissingImports]
    from pc_comm import (
        CommandServer,
        RPiTeleopReceiver,
        RPiWifiSender,
    )  # pyright: ignore[reportMissingImports]
    from pc_comm.teleop_receiver import trot_teleop_limits
    from point_memory.point_cloud_memory import (
        ObstacleMemory,
    )  # pyright: ignore[reportMissingImports]

CameraInterface: Any = None
_camera_import_error = ""
for _mod in ("rpi.sensors.camera_interface", "sensors.camera_interface"):
    try:
        CameraInterface = __import__(_mod, fromlist=["CameraInterface"]).CameraInterface
        break
    except ImportError as exc:
        _camera_import_error = _camera_import_error or str(exc)

_LOGGER = logging.getLogger(__name__)
_PWM_PROMPT = (
    "Robot paused in place (PWM still ON). Place robot on stand and press [Enter] "
    "to disable PWM (or press Ctrl+C / type 'n' to exit keeping PWM ON): "
)
__all__ = ["main", "parse_args", "run"]


def parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
    """Parse high-level CLI flags backed by RobotConfig defaults."""
    cfg = RobotConfig()
    bool_act = argparse.BooleanOptionalAction
    p = argparse.ArgumentParser(
        description="Run the persistent RPi SystemCoordinator runtime."
    )
    p.add_argument(
        "--pc-ip",
        type=str,
        default=cfg.telemetry.pc_ip if cfg.telemetry else "172.20.10.10",
    )
    p.add_argument(
        "--telemetry-port",
        type=int,
        default=cfg.telemetry.port if cfg.telemetry else 5005,
    )
    p.add_argument("--enable-telemetry", action=bool_act, default=cfg.enable_telemetry)
    p.add_argument(
        "--teleop-port",
        type=int,
        nargs="?",
        const=cfg.teleop_receiver.port,
        default=cfg.teleop_receiver.port,
    )
    p.add_argument("--enable-teleop", action=bool_act, default=cfg.enable_teleop)
    p.add_argument("--cmd-port", type=int, default=cfg.cmd_port)
    p.add_argument(
        "--enable-cmd-server", action=bool_act, default=cfg.enable_cmd_server
    )
    p.add_argument(
        "--esp32-port", type=str, nargs="?", const=cfg.esp32_port, default=None
    )
    p.add_argument("--enable-luna", action=bool_act, default=None)
    p.add_argument(
        "--enable-odometry",
        "--odometry-shifting",
        dest="enable_odometry",
        action=bool_act,
        default=cfg.esp32.enable_odometry,
    )
    p.add_argument(
        "--enable-yaw-comp",
        action=bool_act,
        default=cfg.navigation.enable_yaw_compensation,
    )
    p.add_argument(
        "--avoidance-mode",
        choices=("phase1", "phase2"),
        default=f"phase{cfg.navigation.avoidance_phase}",
    )
    p.add_argument(
        "--avoidance-phase",
        "--phase",
        dest="avoidance_phase",
        type=int,
        choices=(1, 2),
        default=None,
        help=argparse.SUPPRESS,
    )
    p.add_argument(
        "--initial-mode",
        choices=("idle", "autonomous", "manual_goal", "teleop"),
        default=cfg.initial_mode,
    )
    p.add_argument("--goal-distance-m", type=float, default=0.0)
    p.add_argument("--goal-angle-deg", type=float, default=0.0)
    p.add_argument("--goal-duration-s", type=float, default=None)
    p.add_argument("--goal-closed-loop", action=bool_act, default=False)
    p.add_argument("--dry-run", action=bool_act, default=cfg.dry_run)
    p.add_argument("--hz", type=float, default=cfg.loop_hz)
    a = p.parse_args(argv)
    if a.avoidance_phase is not None:
        a.avoidance_mode = f"phase{a.avoidance_phase}"
    a.pc_ip = (a.pc_ip or "").strip()
    if a.enable_telemetry and not a.pc_ip:
        p.error("--pc-ip must not be empty when telemetry is enabled")
    if a.esp32_port is not None:
        a.esp32_port = a.esp32_port.strip()
        if not a.esp32_port:
            p.error("--esp32-port must not be empty")
    if a.initial_mode == "autonomous" and a.avoidance_mode == "phase2" and not a.enable_odometry:
        p.error("Phase 2 requires --enable-odometry")
    if a.enable_luna is None:
        a.enable_luna = a.esp32_port is not None
    if a.enable_luna and a.esp32_port is None:
        p.error("--enable-luna requires --esp32-port")
    for flag, en, val in (
        ("--telemetry-port", a.enable_telemetry, a.telemetry_port),
        ("--teleop-port", a.enable_teleop, a.teleop_port),
        ("--cmd-port", a.enable_cmd_server, a.cmd_port),
    ):
        if en and not (1 <= val <= 65535):
            p.error(f"{flag} must be between 1 and 65535")
    if not (
        math.isfinite(a.hz)
        and a.hz > 0.0
        and math.isfinite(a.goal_distance_m)
        and math.isfinite(a.goal_angle_deg)
    ):
        p.error("--hz must be > 0 and numeric goal arguments must be finite")
    if a.goal_duration_s is not None and not (
        math.isfinite(a.goal_duration_s) and a.goal_duration_s > 0.0
    ):
        p.error("--goal-duration-s must be finite and > 0")
    if not a.enable_teleop and a.initial_mode == "teleop":
        p.error("--initial-mode teleop requires --enable-teleop")
    return a


def _initial_request(
    mode: str, dist_m: float, angle_deg: float, dur_s: float | None, closed_loop: bool
) -> TaskRequest | None:
    if mode == "idle":
        return None
    if mode == "autonomous":
        return TaskRequest.start(SystemState.AUTONOMOUS_SEARCH)
    if mode == "teleop":
        return TaskRequest.start(SystemState.MANUAL_TELEOP)
    if mode == "manual_goal":
        return TaskRequest.start(
            SystemState.MANUAL_GOAL,
            distance_m=dist_m,
            angle_rad=math.radians(angle_deg),
            duration_s=dur_s,
            use_odometry=closed_loop,
        )
    raise ValueError(f"Unsupported initial_mode: {mode!r}")


def _sync_luna_sweep_state(
    esp32: Esp32Interface | None,
    enable_luna: bool,
    prev_state: SystemState,
    curr_state: SystemState,
) -> str:
    if esp32 is None or not enable_luna or prev_state == curr_state:
        return ""
    if curr_state == SystemState.AUTONOMOUS_SEARCH:
        ok, code = esp32.request_luna_start_sweep()
        if not ok:
            _LOGGER.warning("Failed to start TF-Luna sweep: %s", code)
            return f"TF-Luna start failed. {code}"
    elif prev_state == SystemState.AUTONOMOUS_SEARCH:
        ok, code = esp32.request_luna_stop_sweep()
        if not ok:
            _LOGGER.warning("Failed to stop TF-Luna sweep: %s", code)
            return f"TF-Luna stop failed. {code}"
    return ""


def _reconfigure_nav(nav: AutonomousNavigator, cfg: NavigationConfig) -> None:
    try:
        nav.reconfigure(
            avoidance_phase=cfg.avoidance_phase,
            enable_yaw_compensation=cfg.enable_yaw_compensation,
        )
    except TypeError:
        nav.reconfigure(cfg)  # type: ignore[call-arg]


def run(
    pc_ip: str | None = None,
    telemetry_port: int | None = None,
    enable_telemetry: bool | None = None,
    teleop_port: int | None = None,
    enable_teleop: bool | None = None,
    cmd_port: int | None = None,
    enable_cmd_server: bool | None = None,
    esp32_port: str | None = None,
    enable_luna: bool | None = None,
    enable_odometry: bool | None = None,
    enable_yaw_comp: bool | None = None,
    avoidance_mode: str | None = None,
    initial_mode: str | None = None,
    goal_distance_m: float = 0.0,
    goal_angle_deg: float = 0.0,
    goal_duration_s: float | None = None,
    goal_closed_loop: bool = False,
    dry_run: bool | None = None,
    hz: float | None = None,
    cmd_bind_ip: str | None = None,
    config: RobotConfig | None = None,
) -> None:
    """Bootstrap hardware interfaces and run the persistent SystemCoordinator loop."""
    b = config or RobotConfig()
    events = OperationLog()
    checks = SearchChecks()
    operator_watch = OperatorWatch(b.operator_timeout_s)
    camera_failure = ""
    sweep_error = ""
    selected_gait: str | None = None
    armed = threading.Event()
    stopping = threading.Event()
    previous_cmd: MotionCommand | None = None
    sensor_view: dict[str, Any] = {}
    pan_range = None
    session_id = time.monotonic_ns()
    use_hz = b.loop_hz if hz is None else float(hz)
    use_dry = b.dry_run if dry_run is None else bool(dry_run)
    use_mode = b.initial_mode if initial_mode is None else initial_mode
    use_telem = (
        b.enable_telemetry if enable_telemetry is None else bool(enable_telemetry)
    )
    use_teleop = b.enable_teleop if enable_teleop is None else bool(enable_teleop)
    use_srv = (
        b.enable_cmd_server if enable_cmd_server is None else bool(enable_cmd_server)
    )
    use_luna = b.esp32.enable_luna if enable_luna is None else bool(enable_luna)
    use_odom = (
        b.esp32.enable_odometry if enable_odometry is None else bool(enable_odometry)
    )
    use_yaw = (
        b.navigation.enable_yaw_compensation
        if enable_yaw_comp is None
        else bool(enable_yaw_comp)
    )
    phase = (
        b.navigation.avoidance_phase
        if avoidance_mode is None
        else (1 if avoidance_mode == "phase1" else 2)
    )
    esp32_port = esp32_port.strip() if esp32_port is not None else None
    if use_luna and not esp32_port:
        raise ValueError("enable_luna=True requires a non-empty esp32_port")

    nav_box = [
        dataclasses.replace(
            b.navigation,
            avoidance_phase=phase,
            odometry_shifting=use_odom,
            enable_yaw_compensation=use_yaw,
        )
    ]
    goal_cfg = dataclasses.replace(b.manual_goal, enable_yaw_compensation=use_yaw)
    memory, navigator = ObstacleMemory(
        dataclasses.replace(b.memory, odometry_shifting=use_odom)
    ), AutonomousNavigator(nav_box[0])
    sender = (
        RPiWifiSender(
            dataclasses.replace(
                b.telemetry,
                pc_ip=pc_ip or b.telemetry.pc_ip,
                port=telemetry_port or b.telemetry.port,
            )
        )
        if use_telem and b.telemetry
        else None
    )
    esp32 = (
        Esp32Interface.from_port(
            esp32_port,
            baud=b.esp32_baud,
            config=dataclasses.replace(
                b.esp32, enable_odometry=use_odom, enable_luna=use_luna
            ),
        )
        if esp32_port
        else None
    )
    cam = None
    manual_task = ManualGoalTask(config=goal_cfg)
    sequence_task = SequenceTask(manual_goal_config=goal_cfg)
    tasks: dict[SystemState, BaseTask] = {
        SystemState.AUTONOMOUS_SEARCH: AutonomousSearchTask(
            memory=memory, navigator=navigator, sensor_grace_s=b.sensor_grace_s
        ),
        SystemState.MANUAL_GOAL: manual_task,
        SystemState.SEQUENCE: sequence_task,
    }
    teleop_task = None
    teleop_percent = 100
    gait_lock = threading.RLock()
    if use_teleop:
        teleop_task = ManualTeleopTask(
            receiver=RPiTeleopReceiver(
                dataclasses.replace(
                    b.teleop_receiver, port=teleop_port or b.teleop_receiver.port
                )
            ),
            config=b.teleop,
        )
        tasks[SystemState.MANUAL_TELEOP] = teleop_task

    def deliver(cmd: MotionCommand) -> None:
        if esp32 is not None and not use_dry:
            if stopping.is_set() or (selected_gait is not None and not armed.is_set()):
                cmd = MotionCommand(timestamp=cmd.timestamp, source="COORDINATOR")
            esp32.send_motion_command(cmd)

    coordinator = SystemCoordinator(
        tasks=tasks,
        telemetry_sender=sender,
        locomotion_sink=(
            None if (use_dry or esp32 is None) else deliver
        ),
    )
    req_q: queue.Queue[
        tuple[
            TaskRequest, Callable[[], None] | None, threading.Event, list[SystemStatus]
        ]
    ] = queue.Queue()
    cam_active = False

    def submit_req(
        req: TaskRequest,
        pre_hook: Callable[[], None] | None = None,
        timeout_s: float = 2.5,
    ) -> SystemStatus | None:
        done, out = threading.Event(), []
        req_q.put((req, pre_hook, done, out))
        if done.wait(timeout=timeout_s) and out:
            return out[0]
        if req.target_state is not None:
            done.set()  # Expired starts must never run later. Keep queued stops.
        return None

    def get_status() -> dict[str, Any]:
        st = coordinator.status
        lp = (
            esp32.get_locomotion_status()
            if esp32 and hasattr(esp32, "get_locomotion_status")
            else None
        )
        loco, odom, cur = (
            (lp[0] if lp else {}),
            (esp32.get_odom() if esp32 else None),
            nav_box[0],
        )
        try:
            nav_dbg: dict[str, Any] = dict(navigator.get_debug_state())
            cloud = memory.get_active_points()
            tags = cloud.tags
            if cur.avoidance_phase == 2:
                nav_dbg["pan_deg"] = pan_range
            nav_dbg["obs_count"] = int((tags == PointTag.OBSTACLE).sum())
            nav_dbg["bnd_count"] = int((tags == PointTag.BOUNDARY).sum())
        except Exception:
            _LOGGER.warning("Failed to collect nav_debug", exc_info=True)
            nav_dbg = {}
        return {
            "session": session_id,
            "events": events.snapshot(),
            "state": st.state.value,
            "event": st.event.value,
            "nav_state": st.nav_state.value if st.nav_state else None,
            "message": st.message,
            "esp32": {
                "connected": bool(esp32 and esp32.is_healthy),
                "healthy": bool(esp32 and esp32.is_healthy),
                "locomotion_state": loco.get("state"),
                "prepared": loco.get("prepared"),
                "floor_confirmed": loco.get("floor_confirmed"),
                "start_active": loco.get("start_active"),
                "gait": selected_gait or loco.get("gait"),
                "reported_gait": loco.get("gait"),
                "status_age_s": round(lp[1], 3) if lp else None,
                "requested_motion": loco.get("requested_motion"),
                "applied_motion": loco.get("applied_motion"),
                "problems": loco.get("problem", []),
                "teleop_percent": teleop_percent,
                "trot": loco.get("trot"),
                "fault": next((p.get("code") for p in (loco.get("problem") or [])
                               if p.get("severity") == "FAULT"), None),
                "motion_error": getattr(esp32, "last_motion_error", None),
                "ready_for_start": loco.get("ready_for_start"),
                "pwm_state": loco.get("pwm_state"),
                "last_error": getattr(esp32, "last_error", None) if esp32 else None,
            },
            "sensors": {
                "imu": bool(
                    esp32 and hasattr(esp32, "get_imu") and esp32.get_imu() is not None
                ),
                "odom": odom is not None,
                "camera": cam_active,
                **sensor_view,
                "luna": bool(
                    esp32 and use_luna and esp32.get_lidar_cloud() is not None
                ),
            },
            "odom": {"x": odom.x, "y": odom.y, "yaw": odom.yaw} if odom else None,
            "config": {
                "avoidance_mode": f"phase{cur.avoidance_phase}",
                "max_forward_m_s": cur.max_forward_m_s,
                "max_turn_rad_s": cur.max_turn_rad_s,
                "yaw_comp": cur.enable_yaw_compensation,
                "enable_luna": use_luna,
                "dry_run": use_dry,
            },
            "nav_debug": nav_dbg,
        }

    def _task_reply(st: SystemStatus | None) -> tuple[bool, str, str, dict[str, Any]]:
        if st is None:
            return (False, "TIMEOUT", "Coordinator timed out", get_status())
        if st.event in (SystemEvent.REJECTED, SystemEvent.FAULT):
            return False, st.event.value, st.message, get_status()
        return True, "OK", st.message or st.event.value, get_status()

    def handle_cmd(
        cmd: str, params: dict[str, Any]
    ) -> tuple[bool, str, str, dict[str, Any]]:
        nonlocal teleop_percent, selected_gait
        if cmd == "get_status":
            operator_watch.poll(params.get("operator_session"), time.monotonic())
            snapshot = get_status()
            if params.get("include_map") is True and sender is not None:
                snapshot["map"] = sender.latest_payload
            return (True, "OK", "Status", snapshot)
        if use_dry and cmd in ("start", "prepare", "confirm_on_floor", "odom_reset", "start_phase1", "start_phase2",
                               "luna_start_sweep", "luna_stop_sweep", "luna_set_angle"):
            return False, "DRY_RUN", "Dry run. No actuator command sent", get_status()
        if cmd in ("start_teleop", "start_autonomous", "start_manual_goal", "run_routine", "start_phase1", "start_phase2"):
            if stopping.is_set():
                return False, "STOPPING", "Wait for STOP to finish", get_status()
            if not use_dry and (esp32 is None or not esp32.is_healthy):
                return False, "NO_ESP32", "Check --esp32-port and the serial connection", get_status()
            if cmd in ("start_autonomous", "start_phase1", "start_phase2"):
                phase_two = cmd == "start_phase2" or (
                    cmd == "start_autonomous" and
                    params.get("avoidance_mode", f"phase{nav_box[0].avoidance_phase}") == "phase2")
                if phase_two and not use_odom:
                    return False, "NO_ODOMETRY", "Phase 2 requires --enable-odometry", get_status()
                if not cam_active:
                    return False, "CAMERA_ERROR", camera_failure, get_status()
                if not use_luna and not use_dry:
                    return False, "NO_LUNA", "Restart Pi with --esp32-port --enable-luna", get_status()
            if cmd in ("start_phase1", "start_phase2"):
                if coordinator.state != SystemState.IDLE:
                    return False, "TASK_ACTIVE", "Stop the current task first", get_status()
                ok, code, message, snapshot = handle_cmd("start", {})
                if not ok:
                    return ok, code, message, snapshot
                cmd, params = "start_autonomous", {"avoidance_mode": cmd.removeprefix("start_"),
                                                   "operator_session": params.get("operator_session")}
            if not use_dry and not armed.is_set():
                return False, "NOT_STARTED", "Use prepare, floor and start before requesting a task", get_status()
        if cmd in ("luna_start_sweep", "luna_stop_sweep", "luna_set_angle", "odom_reset") and (
                coordinator.state == SystemState.AUTONOMOUS_SEARCH):
            return False, "TASK_ACTIVE", "Stop the search before changing its sensors", get_status()
        if cmd == "stop":
            cmd = "home_stop"
        if cmd == "select_gait":
            gait = params.get("gait")
            if gait not in ("crawl", "trot") or set(params) - {"gait", "percent"}:
                return (False, "BAD_PARAMS", "Use gait crawl or gait trot [1-100]", get_status())
            if "percent" in params and (gait != "trot" or type(params["percent"]) is not int
                                        or not 1 <= params["percent"] <= 100):
                return (False, "BAD_PARAMS", "Only trot accepts a percentage, 1-100", get_status())
            if esp32 is None or use_dry:
                return (False, "NO_ESP32" if esp32 is None else "DRY_RUN",
                        "No gait command sent", get_status())
            with gait_lock:
                if coordinator.state != SystemState.IDLE:
                    return (False, "TASK_ACTIVE", "Stop the task and send stop first", get_status())
                limits, pct = b.teleop, 100
                trot_full = None
                if gait == "trot":
                    try:
                        settings = esp32.trot_settings
                        v, w, pct = trot_teleop_limits(settings, params.get("percent", b.trot_percent))
                        trot_full = settings["forward_m_s"]
                    except ValueError as exc:
                        return (False, "BAD_TROT_SETTINGS", str(exc), get_status())
                    limits = dataclasses.replace(b.teleop, max_forward_m_s=v, max_turn_rad_s=w)
                ok, code = esp32.request_select_gait(gait)
                if not ok:
                    return (False, code, f"{code}. Wait for stop to finish before changing gait.", get_status())
                if teleop_task is not None:
                    teleop_task.config = limits
                teleop_percent, selected_gait = pct, gait
                armed.clear()
                v, w = limits.max_forward_m_s, limits.max_turn_rad_s
                navigator.set_speed_limits(v, w, trot_full_forward_m_s=trot_full)
                nav_box[0] = dataclasses.replace(nav_box[0], max_forward_m_s=v, max_turn_rad_s=w)
                effective = dataclasses.replace(goal_cfg, default_speed_m_s=v, default_turn_rad_s=w,
                                                max_speed_m_s=v, max_turn_rad_s=w)
                manual_task.config = effective
                sequence_task.set_goal_config(effective)
                events.report("gait", f"{gait} {pct}% ({v:.4f} m/s, {w:.4f} rad/s)")
                snapshot = get_status()
                # The UART acknowledgement is newer than periodic status.
                snapshot["esp32"]["gait"] = gait
                return (True, code, f"{gait} selected. WASD and navigation {pct}% "
                        f"({limits.max_forward_m_s:.4f} m/s, {limits.max_turn_rad_s:.4f} rad/s). "
                        "Start is off.", snapshot)
        if cmd in ("pause", "home_stop", "disable_pwm"):
            if cmd == "disable_pwm" and params.get("confirm_supported") is not True:
                return (
                    False,
                    "CONFIRM_REQUIRED",
                    "disable_pwm requires confirm_supported=true",
                    get_status(),
                )
            if cmd != "pause":
                armed.clear()
            submit_req(TaskRequest.stop())
            if esp32 is None:
                return (False, "NO_ESP32", "ESP32 not connected", get_status())
            if use_dry:
                return (True, "DRY_RUN", "Task stopped (dry-run)", get_status())
            ok, code = {
                "pause": esp32.request_pause_in_place,
                "home_stop": esp32.request_stop,
                "disable_pwm": esp32.request_disable_pwm,
            }[cmd]()
            return (ok, code, code, get_status())
        if cmd in (
            "prepare",
            "confirm_on_floor",
            "start",
            "odom_reset",
            "luna_start_sweep",
            "luna_stop_sweep",
            "luna_set_angle",
        ):
            if esp32 is None:
                return (False, "NO_ESP32", "ESP32 not connected", get_status())
            if cmd == "start":
                if coordinator.state != SystemState.IDLE or stopping.is_set():
                    return False, "TASK_ACTIVE", "Stop the active task first", get_status()
                if selected_gait is None:
                    return False, "NO_GAIT", "Select gait trot or gait crawl first", get_status()
                ok, code = esp32.request_set_motion(0.0, 0.0)
                if stopping.is_set():
                    return False, "STOPPING", "Start cancelled by stop", get_status()
                if ok:
                    ok, code = esp32.request_start()
                if ok:
                    armed.set()
                return ok, code, code, get_status()
            if cmd == "luna_set_angle":
                if "angle_rad" not in params:
                    return (False, "BAD_PARAMS", "angle_rad is required", get_status())
                ok, code = esp32.request_luna_set_angle(params["angle_rad"])
            else:
                ok, code = {
                    "prepare": esp32.request_prepare,
                    "confirm_on_floor": esp32.request_confirm_on_floor,
                    "odom_reset": esp32.request_odometry_reset,
                    "luna_start_sweep": esp32.request_luna_start_sweep,
                    "luna_stop_sweep": esp32.request_luna_stop_sweep,
                }[cmd]()
            return (ok, code, code, get_status())
        if cmd == "stop_task":
            submit_req(TaskRequest.stop())
            if esp32 and esp32.is_healthy and not use_dry:
                ok, code = esp32.request_pause_in_place()
                if not ok:
                    return (
                        False,
                        code,
                        f"Task stopped; pause failed: {code}",
                        get_status(),
                    )
            return (True, "OK", "Task stopped", get_status())
        if cmd == "start_teleop":
            with gait_lock:
                return _task_reply(submit_req(TaskRequest.start(SystemState.MANUAL_TELEOP)))
        if cmd == "start_autonomous":
            av, yc = params.get("avoidance_mode"), params.get("yaw_comp")
            if (av is not None and av not in ("phase1", "phase2")) or (
                yc is not None and not isinstance(yc, bool)
            ):
                return (
                    False,
                    "BAD_PARAMS",
                    "Invalid avoidance_mode or yaw_comp",
                    get_status(),
                )

            def _apply() -> None:
                operator_watch.begin(params.get("operator_session"), time.monotonic())
                if av is not None or yc is not None:
                    nc = dataclasses.replace(
                        nav_box[0],
                        avoidance_phase=(
                            (1 if av == "phase1" else 2)
                            if av
                            else nav_box[0].avoidance_phase
                        ),
                        enable_yaw_compensation=(
                            nav_box[0].enable_yaw_compensation if yc is None else yc
                        ),
                    )
                    _reconfigure_nav(navigator, nc)
                    nav_box[0] = nc

            return _task_reply(
                submit_req(
                    TaskRequest.start(SystemState.AUTONOMOUS_SEARCH), pre_hook=_apply
                )
            )
        if cmd in ("start_manual_goal", "run_routine"):
            try:
                if cmd == "start_manual_goal":
                    req = TaskRequest.start(
                        SystemState.MANUAL_GOAL,
                        distance_m=params.get("distance_m", 0.0),
                        angle_rad=params.get("angle_rad", 0.0),
                        duration_s=params.get("duration_s"),
                        use_odometry=params.get("use_odometry", False),
                        use_odom_yaw=params.get("use_odom_yaw"),
                        speed_m_s=params.get("speed_m_s"),
                        turn_rad_s=params.get("turn_rad_s"),
                    )
                elif params.get("name") is not None:
                    rn, cy = str(params["name"]).strip().lower(), params.get("cycles")
                    steps = build_routine_steps(
                        rn,
                        stand_s=params.get("stand_s"),
                        cycles=cy,
                        duration_s=params.get("duration_s"),
                    )
                    rep = params.get(
                        "repeat", 1 if (rn != "r7" or cy is not None) else 10_000
                    )
                    mdur = params.get(
                        "max_duration_s",
                        (params.get("duration_s") or 1800.0) if rn == "r7" else None,
                    )
                    req = TaskRequest.start(
                        SystemState.SEQUENCE,
                        sequence_steps=steps,
                        sequence_repeat=rep,
                        sequence_max_duration_s=mdur,
                    )
                elif "steps" in params:
                    req = TaskRequest.start(
                        SystemState.SEQUENCE,
                        sequence_steps=params["steps"],
                        sequence_repeat=params.get("repeat", 1),
                        sequence_max_duration_s=params.get("max_duration_s"),
                    )
                else:
                    raise ValueError("run_routine requires 'name' or 'steps'")
            except (TypeError, ValueError) as exc:
                return (False, "BAD_PARAMS", str(exc), get_status())
            return _task_reply(submit_req(req))
        return (False, "UNKNOWN_CMD", f"Unknown command: {cmd}", get_status())

    def route_cmd(cmd: str, params: dict[str, Any]) -> tuple[bool, str, str, dict[str, Any]]:
        # Status reads and STOP have independent paths so neither queues behind
        # a long preparation request or a changing gait.
        if cmd in ("stop", "pause", "home_stop", "stop_task", "disable_pwm"):
            if cmd == "disable_pwm" and params.get("confirm_supported") is not True:
                return handle_cmd(cmd, params)
            stopping.set()
            try:
                if esp32 is not None and not use_dry:
                    esp32.send_motion_command(MotionCommand(timestamp=time.monotonic(), source="COORDINATOR"))
                # Serialize the final Stop with any outstanding Start handshake.
                with gait_lock:
                    return handle_cmd(cmd, params)
            finally:
                stopping.clear()
        if cmd in ("start", "start_phase1", "start_phase2", "select_gait", "start_teleop", "start_autonomous",
                   "start_manual_goal", "run_routine"):
            if stopping.is_set():
                return False, "STOPPING", "Wait for STOP to finish", get_status()
            with gait_lock:
                return handle_cmd(cmd, params)
        return handle_cmd(cmd, params)

    cmd_server = (
        CommandServer(
            cmd_bind_ip or b.cmd_bind_ip,
            b.cmd_port if cmd_port is None else cmd_port,
            get_status,
            route_cmd,
        )
        if use_srv
        else None
    )
    pending_req = _initial_request(
        use_mode, goal_distance_m, goal_angle_deg, goal_duration_s, goal_closed_loop
    )
    prev_state, period_s = SystemState.IDLE, 1.0 / use_hz

    try:
        if esp32:
            try:
                esp32.start()
            except Exception as exc:
                events.report("UART", f"Could not connect. {exc}. Check serial and restart the Pi program", error=True)
            if esp32.is_healthy and not use_dry and hasattr(esp32, "request_select_gait"):
                initial = esp32.get_locomotion_status()
                if initial and initial[0].get("start_active") is False:
                    ok, code, message, _ = handle_cmd("select_gait", {"gait": b.default_gait})
                    if not ok:
                        events.report("gait", f"Default gait refused. {code} {message}", error=True)
                else:
                    events.report("gait", "Check status, send stop and select a gait before Start", error=True)
        try:
            if CameraInterface is None:
                raise RuntimeError(_camera_import_error or "Camera interface could not be imported")
            cam = CameraInterface(config=b.camera, imu_provider=esp32.get_tilt_rad if esp32 else None)
            cam.start()
            cam_active = True
        except Exception as exc:
            camera_failure = f"Camera unavailable. {type(exc).__name__} {exc}"
            events.report("camera", camera_failure, error=True)
        if sender:
            sender.connect()
        if cmd_server:
            cmd_server.start()
        events.report("runtime", f"Coordinator ready. Mode {use_mode}, Luna {use_luna}, "
                      f"odometry {use_odom}, dry run {use_dry}")
        last_epoch = None
        phase2_map = False
        while True:
            waiter: tuple[threading.Event, list[SystemStatus]] | None = None
            if pending_req is None:
                try:
                    req, hook, done, out = req_q.get_nowait()
                    if not done.is_set():
                        if hook and coordinator.state == SystemState.IDLE:
                            hook()
                        pending_req, waiter = req, (done, out)
                except queue.Empty:
                    pass
            if cam is not None and cam_active:
                goal_obs, cam_cloud = cam.get_latest()
            else:
                goal_obs, cam_cloud = GoalObservation.not_detected(0.0), PointCloud.empty(0.0)
            lidar = esp32.take_lidar_cloud() if esp32 else None
            odom = esp32.get_odom() if esp32 else None
            t_now = time.monotonic()
            starting_auto = (pending_req is not None and
                             pending_req.target_state == SystemState.AUTONOMOUS_SEARCH
                             and coordinator.state == SystemState.IDLE)
            searching = starting_auto or coordinator.state == SystemState.AUTONOMOUS_SEARCH
            if starting_auto:
                phase2_map = nav_box[0].avoidance_phase == 2
                pan_range = None
                checks.begin(t_now)
                sweep_error = ""
            elif (coordinator.state == SystemState.IDLE and pending_req is not None
                  and pending_req.target_state not in (None, SystemState.IDLE)):
                # Keep the last filtered map after STOP until a different task starts.
                phase2_map = False
            epoch = getattr(esp32, "odom_reset_epoch", None)
            if starting_auto or epoch != last_epoch:
                memory.reset()
                last_epoch = epoch
            cam_age = t_now - min(goal_obs.timestamp, cam_cloud.timestamp)
            cam_error = camera_failure or getattr(cam, "last_error", None)
            if cam_active and cam_age > (nav_box[0].sensor_timeout_s or 1.0):
                cam_error = cam_error or "Stale camera frames"
            if cam_error:
                goal_obs = GoalObservation.not_detected(goal_obs.timestamp)
                cam_cloud = PointCloud.empty(cam_cloud.timestamp)
            events.report("camera", cam_error or "", error=True)
            map_error = ""
            if phase2_map:
                try:
                    cloud = memory.update(t_now, odom, lidar, cam_cloud, goal=goal_obs,
                                          phase2=True, luna_pan=getattr(esp32, "luna_pan", None))
                except Exception as exc:
                    map_error = f"Phase 2 LiDAR {type(exc).__name__} {exc}"
                    cloud = memory.get_active_points()
            else:
                cloud = memory.update(t_now, odom, lidar, cam_cloud, goal=goal_obs)
            events.report("LiDAR filter", map_error, error=True)
            sensor_details = getattr(esp32, "sensor_status", {})
            sensor_view = {
                "camera": cam_active and not cam_error,
                "camera_error": cam_error or None,
                "camera_age_s": round(cam_age, 3) if cam_active else None,
                "red_pixels": getattr(cam, "red_pixels", None),
                "tape_points": len(cam_cloud),
                "marker_id": goal_obs.marker_id,
                "luna_age_s": round(t_now - lidar.timestamp, 3) if lidar is not None else None,
                "status": sensor_details,
            }
            issue, fault = "", ""
            lp = esp32.get_locomotion_status() if esp32 and hasattr(esp32, "get_locomotion_status") else None
            loco = lp[0] if lp else {}
            if esp32:
                for name, value in sensor_details.items():
                    events.report(name, "" if value in ("OK", "WAITING_FOR_FLOOR") else value, error=True)
                for problem in (loco.get("problem") or []):
                    if problem.get("severity") == "FAULT":
                        fault = str(problem.get("code") or "ESP32 fault")
                        break
                warnings = ", ".join(str(p.get("code")) for p in (loco.get("problem") or [])
                                     if p.get("severity") != "FAULT")
                events.report("ESP32 warning", warnings, error=True)
                if not esp32.is_healthy:
                    fault = getattr(esp32, "last_error", "") or "ESP32 link lost"
                elif lp and lp[1] > b.status_timeout_s:
                    fault = "ESP32 status timeout"
                elif getattr(esp32, "last_motion_error", None):
                    fault = str(esp32.last_motion_error)
                elif str(loco.get("state", "")).startswith("STATE_FAULT"):
                    fault = str((loco.get("last_fault") or {}).get("code") or loco["state"])
                events.report("ESP32", fault, error=True)
                if fault:
                    armed.clear()
                if searching and not use_dry and not fault:
                    if operator_watch.expired(t_now):
                        fault = "PC operator link lost. Check Wi-Fi, then send stop before restarting"
                    elif sweep_error:
                        fault = sweep_error
                    else:
                        issue, fault = checks.check(
                            t_now, esp32, loco, cam_age, cam_error, odom, lidar, use_odom,
                            use_luna, previous_cmd, max_camera_age=min(nav_box[0].sensor_timeout_s or 1.0, 0.65),
                            phase2=nav_box[0].avoidance_phase == 2,
                        )
                    if not use_odom and (imu := getattr(esp32, "get_imu", lambda: None)()) is not None:
                        # Heading-only mode still measures turns. Never invent forward travel.
                        odom = OdomPose(0.0, 0.0, 0.15, imu.roll, imu.pitch, imu.yaw, imu.timestamp)
            if searching and nav_box[0].avoidance_phase == 2:
                fault = fault or map_error
                pan = getattr(esp32, "luna_pan", None)
                if pan and pan[2] and -0.05 <= t_now - pan[0] <= 0.85 and math.isfinite(pan[1]):
                    angle = round(math.degrees(pan[1]), 1)
                    lo, hi = pan_range or (angle, angle)
                    pan_range = (min(lo, angle), max(hi, angle))
                if not use_odom:
                    fault = fault or "Phase 2 requires --enable-odometry"
            # Starting the pan is asynchronous. The waiting state already reports this.
            waiting = issue in ("TF-Luna sweep feedback", "ESP32 Start acknowledgement")
            events.report("sensors", "" if waiting else issue, error=True)
            previous_cmd, status = coordinator.step(
                SensorSnapshot(
                    t_now=t_now, camera_cloud=cam_cloud, goal_obs=goal_obs,
                    lidar_cloud=lidar, odom_pose=odom, map_cloud=cloud,
                    remembered_goal=memory.remembered_goal, sensor_issue=issue, system_fault=fault,
                ),
                pending_request=pending_req,
            )
            pending_req = None
            dbg = navigator.get_debug_state() if coordinator.state == SystemState.AUTONOMOUS_SEARCH else None
            if searching and nav_box[0].avoidance_phase == 2 and (
                status.event == SystemEvent.FAULT or (dbg and dbg["motion_phase"] == "RECOVERING")
            ):
                # Last published feedback only. Never wait for another UART
                # reply or use planned steps as evidence of physical travel.
                applied = loco.get("applied_motion") or {}
                requested_yaw = (loco.get("requested_motion") or {}).get("yaw_rate_rad_s")
                steps = (loco.get("crawl") or {}).get("step_count")
                age = f"{lp[1]:.2f}" if lp else "unknown"
                events.report("feedback", f"ESP32 {loco.get('state')}, "
                              f"applied forward {applied.get('forward_m_s')} m/s, "
                              f"yaw requested {requested_yaw} rad/s, "
                              f"yaw applied {applied.get('yaw_rate_rad_s')} rad/s, "
                              f"step count {steps}, status age {age} s")
            else:
                events.report("feedback", "")
            if status.event in (SystemEvent.COMPLETED, SystemEvent.STOPPED, SystemEvent.FAULT):
                events.report("task", status.message, error=status.event == SystemEvent.FAULT)
            elif status.event == SystemEvent.RUNNING:
                events.report("task", "")
            if dbg is not None:
                detail = " ".join(filter(None, (dbg["state"], dbg["motion_phase"], status.message)))
                events.report("navigation", detail)
            else:
                events.report("navigation", "")
            events.report("telemetry", getattr(sender, "last_error", "") or "", error=True)
            if waiter:
                waiter[1].append(status)
                waiter[0].set()
            sweep_error = _sync_luna_sweep_state(
                esp32, use_luna and not use_dry, prev_state, coordinator.state
            ) or sweep_error
            events.report("sweep", sweep_error, error=True)
            prev_state = coordinator.state
            if (sleep_s := period_s - (time.monotonic() - t_now)) > 0.0:
                time.sleep(sleep_s)
    except KeyboardInterrupt:
        pass
    finally:
        for label, fn in (
            ("closing command server", cmd_server.close if cmd_server else None),
            ("shutting down coordinator", coordinator.shutdown),
        ):
            if fn:
                try:
                    fn()
                except Exception:
                    _LOGGER.warning("Exception %s", label, exc_info=True)
        while not req_q.empty():
            try:
                req_q.get_nowait()[2].set()
            except queue.Empty:
                break
        try:
            if esp32 and esp32.is_healthy:
                for active, label, attr in (
                    (not use_dry, "pausing ESP32", "request_pause_in_place"),
                    (use_luna and not use_dry, "stopping TF-Luna sweep", "request_luna_stop_sweep"),
                ):
                    if active:
                        try:
                            ok, code = getattr(esp32, attr)()
                            if not ok:
                                _LOGGER.warning(
                                    "Failed %s during shutdown: %s", label, code
                                )
                        except Exception:
                            _LOGGER.warning(
                                "Exception %s during shutdown", label, exc_info=True
                            )
                if not use_dry and sys.stdin and sys.stdin.isatty():
                    lp = (
                        esp32.get_locomotion_status()
                        if hasattr(esp32, "get_locomotion_status")
                        else None
                    )
                    if (lp[0].get("pwm_state") if lp else None) not in (
                        None,
                        "PWM_DISABLED",
                    ):
                        try:
                            if input(_PWM_PROMPT).strip() == "":
                                esp32.request_disable_pwm()
                        except (KeyboardInterrupt, EOFError):
                            pass
        finally:
            cam_active = False
            for label, fn in (
                ("stopping camera", cam.stop if cam else None),
                ("stopping ESP32 interface", esp32.stop if esp32 else None),
                ("closing telemetry sender", sender.close if sender else None),
            ):
                if fn:
                    try:
                        fn()
                    except Exception:
                        _LOGGER.warning("Exception while %s", label, exc_info=True)


def main(argv: Sequence[str] | None = None) -> None:
    try:
        logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
        a = parse_args(argv)
        run(
            pc_ip=a.pc_ip,
            telemetry_port=a.telemetry_port,
            enable_telemetry=a.enable_telemetry,
            teleop_port=a.teleop_port,
            enable_teleop=a.enable_teleop,
            cmd_port=a.cmd_port,
            enable_cmd_server=a.enable_cmd_server,
            esp32_port=a.esp32_port,
            enable_luna=a.enable_luna,
            enable_odometry=a.enable_odometry,
            enable_yaw_comp=a.enable_yaw_comp,
            avoidance_mode=a.avoidance_mode,
            initial_mode=a.initial_mode,
            goal_distance_m=a.goal_distance_m,
            goal_angle_deg=a.goal_angle_deg,
            goal_duration_s=a.goal_duration_s,
            goal_closed_loop=a.goal_closed_loop,
            dry_run=a.dry_run,
            hz=a.hz,
        )
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
