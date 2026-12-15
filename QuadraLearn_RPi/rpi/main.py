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
    from rpi.contracts import (
        PointTag,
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
    from config import RobotConfig  # pyright: ignore[reportMissingImports]
    from contracts import (
        PointTag,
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
for _mod in ("rpi.sensors.camera_interface", "sensors.camera_interface"):
    try:
        CameraInterface = __import__(_mod, fromlist=["CameraInterface"]).CameraInterface
        break
    except ImportError:
        pass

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
        default=cfg.telemetry.pc_ip if cfg.telemetry else "172.20.10.6",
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
    p.add_argument("--enable-luna", action=bool_act, default=cfg.esp32.enable_luna)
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
) -> None:
    if esp32 is None or not enable_luna or prev_state == curr_state:
        return
    if curr_state == SystemState.AUTONOMOUS_SEARCH:
        ok, code = esp32.request_luna_start_sweep()
        if not ok:
            _LOGGER.warning("Failed to start TF-Luna sweep: %s", code)
    elif prev_state == SystemState.AUTONOMOUS_SEARCH:
        ok, code = esp32.request_luna_stop_sweep()
        if not ok:
            _LOGGER.warning("Failed to stop TF-Luna sweep: %s", code)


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
    if CameraInterface is None:
        raise RuntimeError(
            "CameraInterface could not be imported (picamera2 required on RPi)."
        )

    b = config or RobotConfig()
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
    cam = CameraInterface(
        config=b.camera, imu_provider=esp32.get_tilt_rad if esp32 else None
    )

    tasks: dict[SystemState, BaseTask] = {
        SystemState.AUTONOMOUS_SEARCH: AutonomousSearchTask(
            memory=memory, navigator=navigator
        ),
        SystemState.MANUAL_GOAL: ManualGoalTask(config=goal_cfg),
        SystemState.SEQUENCE: SequenceTask(manual_goal_config=goal_cfg),
    }
    teleop_task = None
    teleop_percent = 100
    gait_lock = threading.Lock()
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

    coordinator = SystemCoordinator(
        tasks=tasks,
        telemetry_sender=sender,
        locomotion_sink=(
            None if (use_dry or esp32 is None) else esp32.send_motion_command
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
        timeout_s: float = 0.5,
    ) -> SystemStatus | None:
        done, out = threading.Event(), []
        req_q.put((req, pre_hook, done, out))
        return out[0] if done.wait(timeout=timeout_s) and out else None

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
            nav_dbg["obs_count"] = int((tags == PointTag.OBSTACLE).sum())
            nav_dbg["bnd_count"] = int((tags == PointTag.BOUNDARY).sum())
        except Exception:
            _LOGGER.warning("Failed to collect nav_debug", exc_info=True)
            nav_dbg = {}
        return {
            "state": st.state.value,
            "event": st.event.value,
            "nav_state": st.nav_state.value if st.nav_state else None,
            "message": st.message,
            "esp32": {
                "connected": esp32 is not None,
                "healthy": bool(esp32 and esp32.is_healthy),
                "locomotion_state": loco.get("state"),
                "prepared": loco.get("prepared"),
                "floor_confirmed": loco.get("floor_confirmed"),
                "start_active": loco.get("start_active"),
                "gait": loco.get("gait"),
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
                "luna": bool(
                    esp32 and use_luna and esp32.get_lidar_cloud() is not None
                ),
            },
            "odom": {"x": odom.x, "y": odom.y, "yaw": odom.yaw} if odom else None,
            "config": {
                "avoidance_mode": f"phase{cur.avoidance_phase}",
                "yaw_comp": cur.enable_yaw_compensation,
                "enable_luna": use_luna,
                "dry_run": use_dry,
            },
            "nav_debug": nav_dbg,
        }

    def _task_reply(st: SystemStatus | None) -> tuple[bool, str, str, dict[str, Any]]:
        if st is None:
            return (False, "TIMEOUT", "Coordinator timed out", get_status())
        return (
            (False, "REJECTED", st.message, get_status())
            if st.event == SystemEvent.REJECTED
            else (True, "OK", st.message or st.event.value, get_status())
        )

    def handle_cmd(
        cmd: str, params: dict[str, Any]
    ) -> tuple[bool, str, str, dict[str, Any]]:
        nonlocal teleop_percent
        if cmd == "get_status":
            return (True, "OK", "Status", get_status())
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
                if gait == "trot":
                    try:
                        v, w, pct = trot_teleop_limits(esp32.trot_settings, params.get("percent"))
                    except ValueError as exc:
                        return (False, "BAD_TROT_SETTINGS", str(exc), get_status())
                    limits = dataclasses.replace(b.teleop, max_forward_m_s=v, max_turn_rad_s=w)
                ok, code = esp32.request_select_gait(gait)
                if not ok:
                    return (False, code, f"{code}. Wait for stop to finish before changing gait.", get_status())
                if teleop_task is not None:
                    teleop_task.config = limits
                teleop_percent = pct
                snapshot = get_status()
                # The UART acknowledgement is newer than periodic status.
                snapshot["esp32"]["gait"] = gait
                return (True, code, f"{gait} selected. WASD {pct}% "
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
            if cmd == "luna_set_angle":
                if "angle_rad" not in params:
                    return (False, "BAD_PARAMS", "angle_rad is required", get_status())
                ok, code = esp32.request_luna_set_angle(params["angle_rad"])
            else:
                ok, code = {
                    "prepare": esp32.request_prepare,
                    "confirm_on_floor": esp32.request_confirm_on_floor,
                    "start": esp32.request_start,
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

    cmd_server = (
        CommandServer(
            cmd_bind_ip or b.cmd_bind_ip,
            b.cmd_port if cmd_port is None else cmd_port,
            get_status,
            handle_cmd,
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
            esp32.start()
        cam.start()
        cam_active = True
        if sender:
            sender.connect()
        if cmd_server:
            cmd_server.start()
        while True:
            waiter: tuple[threading.Event, list[SystemStatus]] | None = None
            if pending_req is None:
                try:
                    req, hook, done, out = req_q.get_nowait()
                    if hook and coordinator.state == SystemState.IDLE:
                        hook()
                    pending_req, waiter = req, (done, out)
                except queue.Empty:
                    pass
            goal_obs, cam_cloud = cam.get_latest()
            t_now = time.monotonic()
            _, status = coordinator.step(
                SensorSnapshot(
                    t_now=t_now,
                    camera_cloud=cam_cloud,
                    goal_obs=goal_obs,
                    lidar_cloud=esp32.take_lidar_cloud() if esp32 else None,
                    odom_pose=esp32.get_odom() if esp32 else None,
                ),
                pending_request=pending_req,
            )
            pending_req = None
            _sync_luna_sweep_state(esp32, use_luna, prev_state, coordinator.state)
            prev_state = coordinator.state
            if waiter:
                waiter[1].append(status)
                waiter[0].set()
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
                    (use_luna, "stopping TF-Luna sweep", "request_luna_stop_sweep"),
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
                if sys.stdin and sys.stdin.isatty():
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
                ("stopping camera", cam.stop),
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
