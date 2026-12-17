"""Minimal HTTP operator client, command parser, status formatter, and REPL."""

from __future__ import annotations

import json
import math
import threading
import time
import urllib.error
import urllib.request
from typing import Any

from .teleop_sender import PCTeleopSender, TeleopSenderConfig

__all__ = ["OperatorClient", "format_status", "parse_command", "run_operator_repl"]

_NO_ARG = {
    "help": "help",
    "status": "get_status",
    "prepare": "prepare",
    "floor": "confirm_on_floor",
    "start": "start",
    "pause": "pause",
    "stop": "home_stop",
    "home": "home_stop",
    "disable_pwm": "disable_pwm",
    "odom_reset": "odom_reset",
    "teleop": "teleop",
    "quit": "quit",
    "exit": "quit",
}
_GOAL = {
    "dist": ("distance_m", "f"),
    "deg": ("angle_rad", "rad"),
    "time": ("duration_s", "pos"),
    "odom": ("use_odometry", "bool"),
    "speed": ("speed_m_s", "pos"),
    "turn": ("turn_rad_s", "pos"),
}
_DEMO = {
    "stand": ("stand_s", "pos"),
    "duration": ("duration_s", "pos"),
    "cycles": ("cycles", "int"),
}
_HELP = "Commands: status | prepare | floor | gait crawl | gait trot [1-100] | start | pause (keep Start) | stop/home (land and disarm Start) | disable_pwm | odom_reset | teleop | quit\n  start phase1 | start phase2 (arm and search) | auto [phase1|phase2] [yaw=on|off] | luna start|stop|angle <deg>\n  goal [dist=X] [deg=Y] [time=T] [odom=on|off] [speed=V] [turn=W] | demo r1|r2|r7 [stand=S] [cycles=N] [duration=T]"


def _conv(raw: str, kind: str, name: str) -> Any:
    if kind == "bool":
        if raw.lower() in ("on", "off"):
            return raw.lower() == "on"
        raise ValueError(f"{name} must be on or off")
    if kind == "int":
        if (val := int(raw)) < 1:
            raise ValueError(f"{name} must be >= 1")
        return val
    num = float(raw)
    if not math.isfinite(num) or (kind == "pos" and num <= 0.0):
        raise ValueError(f"{name} must be finite" + (" > 0" if kind == "pos" else ""))
    return math.radians(num) if kind == "rad" else num


class _TeleopOdometry:
    """Signed displacement in the axes the robot had when teleop started."""

    def __init__(self, status: dict[str, Any]) -> None:
        self._origin: tuple[float, float, float] | None = None
        self.update(status)

    def update(self, status: dict[str, Any]) -> None:
        pose = status.get("odom") or {}
        try:
            x, y, yaw = (float(pose[key]) for key in ("x", "y", "yaw"))
            if not all(map(math.isfinite, (x, y, yaw))):
                raise ValueError
        except (KeyError, TypeError, ValueError, OverflowError):
            self.text = "Teleop odometry unavailable"
            return
        if self._origin is None:
            self._origin = x, y, yaw
        x0, y0, yaw0 = self._origin
        c, s = math.cos(yaw0), math.sin(yaw0)
        dx_cm = round(100 * (c * (x - x0) + s * (y - y0)), 1) or 0.0
        dy_cm = round(100 * (c * (y - y0) - s * (x - x0)), 1) or 0.0
        self.text = (f"From teleop start\nX (forward) {dx_cm:+6.1f} cm\n"
                     f"Y (left)    {dy_cm:+6.1f} cm")


class OperatorClient:
    """Stdlib HTTP JSON client for the RPi CommandServer."""

    def __init__(self, rpi_ip: str, cmd_port: int = 5007, *, monitored: bool = False) -> None:
        self.operator_session = str(time.monotonic_ns()) if monitored else None
        self.teleop_odom: _TeleopOdometry | None = None
        self.rpi_ip, self.cmd_port = rpi_ip.strip(), int(cmd_port)
        self._base = f"http://{self.rpi_ip}:{self.cmd_port}"

    def get_status(self, timeout_s: float = 5.0) -> dict[str, Any]:
        try:
            with urllib.request.urlopen(f"{self._base}/status", timeout=timeout_s) as r:
                return json.loads(r.read().decode("utf-8"))
        except (urllib.error.URLError, OSError, TimeoutError, ValueError) as exc:
            return {"ok": False, "code": "COMM_ERROR", "message": str(exc)}

    def send(
        self,
        cmd: str,
        params: dict[str, Any] | None = None,
        timeout_s: float | None = None,
    ) -> dict[str, Any]:
        tout = (
            (30.0 if cmd in ("prepare", "home_stop", "stop") else 8.0 if cmd in ("start_phase1", "start_phase2") else 5.0)
            if timeout_s is None
            else float(timeout_s)
        )
        if self.operator_session and cmd in ("get_status", "start_phase1", "start_phase2", "start_autonomous"):
            params = {**(params or {}), "operator_session": self.operator_session}
        req = urllib.request.Request(
            f"{self._base}/cmd",
            data=json.dumps(
                {"cmd": cmd, "params": params or {}}, allow_nan=False
            ).encode(),
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        try:
            with urllib.request.urlopen(req, timeout=tout) as r:
                return json.loads(r.read().decode("utf-8"))
        except urllib.error.HTTPError as exc:
            try:
                if isinstance(data := json.loads(exc.read().decode("utf-8")), dict):
                    return {**data, "status": data.get("status", {})}
            except (OSError, ValueError):
                pass
            return {
                "ok": False,
                "code": "COMM_ERROR",
                "message": str(exc),
                "status": {},
            }
        except (urllib.error.URLError, OSError, TimeoutError, ValueError) as exc:
            return {
                "ok": False,
                "code": "COMM_ERROR",
                "message": str(exc),
                "status": {},
            }


class OperatorMonitor:
    """Poll events independently of input() and the Matplotlib UI thread."""

    def __init__(self, client: OperatorClient, stop: threading.Event, telemetry: bool) -> None:
        self.client, self.stop, self.telemetry = client, stop, telemetry
        self.last_udp = time.monotonic()
        self._session = None
        self._last_id = 0
        self._backup: dict[str, Any] | None = None
        self._lock = threading.Lock()
        self._notice = ""

    def _notify(self, text: str) -> None:
        if text != self._notice:
            self._notice = text
            print(f"\n[connection] {text}", flush=True)

    def poll(self) -> None:
        need_map = self.telemetry and time.monotonic() - self.last_udp > 0.9
        # A late reply can only update the session that requested it.
        teleop = self.client.teleop_odom
        reply = self.client.send("get_status", {"include_map": need_map}, timeout_s=1.5)
        if teleop is not None:
            teleop.update(reply.get("status") or {})
        if not reply.get("ok"):
            self._notify(str(reply.get("message", "Pi unavailable")))
            return
        status = reply["status"]
        if need_map:
            payload = status.get("map")
            if payload is not None:
                with self._lock:
                    self._backup = payload
                self._notify("UDP missing. Using the map over HTTP. Check --pc-ip or UDP port 5005.")
            else:
                self._notify("No map from Pi. Enable telemetry on the Pi and check --pc-ip.")
        else:
            with self._lock:
                self._backup = None
            self._notify("Pi connected")
        if status.get("session") != self._session:
            self._session, self._last_id = status.get("session"), 0
        for event in status.get("events", []):
            if event["id"] > self._last_id:
                self._last_id = event["id"]
                prefix = "ERROR " if event.get("error") else ""
                print(f"\n[{prefix}{event['channel']}] {event['message']}", flush=True)

    def take_map(self) -> bytes | None:
        with self._lock:
            backup, self._backup = self._backup, None
        if backup is not None:
            return json.dumps(backup, allow_nan=False).encode()
        return None

    def run(self) -> None:
        while not self.stop.is_set():
            try:
                self.poll()
            except (TypeError, KeyError, ValueError, OSError, AttributeError) as exc:
                self._notify(f"Cannot read Pi status. {exc}")
            self.stop.wait(0.45)


def _parse_kv(
    tokens: list[str], spec: dict[str, tuple[str, str]], usage: str
) -> dict[str, Any]:
    out: dict[str, Any] = {}
    for tok in tokens:
        k, sep, v = tok.partition("=")
        if not sep or k.lower() not in spec:
            raise ValueError(usage)
        dst, kind = spec[k.lower()]
        out[dst] = _conv(v, kind, k)
    return out


def parse_command(line: str) -> tuple[str, dict[str, Any]] | None:
    """Parse one operator REPL line into (cmd, params) or None for blank lines."""
    if not (parts := line.strip().split()):
        return None
    verb, rest = parts[0].lower(), parts[1:]
    if verb == "start" and len(rest) == 1 and rest[0].lower() in ("phase1", "phase2"):
        return "start_" + rest[0].lower(), {}
    if verb in _NO_ARG:
        if rest:
            raise ValueError(f"Usage: {verb}")
        return (_NO_ARG[verb], {})
    if verb == "gait":
        args = [v.lower() for v in rest]
        if args == ["crawl"]:
            return ("select_gait", {"gait": "crawl"})
        if args == ["trot"]:
            return ("select_gait", {"gait": "trot"})
        if len(args) == 2 and args[0] == "trot" and args[1].isascii() and args[1].isdigit():
            percent = int(args[1])
            if 1 <= percent <= 100:
                return ("select_gait", {"gait": "trot", "percent": percent})
        raise ValueError("Usage: gait crawl | gait trot [1-100]. Use stop first if armed.")
    if verb == "auto":
        params: dict[str, Any] = {}
        for tok in rest:
            if (low := tok.lower()) in ("phase1", "phase2"):
                params["avoidance_mode"] = low
            elif low.startswith("yaw="):
                params["yaw_comp"] = _conv(tok.split("=", 1)[1], "bool", "yaw")
            else:
                raise ValueError("Usage: auto [phase1|phase2] [yaw=on|off]")
        return ("start_autonomous", params)
    if verb == "goal":
        return (
            "start_manual_goal",
            _parse_kv(
                rest,
                _GOAL,
                "Usage: goal [dist=X] [deg=Y] [time=T] [odom=on|off] [speed=V] [turn=W]",
            ),
        )
    if verb == "demo":
        if not rest or rest[0].lower() not in ("r1", "r2", "r7"):
            raise ValueError("Usage: demo r1|r2|r7 [stand=S] [cycles=N] [duration=T]")
        return (
            "run_routine",
            {
                "name": rest[0].lower(),
                **_parse_kv(
                    rest[1:],
                    _DEMO,
                    "Usage: demo r1|r2|r7 [stand=S] [cycles=N] [duration=T]",
                ),
            },
        )
    if verb == "luna":
        if rest in (["start"], ["stop"]):
            return ("luna_start_sweep" if rest[0] == "start" else "luna_stop_sweep", {})
        if len(rest) == 2 and rest[0].lower() == "angle":
            return ("luna_set_angle", {"angle_rad": _conv(rest[1], "rad", "angle")})
        raise ValueError("Usage: luna start|stop|angle <deg>")
    raise ValueError(f"Unknown command {verb!r}. Type 'help' for commands.")


def _is_num(val: Any) -> bool:
    return isinstance(val, (int, float)) and not isinstance(val, bool) and math.isfinite(val)


def format_status(status: dict[str, Any]) -> str:
    """Format an RPi /status dict into a compact 3-line (or 4-line with nav_debug) summary."""
    e, s, c, o = (
        status.get("esp32") or {},
        status.get("sensors") or {},
        status.get("config") or {},
        status.get("odom"),
    )
    odom_s = (
        f"({o['x']:+.2f}, {o['y']:+.2f}, {math.degrees(o['yaw']):+.1f}deg)"
        if isinstance(o, dict)
        else "--"
    )
    lines = [
        f"Coord: {status.get('state', '--')} / {status.get('event', '--')} / nav={status.get('nav_state')} | {status.get('message', '')}",
        f"ESP32: {e.get('locomotion_state')} prep={e.get('prepared')} floor={e.get('floor_confirmed')} start={e.get('start_active')} gait={e.get('gait')} pwm={e.get('pwm_state')} odom={odom_s}",
        f"Sensors: imu={s.get('imu')} odom={s.get('odom')} cam={s.get('camera')} luna={s.get('luna')} | Cfg: {c.get('avoidance_mode')} yaw={c.get('yaw_comp')} dry={c.get('dry_run')}",
    ]
    if e.get("gait") == "trot" or e.get("motion_error") or e.get("fault"):
        t = e.get("trot") or {}
        lines.append(
            f"Motion: teleop={e.get('teleop_percent')}% navigation={c.get('max_forward_m_s')} m/s "
            f"{c.get('max_turn_rad_s')} rad/s fault={e.get('fault')} "
            f"error={e.get('motion_error')} slowed={t.get('slowed')} waits={t.get('waits')} "
            f"peak loop/math={t.get('loop_us')}/{t.get('math_us')} us"
        )
    if "camera_age_s" in s:
        lines.append(f"Camera age {s.get('camera_age_s')} s | red pixels {s.get('red_pixels')} | "
                     f"tape points {s.get('tape_points')} | marker {s.get('marker_id')} | "
                     f"Luna age {s.get('luna_age_s')} s")
        lines.append(f"Requested {e.get('requested_motion')} | applied {e.get('applied_motion')}")
        for value in (s.get("camera_error"), e.get("last_error")):
            if value:
                lines.append(f"[ERROR] {value}")
        for problem in e.get("problems") or []:
            lines.append(f"[{problem.get('severity')}] {problem.get('code')}")
        for event in (status.get("events") or [])[-3:]:
            lines.append(f"[{event['channel']}] {event['message']}")
    nd = status.get("nav_debug")
    if isinstance(nd, dict) and nd and (
        status.get("state") == "AUTONOMOUS_SEARCH"
        or status.get("nav_state") is not None
        or nd.get("fault_reason") is not None
    ):
        phase = nd.get("motion_phase", "--")
        min_front = nd.get("min_front_dist_m")
        r_hard = nd.get("r_hard_m")
        front_s = f"{min_front:.2f}m" if _is_num(min_front) else "inf"
        r_hard_s = f"{r_hard:.2f}m" if _is_num(r_hard) else "--"
        g_dist, g_yaw = nd.get("goal_dist_m"), nd.get("goal_yaw_deg")
        goal_s = (
            f"{g_dist:.2f}m/{g_yaw:+.1f}deg"
            if (_is_num(g_dist) and _is_num(g_yaw))
            else "--"
        )
        fwd, turn = nd.get("last_cmd_fwd_m_s"), nd.get("last_cmd_turn_rad_s")
        cmd_s = f"({fwd:+.3f},{turn:+.3f})" if (_is_num(fwd) and _is_num(turn)) else "--"
        obs, bnd = nd.get("obs_count", 0), nd.get("bnd_count", 0)
        dbg_line = (
            f"NavDbg: phase={phase} front={front_s}/{r_hard_s} "
            f"blocked={nd.get('blocked_in_approach')} | "
            f"goal={goal_s} blind={nd.get('in_blind_zone')} | "
            f"pts={obs}/{bnd} cmd={cmd_s}"
        )
        if nd.get("fault_reason") is not None:
            dbg_line += f" | fault={nd.get('fault_reason')}"
        lines.append(dbg_line)
        if nd.get("phase2"):
            lines.append(f"Phase 2 | {nd.get('route') or 'SCANNING'} | explored {nd.get('visited_cells')}/{nd.get('total_cells', '?')} cells "
                         f"| turn radius {nd.get('turn_radius_m')} m | marker age {nd.get('goal_age_s')} s")
            if nd.get("pan_deg"):
                lo, hi = nd["pan_deg"]
                lines.append(f"Luna sampled sweep {lo:+.1f} to {hi:+.1f} deg ({hi-lo:.1f} deg observed)")
    return "\n".join(lines)


def _report(cmd: str, rep: dict[str, Any]) -> None:
    print(
        f"[{'OK' if rep.get('ok') else 'ERR'} {rep.get('code')}] {rep.get('message')}"
    )
    if (
        cmd in ("start_autonomous", "start_manual_goal", "start_teleop", "run_routine")
        and rep.get("ok")
        and (rep.get("status") or {}).get("esp32", {}).get("start_active") is False
    ):
        print("Waiting for ESP32 Start status. Use status to check the acknowledgement.")


def _run_teleop(client: OperatorClient, teleop_port: int) -> None:
    _report("start_teleop", rep := client.send("start_teleop"))
    if not rep.get("ok"):
        return
    sender = PCTeleopSender(TeleopSenderConfig(rpi_ip=client.rpi_ip, port=teleop_port))
    try:
        client.teleop_odom = _TeleopOdometry(rep.get("status") or {})
        sender.start()
        input(
            "Teleop active (hold W/A/S/D). Press [Enter] or Ctrl+C to pause and return: "
        )
    except (KeyboardInterrupt, EOFError, RuntimeError) as exc:
        if isinstance(exc, RuntimeError):
            print(f"Teleop error: {exc}")
    finally:
        client.teleop_odom = None
        sender.stop()
        _report("pause", client.send("pause"))


def run_operator_repl(
    client: OperatorClient,
    *,
    teleop_port: int = 5006,
    start_in_teleop: bool = False,
    stop_event: threading.Event | None = None,
) -> None:
    """Interactive PC operator REPL communicating with the RPi over HTTP."""
    print(_HELP, flush=True)
    if start_in_teleop:
        _run_teleop(client, teleop_port)
    while stop_event is None or not stop_event.is_set():
        try:
            parsed = parse_command(input("robot> "))
        except KeyboardInterrupt:
            client.send("pause")
            print("\nPaused in place.")
            continue
        except EOFError:
            break
        except ValueError as exc:
            print(exc)
            continue
        if not parsed:
            continue
        cmd, params = parsed
        if cmd == "quit":
            break
        if cmd == "help":
            print(_HELP)
        elif cmd == "teleop":
            _run_teleop(client, teleop_port)
        elif cmd == "get_status":
            st = client.get_status()
            print(
                f"[ERR {st.get('code')}] {st.get('message')}"
                if st.get("ok") is False
                else format_status(st)
            )
        elif cmd == "disable_pwm":
            try:
                ok = input("Robot on stand? Type YES to disable PWM: ").strip() == "YES"
            except (KeyboardInterrupt, EOFError):
                ok = False
            (
                _report(cmd, client.send(cmd, {"confirm_supported": True}))
                if ok
                else print("Cancelled.")
            )
        else:
            _report(cmd, client.send(cmd, params))
    if stop_event is not None:
        stop_event.set()
