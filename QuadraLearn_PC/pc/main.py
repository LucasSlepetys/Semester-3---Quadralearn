"""Unified standalone PC entry point: 2D telemetry, keyboard teleop, and HTTP operator."""

from __future__ import annotations

import argparse
import math
import threading
import time
from collections.abc import Sequence

from .operator import OperatorClient, OperatorMonitor, run_operator_repl
from .point_cloud_visualizer import PointCloudVisualizer, VisualizerConfig
from .telemetry_receiver import PCWifiReceiver, ReceiverConfig
from .teleop_sender import PCTeleopSender, TeleopSenderConfig

DEFAULT_RPI_IP: str = "172.20.10.7"
DEFAULT_TELEMETRY_PORT: int = 5005
DEFAULT_TELEOP_PORT: int = 5006
DEFAULT_CMD_PORT: int = 5007

__all__ = [
    "DEFAULT_CMD_PORT",
    "DEFAULT_RPI_IP",
    "DEFAULT_TELEMETRY_PORT",
    "DEFAULT_TELEOP_PORT",
    "main",
    "parse_args",
    "run",
]


def parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
    """Parse CLI arguments for telemetry visualizer, teleop, and HTTP operator."""
    bool_act = argparse.BooleanOptionalAction
    p = argparse.ArgumentParser(
        description="QuadraLearn PC visualizer, teleop, and operator."
    )
    p.add_argument("--rpi-ip", type=str, default=DEFAULT_RPI_IP)
    p.add_argument("--telemetry", action=bool_act, default=True)
    p.add_argument(
        "--telemetry-port",
        "--port",
        dest="telemetry_port",
        type=int,
        default=DEFAULT_TELEMETRY_PORT,
    )
    p.add_argument("--bind-ip", type=str, default="0.0.0.0")
    p.add_argument("--max-range", type=float, default=0.8)
    p.add_argument("--teleop", action=bool_act, default=False)
    p.add_argument("--teleop-port", type=int, default=DEFAULT_TELEOP_PORT)
    p.add_argument("--operator", action=bool_act, default=False)
    p.add_argument("--cmd-port", type=int, default=DEFAULT_CMD_PORT)
    a = p.parse_args(argv)

    a.rpi_ip, a.bind_ip = a.rpi_ip.strip(), a.bind_ip.strip()
    if not (a.telemetry or a.teleop or a.operator):
        p.error("At least one of --telemetry, --teleop, or --operator must be enabled")
    if (a.teleop or a.operator) and not a.rpi_ip:
        p.error("--rpi-ip must be non-empty")
    if a.telemetry and not a.bind_ip:
        p.error("--bind-ip must be non-empty")
    for flag, val in (
        ("--telemetry-port", a.telemetry_port),
        ("--teleop-port", a.teleop_port),
        ("--cmd-port", a.cmd_port),
    ):
        if not (1 <= val <= 65535):
            p.error(f"{flag} must be between 1 and 65535")
    if not math.isfinite(a.max_range) or a.max_range <= 0.0:
        p.error("--max-range must be finite and > 0")
    return a


def run(
    *,
    rpi_ip: str = DEFAULT_RPI_IP,
    telemetry: bool = True,
    telemetry_port: int = DEFAULT_TELEMETRY_PORT,
    bind_ip: str = "0.0.0.0",
    max_range: float = 0.8,
    teleop: bool = False,
    teleop_port: int = DEFAULT_TELEOP_PORT,
    operator: bool = False,
    cmd_port: int = DEFAULT_CMD_PORT,
) -> None:
    """Run selected PC workflows (telemetry visualizer, teleop sender, operator REPL)."""
    stop_event = threading.Event()
    client = OperatorClient(rpi_ip, cmd_port, monitored=True) if operator else None
    monitor = OperatorMonitor(client, stop_event, telemetry) if client is not None else None
    receiver: PCWifiReceiver | None = None
    visualizer: PointCloudVisualizer | None = None
    teleop_sender: PCTeleopSender | None = None
    interrupted = False

    try:
        if monitor is not None:
            threading.Thread(target=monitor.run, name="OperatorMonitor", daemon=True).start()
        if telemetry:
            receiver = PCWifiReceiver(
                ReceiverConfig(bind_ip=bind_ip.strip(), port=telemetry_port)
            )
            visualizer = PointCloudVisualizer(
                VisualizerConfig(max_range_m=float(max_range))
            )
            receiver.start()
            visualizer.start_visualization()
            if client is not None:
                threading.Thread(
                    target=run_operator_repl,
                    args=(client,),
                    kwargs={
                        "teleop_port": teleop_port,
                        "start_in_teleop": teleop,
                        "stop_event": stop_event,
                    },
                    name="OperatorREPL",
                    daemon=True,
                ).start()
            elif teleop:
                teleop_sender = PCTeleopSender(
                    TeleopSenderConfig(rpi_ip=rpi_ip, port=teleop_port)
                )
                teleop_sender.start(stop_event=stop_event)
            last_stamp = -math.inf
            while visualizer.is_open() and not stop_event.is_set():
                packet = receiver.receive()
                if monitor is not None:
                    if packet is not None:
                        monitor.last_udp = time.monotonic()
                    elif (backup := monitor.take_map()) is not None:
                        packet = PCWifiReceiver._decode_packet(backup)
                if packet is not None:
                    ts = packet.point_cloud.timestamp
                    if ts <= last_stamp and last_stamp - ts < 15:
                        packet = None
                    else:
                        last_stamp = ts
                teleop_odom = client.teleop_odom if client is not None else None
                visualizer.update_graph(packet, teleop_text=teleop_odom.text if teleop_odom else "")
        elif client is not None:
            run_operator_repl(
                client,
                teleop_port=teleop_port,
                start_in_teleop=teleop,
                stop_event=stop_event,
            )
        elif teleop:
            teleop_sender = PCTeleopSender(
                TeleopSenderConfig(rpi_ip=rpi_ip, port=teleop_port)
            )
            teleop_sender.start(stop_event=stop_event)
            while not stop_event.is_set():
                stop_event.wait(0.2)
    except KeyboardInterrupt:
        interrupted = True
    finally:
        stop_event.set()
        if teleop_sender is not None:
            teleop_sender.stop()
        if client is not None and (interrupted or operator):
            # A closed operator console should not leave an autonomous task running.
            result = client.send("pause", timeout_s=3.0)
            if not result.get("ok"):
                print(f"Pause unconfirmed. {result.get('message')}", flush=True)
        if visualizer is not None:
            visualizer.close_visualizer()
        if receiver is not None:
            receiver.close()


def main(argv: Sequence[str] | None = None) -> None:
    """CLI entry point."""
    try:
        a = parse_args(argv)
        run(
            rpi_ip=a.rpi_ip,
            telemetry=a.telemetry,
            telemetry_port=a.telemetry_port,
            bind_ip=a.bind_ip,
            max_range=a.max_range,
            teleop=a.teleop,
            teleop_port=a.teleop_port,
            operator=a.operator,
            cmd_port=a.cmd_port,
        )
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
