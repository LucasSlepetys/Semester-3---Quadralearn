"""
Default: port 5005, max_range 0.8 m
python -m pc.pc_main

Custom: port, ip, plot range (1.2 m)
python -m pc.pc_main --port <PORT> --bind-ip <IP> --max-range 1.2
"""

from __future__ import annotations

import argparse
import math
from collections.abc import Sequence

from .pc_wifi_receiver import PCWifiReceiver, ReceiverConfig
from .visualize_point_cloud import PointCloudVisualizer, VisualizerConfig


def parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
    """Parse command-line arguments for the PC point-cloud visualizer."""
    parser = argparse.ArgumentParser(
        description="Receive TelemetryPacket snapshots over UDP and plot them live."
    )
    parser.add_argument(
        "--port",
        type=int,
        default=5005,
        help="UDP port to listen on (default: 5005).",
    )
    parser.add_argument(
        "--max-range",
        type=float,
        default=0.8,
        help="Symmetric plot half-range in meters (default: 0.8).",
    )
    parser.add_argument(
        "--bind-ip",
        type=str,
        default="0.0.0.0",
        help='Local IP address to bind the UDP socket to (default: "0.0.0.0").',
    )
    args = parser.parse_args(argv)
    args.bind_ip = args.bind_ip.strip()
    if not args.bind_ip:
        parser.error("--bind-ip must be non-empty")
    if not (1 <= args.port <= 65535):
        parser.error("--port must be between 1 and 65535")
    if not math.isfinite(args.max_range) or args.max_range <= 0.0:
        parser.error("--max-range must be finite and > 0")
    return args


def run(
    port: int = 5005,
    max_range: float = 0.8,
    bind_ip: str = "0.0.0.0",
) -> None:
    """Run the UDP receiver and Matplotlib visualizer loop until closed."""
    receiver = PCWifiReceiver(ReceiverConfig(bind_ip=bind_ip.strip(), port=port))
    visualizer = PointCloudVisualizer(VisualizerConfig(max_range_m=float(max_range)))

    try:
        receiver.start()
        visualizer.start_visualization()

        while visualizer.is_open():
            visualizer.update_graph(receiver.receive())
    except KeyboardInterrupt:
        pass
    finally:
        visualizer.close_visualizer()
        receiver.close()


def main(argv: Sequence[str] | None = None) -> None:
    """CLI entry point."""
    try:
        args = parse_args(argv)
        run(
            port=args.port,
            max_range=args.max_range,
            bind_ip=args.bind_ip,
        )
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
