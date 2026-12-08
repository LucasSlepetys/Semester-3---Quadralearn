from __future__ import annotations

import argparse
import math
from collections.abc import Sequence

from .pc_wifi_receiver import PCWifiReceiver, ReceiverConfig
from .visualize_point_cloud import PointCloudVisualizer, VisualizerConfig


def parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
    """Parse command-line arguments for the PC point-cloud visualizer."""
    parser = argparse.ArgumentParser(
        description="Receive ObstacleMemory snapshots over UDP and plot them live."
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
    if not (0 <= args.port <= 65535):
        parser.error("--port must be in [0, 65535]")
    if not math.isfinite(args.max_range) or args.max_range <= 0.0:
        parser.error("--max-range must be finite and > 0")
    return args


def run(
    port: int = 5005,
    max_range: float = 0.8,
    bind_ip: str = "0.0.0.0",
) -> None:
    """Run the UDP receiver and Matplotlib visualizer loop until closed."""
    if isinstance(port, bool) or not isinstance(port, int) or not (0 <= port <= 65535):
        raise ValueError(f"port must be an int in [0, 65535], got {port!r}")
    if (
        isinstance(max_range, bool)
        or not isinstance(max_range, (int, float))
        or not math.isfinite(float(max_range))
        or float(max_range) <= 0.0
    ):
        raise ValueError(f"max_range must be finite and > 0, got {max_range!r}")
    if not isinstance(bind_ip, str) or not bind_ip.strip():
        raise ValueError(f"bind_ip must be a non-empty string, got {bind_ip!r}")
    bind_ip = bind_ip.strip()

    receiver = PCWifiReceiver(ReceiverConfig(bind_ip=bind_ip, port=port))
    visualizer = PointCloudVisualizer(VisualizerConfig(max_range_m=float(max_range)))

    try:
        receiver.start()
        visualizer.start_visualization()

        while visualizer.is_open():

            point_cloud = receiver.receive_point_cloud()
            if point_cloud is not None:
                visualizer.update_graph(point_cloud)
            else:
                visualizer.pump_events()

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
