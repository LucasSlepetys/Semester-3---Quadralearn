# WiFi Telemetry Communication (`RPiWifiSender` & `PCWifiReceiver`)

## What They Do

These two classes stream live `TelemetryPacket` snapshots (from `rpi/contracts.py` on RPi and `pc/telemetry_contracts.py` on PC) from the Raspberry Pi to a PC over UDP:

* **`RPiWifiSender` (`rpi/pc_comm/telemetry_sender.py`):** Runs on the RPi. Serializes `TelemetryPacket` objects into compact JSON and sends them over non-blocking UDP without slowing down the robot's control loop.
* **`PCWifiReceiver` (`pc/telemetry_receiver.py`):** Runs on the PC. Listens for UDP packets, drains any backlog so the display never lags behind, validates incoming data, and returns the newest valid `TelemetryPacket` (or `None` if nothing arrived within the timeout).

---

## RPi Side: `RPiWifiSender`

### `SenderConfig`

Configuration dataclass passed to `RPiWifiSender(config)`.

| Field | Default | Description |
| :--- | :--- | :--- |
| `pc_ip` | *(required)* | Target PC IPv4 address (e.g., `"192.168.1.50"`). |
| `port` | `5005` | Target UDP port. |

### Public Methods

| Method | Description |
| :--- | :--- |
| `connect()` | Opens and configures the non-blocking UDP socket. |
| `send(packet) -> bool` | Sends a `TelemetryPacket` to the PC. Returns `True` on success, or `False` if not connected or sending fails. |
| `close()` | Closes the UDP socket cleanly (safe to call multiple times). |

### Minimal RPi Example

```python
import time
from rpi.contracts import NavState, PointCloud, TelemetryPacket
from rpi.pc_comm.telemetry_sender import RPiWifiSender, SenderConfig

sender = RPiWifiSender(SenderConfig(pc_ip="192.168.1.50", port=5005))
sender.connect()

try:
    t_now = time.monotonic()
    packet = TelemetryPacket(
        point_cloud=PointCloud.empty(t_now),
        nav_state=NavState.SEARCH,
    )
    sender.send(packet)
finally:
    sender.close()
```

---

## PC Side: `PCWifiReceiver`

### `ReceiverConfig`

Optional configuration dataclass passed to `PCWifiReceiver(config)`.

| Field | Default | Description |
| :--- | :--- | :--- |
| `bind_ip` | `"0.0.0.0"` | Local network interface IP to bind to. |
| `port` | `5005` | Local UDP port to listen on (must match `SenderConfig.port`). |
| `timeout_s` | `0.05` | Maximum seconds `receive()` waits for a packet before returning `None`. |
| `buffer_size` | `65535` | Maximum UDP datagram size in bytes. |

### Public Methods

| Method | Description |
| :--- | :--- |
| `start()` | Binds the UDP socket and begins listening for packets. |
| `receive() -> TelemetryPacket \| None` | Waits up to `timeout_s` for a packet, drains any queued packets, and returns the latest valid `TelemetryPacket` (or `None` on timeout / invalid data). |
| `close()` | Closes the UDP socket cleanly (safe to call multiple times). |

### Minimal PC Example

```python
from pc.telemetry_receiver import PCWifiReceiver, ReceiverConfig

receiver = PCWifiReceiver(ReceiverConfig(port=5005))
receiver.start()

try:
    while True:
        packet = receiver.receive()
        if packet is not None:
            print(f"Points: {len(packet.point_cloud)}, State: {packet.nav_state}")
except KeyboardInterrupt:
    pass
finally:
    receiver.close()
```