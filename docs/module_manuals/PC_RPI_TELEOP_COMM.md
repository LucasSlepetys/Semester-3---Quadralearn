# Teleoperation Communication (`PCTeleopSender` & `RPiTeleopReceiver`)

## What They Do

These two classes stream held keyboard inputs from a PC to the Raspberry Pi over UDP for manual teleoperation:

* **`PCTeleopSender` (`pc/pc_teleop_sender.py`):** Runs on the PC. Filters keyboard keys to the allowed teleop set and sends held-key snapshots over non-blocking UDP. Also includes a runnable CLI for live keyboard driving.
* **`RPiTeleopReceiver` (`rpi/rpi_pc_comm/rpi_teleop_receiver.py`):** Runs on the RPi. Listens for UDP teleop packets without blocking, drains any queued backlog, validates incoming data, and returns only the newest valid set of held keys.

## Allowed Keys (`ALLOWED_TELEOP_KEYS`)

| Group | Keys | Action |
| :--- | :--- | :--- |
| **Motion** | `w` / `s` | Forward / backward |
| | `a` / `d` | Turn left (CCW) / turn right (CW) |
| | `q` / `e` | Sideways left / sideways right |
| **Posture** | `i` / `k` | Pitch up / pitch down |
| | `j` / `l` | Roll left / roll right |
| | `r` / `f` | Body height up / down |
| | `c` | Reset posture to neutral |

---

## PC Side: `PCTeleopSender`

### `TeleopSenderConfig`

Configuration dataclass passed to `PCTeleopSender(config)`.

| Field | Default | Description |
| :--- | :--- | :--- |
| `rpi_ip` | *(required)* | Target Raspberry Pi IPv4 address (e.g., `"192.168.1.42"`). |
| `port` | `5006` | Target UDP port (`1..65535`). |
| `hz` | `20.0` | Transmit rate in Hz (used by the interactive CLI). |

### Public Methods

| Method | Description |
| :--- | :--- |
| `connect()` | Opens and configures the non-blocking UDP socket. |
| `send_keys(keys) -> bool` | Filters `keys` to `ALLOWED_TELEOP_KEYS` and sends one UDP snapshot. Returns `True` on success, `False` if not connected or sending fails. |
| `close()` | Closes the UDP socket cleanly (safe to call multiple times). |

Supports `with PCTeleopSender(config) as sender:` context-manager usage.

### CLI Usage (Interactive Keyboard Driving)

```bash
python -m pc.pc_teleop_sender --rpi-ip 192.168.1.42 --port 5006 --hz 20
```
*(Press `Esc` or `Ctrl+C` to stop. Requires `pynput` installed on the PC.)*

### Minimal PC Python Example

```python
from pc.pc_teleop_sender import PCTeleopSender, TeleopSenderConfig

config = TeleopSenderConfig(rpi_ip="192.168.1.42", port=5006)

with PCTeleopSender(config) as sender:
    sender.send_keys(["w", "a"])  # Forward + turn left
    sender.send_keys([])          # Release all keys
```

---

## RPi Side: `RPiTeleopReceiver`

### `TeleopReceiverConfig`

Optional configuration dataclass passed to `RPiTeleopReceiver(config)`.

| Field | Default | Description |
| :--- | :--- | :--- |
| `bind_ip` | `"0.0.0.0"` | Local network interface IP to bind to. |
| `port` | `5006` | Local UDP port to listen on (`0..65535`; `0` picks an ephemeral port). |
| `max_packet_bytes` | `1024` | Maximum accepted UDP datagram size in bytes. |

### Public Methods & Properties

| Member | Description |
| :--- | :--- |
| `start()` | Binds the non-blocking UDP socket (safe to call if already started). |
| `receive_latest() -> frozenset[str] \| None` | Drains all queued packets without blocking and returns the newest valid `frozenset[str]` of held keys, or `None` if no valid packet arrived. |
| `close()` | Closes the UDP socket cleanly (safe to call multiple times). |
| `bound_port -> int \| None` | Read-only property returning the bound local UDP port, or `None` if closed. |

Supports `with RPiTeleopReceiver(config) as receiver:` context-manager usage.

### Minimal RPi Python Example

```python
import time
from rpi.rpi_pc_comm.rpi_teleop_receiver import (
    RPiTeleopReceiver,
    TeleopReceiverConfig,
)

receiver = RPiTeleopReceiver(TeleopReceiverConfig(port=5006))
receiver.start()

try:
    while True:
        keys = receiver.receive_latest()
        if keys is not None:
            print(f"Held keys: {sorted(keys)}")
        time.sleep(0.05)
except KeyboardInterrupt:
    pass
finally:
    receiver.close()
```