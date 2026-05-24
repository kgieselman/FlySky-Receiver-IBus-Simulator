# FlySky Receiver IBus Simulator

A Python GUI that emulates a FlySky transmitter by sending iBUS protocol frames over a serial (UART) connection to a FlySky receiver's iBUS servo port.

![FlySky Receiver IBus Simulator GUI](images/gui.png)

## Overview

This tool is useful for bench-testing FlySky receivers, flight controllers, and other iBUS-capable hardware without needing a physical RC transmitter. It sends properly formatted iBUS frames at ~140 Hz over any available COM/serial port.

## iBUS Protocol

Each frame is 32 bytes:

| Bytes | Content |
|-------|---------|
| 0 | `0x20` — frame length |
| 1 | `0x40` — channel data command |
| 2–29 | 14 channels × 2 bytes each, little-endian, values 1000–2000 |
| 30–31 | Checksum (`0xFFFF - sum of bytes 0..29`), little-endian |

- Baud rate: **115200**
- Frame rate: **~7 ms interval (~140 Hz)**

## Channel Mapping

Follows the standard FlySky **AETR** convention:

| Channel | Function | Stick |
|---------|----------|-------|
| CH1 | Aileron (Roll) | Right stick — horizontal |
| CH2 | Elevator (Pitch) | Right stick — vertical |
| CH3 | Throttle | Left stick — vertical |
| CH4 | Yaw (Rudder) | Left stick — horizontal |
| CH5–CH10 | Auxiliary | Sliders |

All channel values range from **1000 µs** (min) to **2000 µs** (max), with **1500 µs** as center/neutral.

## Requirements

- Python 3.x
- `pyserial`
- `tkinter` (included with standard Python)

```bash
pip install pyserial
```

## Usage

```bash
python flysky_rx_ibus_sim.py
```

1. Select a COM port from the dropdown and click **Connect**.
2. Click **Start Tx** to begin streaming iBUS frames.
3. Adjust the joystick sliders and auxiliary channel sliders as needed.
4. The **iBUS Frame Monitor** at the bottom shows the live hex output and current transmission rate.
5. Click **Stop Tx** to halt transmission, or **Disconnect** to close the port.

## License

MIT
