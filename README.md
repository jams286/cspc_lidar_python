# CSPC M1C1 Mini LIDAR — Python Driver & Visualizer

A standalone Python implementation for the CSPC M1C1 Mini / M1CT Coin LIDAR sensors.  
No ROS required — works on Windows, Linux, and macOS.

## Supported Models

| Version | Model | Default Baud | Intensity | Bytes/Sample |
|---------|-------|-------------|-----------|-------------|
| 1 | M1C1_Mini v1 | 115,200 | No | 2 |
| 2 | M1C1_Mini v2 | 150,000 | Yes | 3 |
| 3 | M1CT_Coin_Plus | 115,200 | No | 3 |
| 4 | M1CT_Coin_D2 | 230,400 | Yes | 3 |

## Requirements

- Python 3.8+
- A CSPC LIDAR connected via USB/serial

Install dependencies:

```bash
pip install -r requirements.txt
```

## Finding Your Serial Port

**Windows:** Open Device Manager → Ports (COM & LPT). Look for the COM port number (e.g., `COM3`).

**Linux:** Run `ls /dev/ttyUSB*` or `ls /dev/ttyACM*`. Typical result: `/dev/ttyUSB0`.

**macOS:** Run `ls /dev/tty.usb*`. Typical result: `/dev/tty.usbserial-XXXX`.

## Quick Start

### 1. Real-Time Visualization

```bash
# Polar radar view (default)
python visualizer.py --port COM3 --version 2 --baud 230400

# Cartesian X/Y view
python visualizer.py --port COM3 --mode cartesian

# Limit display to 5 meters
python visualizer.py --port COM3 --max-range 5.0
```

Close the matplotlib window or press `Ctrl+C` to stop.

### 2. Record Scans to CSV

```bash
# Record 10 full 360° scans
python record_csv.py --port COM3 -n 10 -o my_scan.csv

# Record 100 scans
python record_csv.py --port COM3 -n 100 -o long_capture.csv
```

Output CSV columns: `timestamp`, `scan_id`, `angle_deg`, `range_m`, `quality`.

### 3. Use as a Library

```python
from cspc_lidar import CSPCLidar

lidar = CSPCLidar(port="COM3", version=2, baud_rate=230400)
lidar.start()

for scan in lidar.iter_scans():
    print(f"Got {len(scan.points)} points")
    for point in scan.points:
        print(f"  {point.angle_deg:.1f}°  {point.range_m:.3f} m  quality={point.quality}")
    break  # remove to keep scanning

lidar.stop()
```

## Command-Line Options

### visualizer.py

| Flag | Default | Description |
|------|---------|-------------|
| `--port` | `COM3` | Serial port |
| `--baud` | auto | Baud rate (auto-detected from `--version` if omitted) |
| `--version` | `2` | LIDAR version: 1, 2, 3, or 4 (see table above) |
| `--mode` | `polar` | `polar` or `cartesian` |
| `--max-range` | `10.0` | Maximum display range in meters |
| `--min-range` | `0.10` | Minimum valid range in meters |

### record_csv.py

| Flag | Default | Description |
|------|---------|-------------|
| `--port` | `COM3` | Serial port |
| `--baud` | auto | Baud rate |
| `--version` | `2` | LIDAR version |
| `-o` / `--output` | `lidar_scan.csv` | Output CSV file path |
| `-n` / `--num-scans` | `10` | Number of 360° scans to record |

## CSPCLidar API Reference

### Constructor

```python
CSPCLidar(
    port="COM3",        # Serial port
    version=2,          # LIDAR model version (1–4)
    baud_rate=None,     # None = auto from version
    min_range=0.10,     # Filter: min distance (m)
    max_range=10.0,     # Filter: max distance (m)
    min_angle=0.0,      # Filter: min angle (degrees)
    max_angle=360.0,    # Filter: max angle (degrees)
)
```

### Methods

| Method | Description |
|--------|-------------|
| `start()` | Open serial port and start the LIDAR motor |
| `stop()` | Stop the motor and close the serial port |
| `iter_scans()` | Generator yielding `LidarScan` objects (one per revolution) |
| `get_one_scan(timeout=5.0)` | Blocking call that returns a single `LidarScan` |

### Data Classes

**`LidarScan`**
- `points` — list of `LidarPoint`
- `scan_freq_hz` — rotation frequency reported by the sensor
- `timestamp` — Python `time.time()` when the scan completed

**`LidarPoint`**
- `angle_deg` — angle in degrees (0–360)
- `range_m` — distance in meters (0 = invalid/no return)
- `quality` — signal quality (0–255, higher = stronger return)

## Troubleshooting

**"Access denied" or "Permission error" on the serial port**  
On Windows, make sure no other program (like the CoordinateDisplay tool) has the port open.  
On Linux, add your user to the `dialout` group: `sudo usermod -aG dialout $USER` then log out and back in.

**No data / empty scans**  
- Verify the correct `--port` and `--baud` values.
- Make sure the LIDAR is powered and spinning.
- Try the default baud rate for your version (see table above) instead of overriding it.

**Checksum errors in the log**  
Occasional checksum mismatches are normal (electrical noise). The driver silently discards bad packets. If most packets fail, check your baud rate setting.

**Matplotlib window is slow or laggy**  
Reduce `--max-range` to zoom in, or switch to `--mode cartesian` which can be lighter with fewer draw elements.
