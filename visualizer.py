"""
Real-time LIDAR Visualizer using matplotlib.
Displays a polar plot that updates live with each scan.
"""

import math
import signal
import sys
import argparse
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation

from cspc_lidar import CSPCLidar, LidarScan, VERSION_M1C1_MINI_V2


class LidarVisualizer:
    """Real-time polar/cartesian LIDAR point cloud display."""

    def __init__(self, lidar: CSPCLidar, mode: str = "polar", max_range: float = 10.0):
        self.lidar = lidar
        self.mode = mode
        self.max_range = max_range
        self._latest_scan: "LidarScan | None" = None
        self._scan_iter = None

    def _setup_polar(self):
        self.fig, self.ax = plt.subplots(subplot_kw={"projection": "polar"}, figsize=(8, 8))
        self.ax.set_title("CSPC LIDAR — Real-Time Scan", va="bottom", fontsize=12)
        self.ax.set_ylim(0, self.max_range)
        self.ax.set_theta_zero_location("N")
        self.ax.set_theta_direction(-1)  # clockwise
        self.scatter = self.ax.scatter([], [], s=2, c=[], cmap="viridis", vmin=0, vmax=255)
        self.text = self.ax.text(0.02, 0.98, "", transform=self.ax.figure.transFigure,
                                 fontsize=9, verticalalignment="top", family="monospace")

    def _setup_cartesian(self):
        self.fig, self.ax = plt.subplots(figsize=(8, 8))
        self.ax.set_title("CSPC LIDAR — Real-Time Scan (XY)", fontsize=12)
        self.ax.set_xlim(-self.max_range, self.max_range)
        self.ax.set_ylim(-self.max_range, self.max_range)
        self.ax.set_aspect("equal")
        self.ax.set_xlabel("X (m)")
        self.ax.set_ylabel("Y (m)")
        self.ax.grid(True, alpha=0.3)
        self.scatter = self.ax.scatter([], [], s=2, c=[], cmap="viridis", vmin=0, vmax=255)
        # Draw range circles
        for r in np.arange(1, self.max_range + 1, 1):
            circle = plt.Circle((0, 0), r, fill=False, color="gray", alpha=0.2, linestyle="--")
            self.ax.add_patch(circle)
        # Mark origin
        self.ax.plot(0, 0, "r+", markersize=10)
        self.text = self.ax.text(0.02, 0.98, "", transform=self.ax.figure.transFigure,
                                 fontsize=9, verticalalignment="top", family="monospace")

    def _update(self, frame):
        """Animation callback — fetch next scan and update plot."""
        try:
            scan = next(self._scan_iter)
        except StopIteration:
            return (self.scatter, self.text)

        if not scan.points:
            return (self.scatter, self.text)

        angles = np.array([p.angle_deg for p in scan.points])
        ranges = np.array([p.range_m for p in scan.points])
        qualities = np.array([p.quality for p in scan.points])

        if self.mode == "polar":
            theta = np.radians(angles)
            self.scatter.set_offsets(np.column_stack([theta, ranges]))
        else:
            theta = np.radians(angles)
            x = ranges * np.sin(theta)
            y = ranges * np.cos(theta)
            self.scatter.set_offsets(np.column_stack([x, y]))

        self.scatter.set_array(qualities)

        info = (f"Points: {len(scan.points)}  "
                f"Freq: {scan.scan_freq_hz:.0f} Hz  "
                f"Range: {ranges.min():.2f}–{ranges.max():.2f} m")
        self.text.set_text(info)

        return (self.scatter, self.text)

    def run(self):
        """Start the LIDAR, open the visualization window, and run until closed."""
        if self.mode == "polar":
            self._setup_polar()
        else:
            self._setup_cartesian()

        self.lidar.start()
        self._scan_iter = self.lidar.iter_scans()

        # Update at ~15 FPS (66ms interval) — fast enough for smooth display
        self.anim = FuncAnimation(
            self.fig,
            self._update,
            interval=66,
            blit=False,
            cache_frame_data=False,
        )

        def on_close(event):
            self.lidar.stop()

        self.fig.canvas.mpl_connect("close_event", on_close)

        plt.tight_layout()
        plt.show()

        # Ensure cleanup if window closed
        self.lidar.stop()


def main():
    parser = argparse.ArgumentParser(
        description="CSPC M1C1 Mini LIDAR — Real-time Python Visualizer",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Examples:
  python visualizer.py --port COM3 --version 2 --baud 230400
  python visualizer.py --port /dev/ttyUSB0 --mode cartesian
  python visualizer.py --port COM5 --max-range 5.0
        """,
    )
    parser.add_argument("--port", default="COM3", help="Serial port (default: COM3)")
    parser.add_argument("--baud", type=int, default=None, help="Baud rate (auto-detected from version if omitted)")
    parser.add_argument("--version", type=int, default=2, choices=[1, 2, 3, 4],
                        help="LIDAR version: 1=M1C1_v1, 2=M1C1_v2 (default), 3=Coin+, 4=Coin_D2")
    parser.add_argument("--mode", default="polar", choices=["polar", "cartesian"],
                        help="Visualization mode (default: polar)")
    parser.add_argument("--max-range", type=float, default=10.0, help="Max display range in meters (default: 10)")
    parser.add_argument("--min-range", type=float, default=0.10, help="Min valid range in meters (default: 0.10)")
    args = parser.parse_args()

    lidar = CSPCLidar(
        port=args.port,
        version=args.version,
        baud_rate=args.baud,
        min_range=args.min_range,
        max_range=args.max_range,
    )

    # Graceful Ctrl+C handling
    def signal_handler(sig, frame):
        print("\nStopping LIDAR...")
        lidar.stop()
        sys.exit(0)

    signal.signal(signal.SIGINT, signal_handler)

    viz = LidarVisualizer(lidar, mode=args.mode, max_range=args.max_range)
    viz.run()


if __name__ == "__main__":
    main()
