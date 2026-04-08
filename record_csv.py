"""
Save scans to CSV for offline analysis.
Each row: timestamp, angle_deg, range_m, quality
"""

import csv
import time
import argparse
import signal
import sys

from cspc_lidar import CSPCLidar


def main():
    parser = argparse.ArgumentParser(description="Record LIDAR scans to CSV")
    parser.add_argument("--port", default="COM3")
    parser.add_argument("--baud", type=int, default=None)
    parser.add_argument("--version", type=int, default=2, choices=[1, 2, 3, 4])
    parser.add_argument("--output", "-o", default="lidar_scan.csv")
    parser.add_argument("--num-scans", "-n", type=int, default=10, help="Number of scans to record")
    args = parser.parse_args()

    lidar = CSPCLidar(port=args.port, version=args.version, baud_rate=args.baud)

    def signal_handler(sig, frame):
        print("\nStopping...")
        lidar.stop()
        sys.exit(0)

    signal.signal(signal.SIGINT, signal_handler)

    lidar.start()

    with open(args.output, "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["timestamp", "scan_id", "angle_deg", "range_m", "quality"])

        print(f"Recording {args.num_scans} scans to {args.output}...")
        for scan_id, scan in enumerate(lidar.iter_scans()):
            if scan_id >= args.num_scans:
                break
            for p in scan.points:
                writer.writerow([
                    f"{scan.timestamp:.6f}",
                    scan_id,
                    f"{p.angle_deg:.3f}",
                    f"{p.range_m:.4f}",
                    p.quality,
                ])
            print(f"  Scan {scan_id + 1}/{args.num_scans}: {len(scan.points)} points")

    lidar.stop()
    print(f"Done. Saved to {args.output}")


if __name__ == "__main__":
    main()
