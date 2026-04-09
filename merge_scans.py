"""
Merge multiple LIDAR CSV scans taken from different known positions into a single room map.

Usage:
    python merge_scans.py scan_config.json -o room_map.png

The JSON config describes each scan file and where the LIDAR was placed:

    {
        "scans": [
            {
                "file": "scan_corner.csv",
                "x": 0.0,
                "y": 0.0,
                "heading_deg": 0.0
            },
            {
                "file": "scan_center.csv",
                "x": 2.5,
                "y": 1.8,
                "heading_deg": 90.0
            }
        ]
    }

- x, y: position of the LIDAR in meters (pick an arbitrary origin, e.g. a room corner)
- heading_deg: rotation of the LIDAR's "forward" direction (0=North/+Y, 90=East/+X)
"""

import json
import csv
import math
import argparse
import sys
import numpy as np
import matplotlib.pyplot as plt


def load_scan_csv(path: str):
    """Load a scan CSV and return list of (angle_deg, range_m, quality)."""
    points = []
    with open(path, "r") as f:
        reader = csv.DictReader(f)
        for row in reader:
            angle = float(row["angle_deg"])
            range_m = float(row["range_m"])
            quality = int(row["quality"])
            if range_m > 0:
                points.append((angle, range_m, quality))
    return points


def transform_scan(points, x_offset, y_offset, heading_deg):
    """
    Transform scan points from LIDAR-local to world coordinates.

    In LIDAR-local frame: 0° = forward (+Y local), angles increase clockwise.
    heading_deg rotates the local frame into the world frame.

    Returns list of (world_x, world_y, quality).
    """
    heading_rad = math.radians(heading_deg)
    world_points = []
    for angle_deg, range_m, quality in points:
        # LIDAR angle: 0=forward, clockwise
        local_rad = math.radians(angle_deg)
        # Local coordinates (forward = +Y_local, right = +X_local)
        lx = range_m * math.sin(local_rad)
        ly = range_m * math.cos(local_rad)
        # Rotate by heading into world frame
        wx = x_offset + lx * math.cos(heading_rad) - ly * math.sin(heading_rad)
        wy = y_offset + lx * math.sin(heading_rad) + ly * math.cos(heading_rad)
        world_points.append((wx, wy, quality))
    return world_points


def main():
    parser = argparse.ArgumentParser(description="Merge LIDAR scans into a room map")
    parser.add_argument("config", help="JSON config file with scan positions")
    parser.add_argument("-o", "--output", default="room_map.png", help="Output image file")
    parser.add_argument("--max-range", type=float, default=10.0, help="Max range filter (m)")
    parser.add_argument("--grid-size", type=float, default=0.05, help="Occupancy grid cell size (m)")
    parser.add_argument("--show", action="store_true", help="Show interactive plot")
    args = parser.parse_args()

    with open(args.config, "r") as f:
        config = json.load(f)

    all_world_points = []
    scan_positions = []

    for i, scan_cfg in enumerate(config["scans"]):
        raw_points = load_scan_csv(scan_cfg["file"])
        # Filter by max range
        raw_points = [(a, r, q) for a, r, q in raw_points if r <= args.max_range]

        world_pts = transform_scan(
            raw_points,
            scan_cfg["x"],
            scan_cfg["y"],
            scan_cfg.get("heading_deg", 0.0),
        )
        all_world_points.extend(world_pts)
        scan_positions.append((scan_cfg["x"], scan_cfg["y"], scan_cfg["file"]))
        print(f"  Scan {i}: {scan_cfg['file']} — {len(world_pts)} points "
              f"at ({scan_cfg['x']}, {scan_cfg['y']}), heading={scan_cfg.get('heading_deg', 0)}°")

    if not all_world_points:
        print("No points loaded. Check your config and CSV files.")
        sys.exit(1)

    xs = np.array([p[0] for p in all_world_points])
    ys = np.array([p[1] for p in all_world_points])
    qs = np.array([p[2] for p in all_world_points])

    print(f"\nTotal: {len(all_world_points)} points")
    print(f"X range: {xs.min():.2f} to {xs.max():.2f} m")
    print(f"Y range: {ys.min():.2f} to {ys.max():.2f} m")

    # ── Plot: scatter map ───────────────────────────────────────────────
    fig, axes = plt.subplots(1, 2, figsize=(16, 8))

    # Left: point cloud colored by quality
    ax1 = axes[0]
    ax1.scatter(xs, ys, s=0.5, c=qs, cmap="viridis", alpha=0.6)
    for sx, sy, name in scan_positions:
        ax1.plot(sx, sy, "r^", markersize=10)
        ax1.annotate(name, (sx, sy), fontsize=7, ha="center", va="bottom",
                     color="red", fontweight="bold")
    ax1.set_aspect("equal")
    ax1.set_xlabel("X (m)")
    ax1.set_ylabel("Y (m)")
    ax1.set_title("Merged Point Cloud")
    ax1.grid(True, alpha=0.3)

    # Right: occupancy grid
    ax2 = axes[1]
    gs = args.grid_size
    x_min, x_max = xs.min() - gs, xs.max() + gs
    y_min, y_max = ys.min() - gs, ys.max() + gs
    nx = int((x_max - x_min) / gs) + 1
    ny = int((y_max - y_min) / gs) + 1
    grid = np.zeros((ny, nx), dtype=np.int32)

    for x, y, _ in all_world_points:
        gx = int((x - x_min) / gs)
        gy = int((y - y_min) / gs)
        if 0 <= gx < nx and 0 <= gy < ny:
            grid[gy, gx] += 1

    ax2.imshow(grid > 0, origin="lower", extent=[x_min, x_max, y_min, y_max],
               cmap="Greys", aspect="equal")
    for sx, sy, name in scan_positions:
        ax2.plot(sx, sy, "r^", markersize=10)
    ax2.set_xlabel("X (m)")
    ax2.set_ylabel("Y (m)")
    ax2.set_title("Occupancy Grid")
    ax2.grid(True, alpha=0.2)

    plt.tight_layout()
    plt.savefig(args.output, dpi=150)
    print(f"\nMap saved to {args.output}")

    if args.show:
        plt.show()


if __name__ == "__main__":
    main()
