"""Plots the map with the planned A* path and the odometry path for each run.

Usage:
    python3 plot_paths.py                         # plot every run folder in this directory
    python3 plot_paths.py HardPathManhattanReal   # plot only the given run folder(s)
    python3 plot_paths.py --show                  # also display the figures

Each run folder needs astarWaypoints.csv and robotPose.csv (or robot_pose.csv
for the in-lab runs). Figures are saved to plots/<run folder>_path.png.
Does not need ROS to run.
"""
import argparse
import csv
import re
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

WAYPOINT_FILE = "astarWaypoints.csv"
POSE_FILES = ("robotPose.csv", "robot_pose.csv")  # sim and in-lab file names
OCCUPIED_BELOW = 10  # pixel values below this are obstacles, same as mapUtilities.py
MARGIN = 0.4  # padding around the plot in m


def read_xy(filename):
    """Read the x and y columns of a logged CSV into an (N, 2) array."""
    with open(filename, newline="") as file:
        reader = csv.reader(file, skipinitialspace=True)
        next(reader, None)  # skip header
        points = [[float(row[0]), float(row[1])] for row in reader if row]
    if not points:
        raise ValueError(f"{filename} contains no data")
    return np.array(points)


def read_map(yaml_file):
    """Load the map image and its resolution and origin from the yaml file.

    The .pgm file should be in the same folder with the same name as the yaml.
    """
    text = Path(yaml_file).read_text()
    resolution = float(re.search(r"resolution:\s*(\S+)", text).group(1))
    origin = re.search(r"origin:\s*\[([^\]]+)\]", text).group(1).split(",")

    # Parse the binary PGM header (width, height, max value), skipping comments
    data = Path(yaml_file).with_suffix(".pgm").read_bytes()
    header = re.match(
        rb"P5\s+(?:#[^\n]*\n\s*)*(\d+)\s+(\d+)\s+(?:#[^\n]*\n\s*)*(\d+)\s", data)
    if header is None:
        raise ValueError(f"{yaml_file}: map image is not a binary (P5) PGM")
    width, height = int(header.group(1)), int(header.group(2))
    image = np.frombuffer(
        data, np.uint8, count=width * height, offset=header.end())
    return (image.reshape(height, width), resolution,
            float(origin[0]), float(origin[1]))


def find_pose_file(run):
    """Return the pose log in a run folder, or None if there isn't one."""
    for name in POSE_FILES:
        if (run / name).is_file():
            return run / name
    return None


def run_title(run):
    """Build the plot title from the folder name.

    e.g. HardPathManhattanReal -> In-Lab (Real Robot): Hard Path, Manhattan Heuristic
    Folder names that don't match this pattern are just split into words.
    """
    name = run.resolve().name
    match = re.fullmatch(r"(\w+)Path(Manhattan|Euclidean)(Real|Sim)", name)
    if match is None:
        return re.sub(r"(?<=[a-z])(?=[A-Z])", " ", name)
    path, heuristic, source = match.groups()
    source = {"Real": "In-Lab (Real Robot)", "Sim": "Simulation"}[source]
    return f"{source}: {path} Path, {heuristic} Heuristic"


def plot_run(run, map_file, output_dir):
    """Plot one run (map, planned path, odometry, start and goal) and save it."""
    pose_file = find_pose_file(run)
    if pose_file is None or not (run / WAYPOINT_FILE).is_file():
        raise FileNotFoundError(
            f"{run} needs {WAYPOINT_FILE} and one of {', '.join(POSE_FILES)}")

    planned = read_xy(run / WAYPOINT_FILE)
    odometry = read_xy(pose_file)
    image, resolution, origin_x, origin_y = read_map(map_file)
    height, width = image.shape

    figure, axis = plt.subplots(figsize=(9, 6.5))

    # Draw only the occupied pixels. Row 0 of the image is the top of the map
    # and the yaml origin is the bottom left corner, so the extent puts the
    # image in world coordinates.
    occupied = image < OCCUPIED_BELOW
    axis.imshow(np.ma.masked_where(~occupied, np.zeros(image.shape)),
                cmap="gray", vmin=0, vmax=1, origin="upper",
                interpolation="nearest", zorder=1,
                extent=(origin_x, origin_x + width * resolution,
                        origin_y, origin_y + height * resolution))
    # imshow doesn't add a legend entry, so add one with an empty plot
    axis.plot([], [], "s", color="black", label="Map obstacles")

    axis.plot(*planned.T, "--", color="#257de0", linewidth=2, zorder=3,
              label="Planned path (A*)")
    axis.plot(*odometry.T, "-", color="#f47230", linewidth=2, zorder=2,
              label="Odometry path")

    # Start and end come from odometry, goal is the last A* waypoint
    marker = dict(linestyle="none", markeredgecolor="black", zorder=4)
    axis.plot(*odometry[0], "o", color="white", markersize=10,
              label="Robot start", **marker)
    axis.plot(*planned[-1], "*", color="gold", markersize=17,
              label="Goal pose", **marker)
    axis.plot(*odometry[-1], "D", color="white", markersize=6,
              label="Robot end", **marker)

    # The map image has a lot of empty space around the room, so zoom to the
    # obstacles and paths. Percentiles ignore a few stray obstacle pixels.
    rows, columns = np.nonzero(occupied)
    obstacles = np.column_stack((origin_x + (columns + 0.5) * resolution,
                                 origin_y + (height - rows - 0.5) * resolution))
    bounds = np.percentile(obstacles, (0.5, 99.5), axis=0)
    points = np.vstack((bounds, planned, odometry))
    low, high = points.min(axis=0) - MARGIN, points.max(axis=0) + MARGIN
    axis.set_xlim(low[0], high[0])
    axis.set_ylim(low[1], high[1])
    axis.set_aspect("equal")

    axis.set_title(f"{run_title(run)}\nPlanned and odometry paths")
    axis.set_xlabel("X position (m)")
    axis.set_ylabel("Y position (m)")
    axis.grid(True, color="0.85", linewidth=0.8)
    axis.set_axisbelow(True)
    # Legend goes below the plot so it doesn't cover the map
    axis.legend(loc="upper center", bbox_to_anchor=(0.5, -0.1), ncol=3)
    figure.tight_layout()

    output_dir.mkdir(parents=True, exist_ok=True)
    output = output_dir / f"{run.resolve().name}_path.png"
    figure.savefig(output, dpi=200, bbox_inches="tight")
    print(f"saved {output}")


def main():
    here = Path(__file__).resolve().parent
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("runs", nargs="*", type=Path, help="run folders")
    parser.add_argument("--map", type=Path, default=here / "room.yaml")
    parser.add_argument("--output", type=Path, default=here / "plots")
    parser.add_argument("--show", action="store_true")
    args = parser.parse_args()

    # With no folders given, plot every folder that has both log files
    runs = args.runs or sorted(
        d for d in here.iterdir()
        if (d / WAYPOINT_FILE).is_file() and find_pose_file(d))
    if not runs:
        parser.error("no run folders found")
    for run in runs:
        plot_run(run, args.map, args.output)
    if args.show:
        plt.show()


if __name__ == "__main__":
    main()
