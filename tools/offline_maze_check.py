import argparse
import math
import os
import sys
import xml.etree.ElementTree as ET

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from uav_core.config import experiment_values, load_params, load_route
from uav_core.grid import OCCUPIED, GridMap
from uav_core.mission import offsets_to_targets
from uav_core.planner import make_planner
from uav_core.route_planning import plan_segment

BUILTIN_WALLS = [(-10, 0, 20, 0.2, 90), (0, -10, 20, 0.2, 0), (10, -1.5, 17, 0.2, 90), (0, 10, 20, 0.2, 0),
                 (1.5, -7, 17, 0.2, 0), (-7, 0, 14, 0.2, 90), (3, -4, 14, 0.2, 0), (-4, 0, 8, 0.2, 90),
                 (4.5, -1, 11, 0.2, 0), (-1, 3, 8, 0.2, 90), (-4, 8.5, 3, 0.2, 90), (0, 4, 2, 0.2, 0),
                 (6, 7, 8, 0.2, 0), (5, 4.5, 5, 0.2, 90)]
RES, ORIGIN, SIZE = 0.05, -11.0, 22.0


def default_sdf():
    workspace = os.environ.get("ARDU_WS", os.path.join(os.path.expanduser("~"), "ardu_ws"))
    return os.path.join(workspace, "install", "ardupilot_gz_gazebo", "share", "ardupilot_gz_gazebo",
                        "worlds", "maze.sdf")


def _pose(element):
    node = element.find("pose") if element is not None else None
    if node is None or not node.text:
        return 0.0, 0.0, 0.0
    values = [float(v) for v in node.text.split()]
    yaw = math.radians(values[5]) if node.get("degrees") == "true" else values[5]
    return values[0], values[1], yaw


def _compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2]


def walls_from_sdf(path):
    walls = []
    for model in ET.parse(path).getroot().iter("model"):
        model_pose = _pose(model)
        for link in model.findall("link"):
            link_pose = _compose(model_pose, _pose(link))
            for collision in link.findall("collision"):
                box = collision.find("geometry/box/size")
                if box is None:
                    continue
                sx, sy, _ = (float(v) for v in box.text.split())
                if sx > 50:
                    continue
                x, y, yaw = _compose(link_pose, _pose(collision))
                walls.append((x, y, sx, sy, math.degrees(yaw)))
    return walls


def build_grid(walls):
    cells = int(SIZE / RES)
    data = np.zeros((cells, cells), dtype=np.int16)
    xs = ORIGIN + (np.arange(cells) + 0.5) * RES
    grid_x, grid_y = np.meshgrid(xs, xs)
    for cx, cy, length, thick, yaw in walls:
        c, s = math.cos(math.radians(-yaw)), math.sin(math.radians(-yaw))
        dx, dy = grid_x - cx, grid_y - cy
        local_x, local_y = c * dx - s * dy, s * dx + c * dy
        data[(abs(local_x) <= length / 2) & (abs(local_y) <= thick / 2)] = OCCUPIED
    return GridMap(data, RES, ORIGIN, ORIGIN)


def run(grid, params, offsets, sign, margin):
    planner = make_planner(params["algorithm"])
    blocked = grid.blocked_mask(margin)
    position, total, report = (0.0, 0.0), 0.0, []
    for target in offsets_to_targets((0.0, 0.0), offsets, sign):
        out = plan_segment(grid, position, target, planner, margin, params["smoothing"], blocked=blocked)
        if not out.found:
            report.append(f"  ({target[0]:+.1f}, {target[1]:+.1f}): NO PATH ({out.reason})")
            break
        total += out.length
        report.append(f"  ({target[0]:+.1f}, {target[1]:+.1f}): ok, {out.length:.2f} m, "
                      f"expanded {out.expanded_cells}, turns {out.turns}")
        position = target
    return report, total


def main():
    parser = argparse.ArgumentParser(description='Offline check without ROS: rasterise the maze walls, plan the route of the variant with both')
    parser.add_argument("--sdf", default=default_sdf())
    args = parser.parse_args()
    params = load_params(os.path.join(ROOT, "config", "params.yaml"))
    offsets = load_route(os.path.join(ROOT, "config", "routes.yaml"), params["route"])
    if os.path.isfile(args.sdf):
        walls, source = walls_from_sdf(args.sdf), args.sdf
    else:
        walls, source = BUILTIN_WALLS, "built-in copy"
    print(f"walls: {len(walls)} ({source}); route {params['route']}, algorithm {params['algorithm']}")
    grid = build_grid(walls)
    for sign in (1.0, -1.0):
        for margin in experiment_values(params["safe_margin"]):
            lines, total = run(grid, params, offsets, sign, margin)
            print(f"offset_sign={sign:+.0f} safe_margin={margin}")
            print("\n".join(lines), f"\n  total {total:.2f} m")


if __name__ == "__main__":
    main()
