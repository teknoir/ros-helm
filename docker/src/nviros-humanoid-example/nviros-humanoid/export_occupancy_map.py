#!/usr/bin/env python3
"""Export a 2D occupancy map of an Isaac Sim scene, for planning warehouse routes.

Run inside the Isaac Sim container (headless):

  ./python.sh /ros_ws/teknoir-artifacts/nviros-humanoid/export_occupancy_map.py \
      --scene full_warehouse --out /ros_ws/maps/warehouse --cell 0.1 \
      --z-min 0.1 --z-max 2.0 --bounds -30 -30 30 30

Bounds are metres around the world origin (0, 0): XMIN YMIN XMAX YMAX.

Outputs in --out:
  map.pgm   P5 grayscale (occupied 0, free 254, unknown 205; north is up)
  map.yaml  ROS map_server metadata (image, resolution, origin, thresholds)
  map.png   colour preview with the robot start marked

NOTE: the isaacsim.asset.gen.omap API used here was written from the docs and
has NOT been verified on the robot yet (see the example README). If the binding
name, generator settings or the buffer encoding differ on your Isaac Sim build,
the printed raw-value summary and the error messages below say where.
"""

import argparse
import os
import sys

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

from scenes import scene_usd

parser = argparse.ArgumentParser()
parser.add_argument("--scene", choices=("full_warehouse", "flat_grid"), default="full_warehouse")
parser.add_argument("--out", required=True, help="output directory for map.pgm, map.yaml and map.png")
parser.add_argument("--cell", type=float, default=0.1, help="occupancy cell size [m]")
parser.add_argument("--z-min", type=float, default=0.1, help="lowest z to sample [m]")
parser.add_argument("--z-max", type=float, default=2.0, help="highest z to sample [m]")
parser.add_argument(
    "--bounds",
    type=float,
    nargs=4,
    default=[-30.0, -30.0, 30.0, 30.0],
    metavar=("XMIN", "YMIN", "XMAX", "YMAX"),
    help="map bounds in metres around the world origin",
)
parser.add_argument("--start-x", type=float, default=-5.0, help="robot start x marked on map.png")
parser.add_argument("--start-y", type=float, default=-5.0, help="robot start y marked on map.png")
args, _unknown = parser.parse_known_args()
_ignored_args = [arg for arg in _unknown if not arg.startswith("--/")]  # "--/" = Kit settings
if _ignored_args:
    print(f"[args] warning: ignoring unknown arguments: {_ignored_args}")

if args.cell <= 0.0:
    raise SystemExit("--cell must be positive")
if args.z_max <= args.z_min:
    raise SystemExit("--z-max must be greater than --z-min")
x_min, y_min, x_max, y_max = args.bounds
if x_max <= x_min or y_max <= y_min:
    raise SystemExit("--bounds must be XMIN YMIN XMAX YMAX with XMAX > XMIN and YMAX > YMIN")

os.makedirs(args.out, exist_ok=True)

# -----------------------------------------------------------------------------
# Isaac Sim must be imported AFTER SimulationApp is created
# -----------------------------------------------------------------------------
from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": True})

import carb  # noqa: F401
import omni.physx
import omni.timeline
import omni.usd
import numpy as np
import cv2

from isaacsim.core.api import World
from isaacsim.core.utils.extensions import enable_extension
from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.storage.native import get_assets_root_path


def _call(what, fn, *call_args, **call_kwargs):
    try:
        return fn(*call_args, **call_kwargs)
    except Exception as exc:
        raise RuntimeError(f"occupancy map: {what} failed: {exc}") from exc


# Enable the occupancy map extension (5.x name, older name as fallback).
_enabled_ext = None
for _ext in ("isaacsim.asset.gen.omap", "omni.isaac.occupancy_map"):
    try:
        enable_extension(_ext)
        _enabled_ext = _ext
        print(f"[omap] enabled extension: {_ext}")
        break
    except Exception as _exc:  # try the next name
        print(f"[omap] could not enable {_ext}: {_exc}")
if _enabled_ext is None:
    raise RuntimeError(
        "occupancy map: could not enable isaacsim.asset.gen.omap or omni.isaac.occupancy_map"
    )

try:
    from isaacsim.asset.gen.omap.bindings import _omap
except ImportError:
    try:
        from omni.isaac.occupancy_map.bindings import _occupancy_map as _omap
    except ImportError as exc:
        raise RuntimeError(f"occupancy map: no occupancy map python binding available: {exc}") from exc

simulation_app.update()

# -----------------------------------------------------------------------------
# Load the scene the same way as warehouse_humanoid_ros2_teleop.py
# -----------------------------------------------------------------------------
assets_root = get_assets_root_path()
if not assets_root:
    raise RuntimeError("get_assets_root_path() returned None/empty; check the Isaac Sim asset root")

scene_path = scene_usd(assets_root, args.scene)
print(f"[omap] loading scene {args.scene}: {scene_path}")
add_reference_to_stage(scene_path, "/World/Warehouse")

world = World(stage_units_in_meters=1.0)
world.reset()
world.step(render=False)  # one physics step so PhysX has the scene
timeline = omni.timeline.get_timeline_interface()
timeline.play()

stage_id = omni.usd.get_context().get_stage_id()

# -----------------------------------------------------------------------------
# Generate the 2D occupancy map
# -----------------------------------------------------------------------------
generator = _call(
    "creating the omap generator",
    _omap.Generator,
    omni.physx.get_physx_interface(),
    stage_id,
)
_call("update_settings", generator.update_settings, args.cell, 4, 5, 6)
_call(
    "set_transform",
    generator.set_transform,
    (0.0, 0.0, 0.0),
    (x_min, y_min, args.z_min),
    (x_max, y_max, args.z_max),
)
_call("generate2d", generator.generate2d)

buffer = np.asarray(_call("get_buffer", generator.get_buffer)).reshape(-1).astype(np.int16)
dims = np.asarray(_call("get_dimensions", generator.get_dimensions)).reshape(-1).astype(np.int64)
min_bound = np.asarray(_call("get_min_bound", generator.get_min_bound)).reshape(-1).astype(np.float64)

if dims.size < 2:
    raise RuntimeError(f"occupancy map: unexpected get_dimensions() = {dims!r}")
nx, ny = int(dims[0]), int(dims[1])
if buffer.size != nx * ny:
    raise RuntimeError(
        f"occupancy map: buffer has {buffer.size} cells but dimensions are {nx}x{ny}; "
        "adjust --bounds/--cell or check the generator API on this Isaac build"
    )

if min_bound.size >= 2:
    map_min_x, map_min_y = float(min_bound[0]), float(min_bound[1])
else:
    map_min_x, map_min_y = x_min, y_min

unique, counts = np.unique(buffer, return_counts=True)
print("[omap] raw occupancy values: " + ", ".join(f"{int(v)}:{int(c)}" for v, c in zip(unique, counts)))

OCCUPIED, FREE = 4, 5  # the values passed to update_settings above (unknown = 6)
if not np.any(buffer == OCCUPIED) and not np.any(buffer == FREE):
    raise RuntimeError("occupancy map: the buffer has no occupied or free cells; check --bounds and --z-min/--z-max")


def _positions(name):
    """World (x, y) of the cells the generator reports as `name`, as an (N, 2) array."""
    points = _call(name, getattr(generator, name))
    return np.array([[float(p[0]), float(p[1])] for p in points], dtype=np.float64).reshape(-1, 2)


# Build the image from world coordinates rather than trusting the buffer's row order:
# row 0 is the top of the image (+y, north), column 0 is min x. Encoding follows
# ROS map_server: occupied 0, free 254, unknown 205.
grid = np.full((ny, nx), 205, dtype=np.uint8)
for value, points in ((254, _positions("get_free_positions")), (0, _positions("get_occupied_positions"))):
    cols = np.floor((points[:, 0] - map_min_x) / args.cell).astype(np.int64)
    rows = ny - 1 - np.floor((points[:, 1] - map_min_y) / args.cell).astype(np.int64)
    keep = (cols >= 0) & (cols < nx) & (rows >= 0) & (rows < ny)
    grid[rows[keep], cols[keep]] = value
print(f"[omap] image cells: free {int(np.sum(grid == 254))}, occupied {int(np.sum(grid == 0))}, unknown {int(np.sum(grid == 205))}")

pgm_path = os.path.join(args.out, "map.pgm")
with open(pgm_path, "wb") as handle:
    handle.write(f"P5\n{nx} {ny}\n255\n".encode("ascii"))
    handle.write(grid.tobytes())

yaml_path = os.path.join(args.out, "map.yaml")
with open(yaml_path, "w", encoding="utf-8") as handle:
    handle.write("# Generated by export_occupancy_map.py\n")
    handle.write("image: map.pgm\n")
    handle.write(f"resolution: {float(args.cell):.6f}\n")
    handle.write(f"origin: [{map_min_x:.6f}, {map_min_y:.6f}, 0.0]\n")
    handle.write("negate: 0\n")
    handle.write("occupied_thresh: 0.65\n")
    handle.write("free_thresh: 0.196\n")

png_path = os.path.join(args.out, "map.png")
vis = cv2.cvtColor(grid, cv2.COLOR_GRAY2BGR)
start_col = int((args.start_x - map_min_x) / args.cell)
start_row = ny - 1 - int((args.start_y - map_min_y) / args.cell)
cv2.circle(vis, (start_col, start_row), 5, (0, 200, 0), 2)
cv2.putText(vis, "start", (start_col + 7, start_row + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 200, 0), 1)
if not cv2.imwrite(png_path, vis):
    raise RuntimeError(f"occupancy map: could not write {png_path}")

print(f"[omap] wrote {pgm_path}, {yaml_path}, {png_path}")
print(f"[omap] size {nx}x{ny} cells at {args.cell} m, origin ({map_min_x:.2f}, {map_min_y:.2f})")

simulation_app.close()
