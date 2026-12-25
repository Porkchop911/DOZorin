"""Explore, map, relocalize and navigate a simulated lab with the robot's own code. No robot or ROS needed.

    python tools/sim_demo.py                      # prints the numbers
    python tools/sim_demo.py --gif sim_demo.gif   # also draws the run (needs opencv-python and pillow)

1. Explore: frontier selection, A*, the holonomic controller, scan-matching odometry and
   scan-to-map correction build a map of a room the robot has never seen.
2. Relocalize: the robot is moved to a random spot without being told, and has to find itself
   on the map it made (coarse scan search, then the particle filter).
3. Navigate: it plans to a goal on that map and drives there on its own pose estimate.

The simulator adds wheel slip and lidar noise. Every estimate is compared with the simulator's true pose.
"""
from __future__ import annotations

import argparse
import math
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "hwr_core"), str(ROOT / "tools")]

from hwr_core.exploration import find_frontiers  # noqa: E402
from hwr_core.localization import ParticleFilter  # noqa: E402
from hwr_core.mapping import LogOddsGrid, ScanMapMapper, compose, inverse  # noqa: E402
from hwr_core.matching import scan_to_points  # noqa: E402
from hwr_core.navigation import Costmap, HolonomicController, astar, simplify_path  # noqa: E402
from hwr_core.odometry import ScanOdometry  # noqa: E402
from sim2d import (LIDAR_BEAMS, LIDAR_FOV_MAX, LIDAR_FOV_MIN, LIDAR_MAX_RANGE,  # noqa: E402
                   LIDAR_YAW_OFFSET, OccupancyMap, Sim2D)

DT = 0.05            # s per simulation tick
SCAN_EVERY = 4       # ticks per lidar scan (5 Hz)
RES = 0.05           # m per map cell
ROBOT_RADIUS = 0.20
INFLATION = 0.30
BLOCKED = 180        # costmap value of unknown floor: never drive through it


def lab_world() -> OccupancyMap:
    """A 7.0 x 5.0 m room with benches along the walls, two islands and a pillar."""
    room = OccupancyMap.empty_room(7.0, 5.0, RES)

    def block(x0: float, y0: float, x1: float, y1: float) -> None:
        ox, oy = room.origin
        rows = slice(int(round((y0 - oy) / RES)), int(round((y1 - oy) / RES)))
        cols = slice(int(round((x0 - ox) / RES)), int(round((x1 - ox) / RES)))
        room.grid[rows, cols] = True

    block(-3.45, 1.75, -0.4, 2.45)     # bench, back wall
    block(-3.45, -2.45, -2.75, -0.8)   # freezers, left wall
    block(-1.7, -0.75, -0.6, 0.35)     # island 1
    block(1.0, -0.35, 2.1, 0.25)       # island 2
    block(1.5, 1.85, 3.45, 2.45)       # bench, back right
    block(2.85, -2.45, 3.45, -0.9)     # shelf, right wall
    block(-0.9, -2.45, 0.9, -1.95)     # bench, front wall
    block(0.35, 1.0, 0.6, 1.25)        # pillar
    return room


class FastSim(Sim2D):
    """Sim2D with all beams of a scan cast at once."""

    def scan(self) -> tuple[np.ndarray, np.ndarray]:
        angles = np.linspace(LIDAR_FOV_MIN, LIDAR_FOV_MAX, LIDAR_BEAMS)
        world = self.yaw + LIDAR_YAW_OFFSET + angles
        step = self.world.resolution * 0.5
        dist = step * np.arange(1, math.ceil(LIDAR_MAX_RANGE / step) + 1)
        cols = ((self.x + np.outer(np.cos(world), dist) - self.world.origin[0]) / self.world.resolution).astype(int)
        rows = ((self.y + np.outer(np.sin(world), dist) - self.world.origin[1]) / self.world.resolution).astype(int)
        h, w = self.world.grid.shape
        inside = (rows >= 0) & (rows < h) & (cols >= 0) & (cols < w)
        hit = ~inside
        hit[inside] = self.world.grid[rows[inside], cols[inside]]
        first = hit.argmax(axis=1)
        ranges = np.where(hit.any(axis=1), dist[first], LIDAR_MAX_RANGE)
        if self.range_noise_std > 0:
            ranges = np.maximum(0.0, ranges + self.rng.normal(0.0, self.range_noise_std, len(ranges)))
        return angles, ranges


class Run:
    """Simulated robot plus the estimators under test. The map frame starts at the robot's first pose."""

    def __init__(self, seed: int, observer=None):
        self.sim = FastSim(lab_world(), x=-2.6, y=1.1, yaw=-0.5, seed=seed,
                           range_noise_std=0.01, slip=0.08)
        self.start = self.sim.pose
        self.odo = ScanOdometry()
        self.mapper = ScanMapMapper(LogOddsGrid(resolution=RES, size=60))
        self.controller = HolonomicController(max_speed=0.20, max_wz=0.5, goal_tolerance=0.05)
        self.filter: ParticleFilter | None = None
        self.observer = observer
        self.phase = "Exploring"
        self.path: list[tuple[float, float]] = []
        self.ticks = 0
        self.travelled = 0.0
        self.map_errors: list[float] = []
        self._last_odom = self.odo.pose
        self._sense()

    # ---- poses ----------------------------------------------------------------------------
    @property
    def truth(self) -> tuple[float, float, float]:
        """True pose, expressed in the map frame."""
        return compose(inverse(self.start), self.sim.pose)

    @property
    def pose(self) -> tuple[float, float, float]:
        """What the robot believes."""
        if self.filter is not None:                # the filter runs per scan: add the odometry since then
            return compose(self.filter.pose, compose(inverse(self._last_odom), self.odo.pose))
        return compose(self.mapper.map_to_odom, self.odo.pose)

    def error(self) -> tuple[float, float]:
        (x, y, a), (tx, ty, ta) = self.pose, self.truth
        return math.hypot(x - tx, y - ty), abs(math.degrees(math.atan2(math.sin(a - ta), math.cos(a - ta))))

    # ---- one tick -------------------------------------------------------------------------
    def points(self) -> np.ndarray:
        angles, ranges = self.sim.scan()
        return scan_to_points(angles, ranges, LIDAR_MAX_RANGE, sensor_yaw=LIDAR_YAW_OFFSET)

    def _sense(self) -> None:
        points = self.points()
        self.odo.process_scan(points[::3])         # a third of the beams is enough to match on
        if self.filter is None:
            self.mapper.process(self.odo.pose, points[::2])
        else:
            self.filter.predict(compose(inverse(self._last_odom), self.odo.pose))
            self.filter.update(points)
            self.filter.resample_if_needed()
        self._last_odom = self.odo.pose
        self.map_errors.append(self.error()[0])
        if self.observer:
            self.observer(self)

    def tick(self, command: tuple[float, float, float]) -> None:
        x, y, _ = self.sim.pose
        self.sim.step(command, DT)
        self.odo.predict(*self.sim.velocity, DT)
        self.travelled += math.hypot(self.sim.x - x, self.sim.y - y)
        self.ticks += 1
        if self.ticks % SCAN_EVERY == 0:
            self._sense()

    # ---- behaviour ------------------------------------------------------------------------
    def costs(self) -> tuple[np.ndarray, np.ndarray, Costmap]:
        occupancy = self.mapper.grid.occupancy()
        costmap = Costmap(occupancy, RES, tuple(self.mapper.grid.origin), INFLATION, ROBOT_RADIUS)
        return occupancy, costmap.grid(0.0), costmap

    def plan(self, goal: tuple[float, float]) -> bool:
        _, grid, costmap = self.costs()
        cells = astar(grid, costmap.world_to_cell(self.pose[:2]), costmap.world_to_cell(goal),
                      lethal=BLOCKED, allow_trapped_start=True)
        if not cells:
            return False
        origin = self.mapper.grid.origin
        self.path = [tuple(origin + (np.array(c) + 0.5) * RES) for c in simplify_path(grid, cells, BLOCKED)]
        return True

    def drive(self, goal: tuple[float, float], seconds: float) -> bool:
        """Follow A* paths on the estimated pose, planning again as the map grows. True on arrival."""
        for step in range(int(seconds / DT)):
            if step % 20 == 0 and not self.plan(goal):
                return False
            while len(self.path) > 1 and math.dist(self.path[0], self.pose[:2]) < 0.10:
                self.path.pop(0)
            vx, vy, wz, done = self.controller.command(self.pose, self.path[:1])
            if done and len(self.path) == 1:
                return True
            self.tick((vx, vy, wz))
            if self.sim.collided:
                raise RuntimeError("the simulated robot touched an obstacle")
        return False

    def look_around(self) -> None:
        for _ in range(int(2 * math.pi / 0.5 / DT)):   # one turn at 0.5 rad/s
            self.tick((0.0, 0.0, 0.5))

    def explore(self, max_legs: int = 60) -> int:
        given_up: list[tuple[float, float]] = []
        self.look_around()
        for leg in range(max_legs):
            occupancy, grid, _ = self.costs()
            frontiers = find_frontiers(occupancy, RES, tuple(self.mapper.grid.origin), self.pose[:2],
                                       min_cells=8, costmap=grid, robot_yaw=self.pose[2],
                                       excluded_goals=given_up)
            if not frontiers:
                return leg
            goal = frontiers[0].goal
            before = self.ticks
            self.drive(goal, 10.0)                 # then choose again: the map has grown
            if self.ticks == before or math.dist(goal, self.pose[:2]) < 0.15:
                given_up.append(goal)
        return max_legs

    def kidnap(self, x: float, y: float, yaw: float) -> None:
        """Move the robot without telling it, then let it find itself on the finished map."""
        grid = self.mapper.grid
        self.filter = ParticleFilter(grid.occupancy(), RES, tuple(grid.origin), count=500)
        self.path, self.phase = [], "Moved without being told"
        self.sim.x, self.sim.y, self.sim.yaw = x, y, yaw
        self.odo = ScanOdometry()
        self.odo.process_scan(self.points()[::3])
        self._last_odom = self.odo.pose
        for _ in range(12):
            if self.observer:
                self.observer(self)
        self.phase = "Relocalizing"
        self.filter.global_relocalize(self.points())
        self.look_around()


def coverage(run: Run) -> float:
    """Share of the floor the robot can stand on or see that its map marks as free."""
    world, grid = run.sim.world, run.mapper.grid
    free = ~world.grid
    seed = (int((run.sim.y - world.origin[1]) / RES), int((run.sim.x - world.origin[0]) / RES))
    reach, stack = np.zeros_like(free), [seed]
    while stack:                                   # flood fill from the robot: closed-off cells do not count
        r, c = stack.pop()
        if 0 <= r < free.shape[0] and 0 <= c < free.shape[1] and free[r, c] and not reach[r, c]:
            reach[r, c] = True
            stack += [(r + 1, c), (r - 1, c), (r, c + 1), (r, c - 1)]
    rows, cols = np.nonzero(reach)
    ix, iy, ia = inverse(run.start)
    wx, wy = world.origin[0] + (cols + 0.5) * RES, world.origin[1] + (rows + 0.5) * RES
    cells = grid.world_to_cell(np.column_stack((ix + math.cos(ia) * wx - math.sin(ia) * wy,
                                                iy + math.sin(ia) * wx + math.cos(ia) * wy)))
    occupancy = grid.occupancy()
    inside = ((cells >= 0) & (cells < occupancy.shape[::-1])).all(axis=1)
    return float((occupancy[cells[inside, 1], cells[inside, 0]] == 0).sum() / len(cells))


def simulate(seed: int = 1, observer=None) -> dict:
    run = Run(seed, observer)
    result = {"legs": run.explore(), "explore_s": run.ticks * DT, "coverage": coverage(run),
              "map_error_m": float(np.median(run.map_errors))}

    run.kidnap(2.2, -1.6, 2.2)
    result["relocalized_m"], result["relocalized_deg"] = run.error()

    run.phase = "Navigating"
    target = compose(inverse(run.start), (-2.0, -1.7, 0.0))[:2]
    result["arrived"] = run.drive(target, 120.0)
    result["goal_error_m"] = math.dist(run.truth[:2], target)
    result["travelled_m"] = run.travelled
    run.phase = "Arrived" if result["arrived"] else "Did not arrive"
    for _ in range(14):
        if observer:
            observer(run)
    return result


# ---- drawing --------------------------------------------------------------------------------
class Film:
    """Left: the simulated room as it is. Right: only what the robot knows."""

    SCALE, PAD, HEAD = 64, 14, 46
    BG, PANEL, WALL, FREE, UNKNOWN = (20, 17, 14), (34, 29, 24), (205, 196, 186), (62, 54, 46), (34, 29, 24)
    ROBOT, TRAIL, PATH, CLOUD, TEXT, DIM = (90, 200, 255), (140, 120, 60), (120, 230, 120), (110, 110, 255), (240, 236, 232), (165, 155, 145)

    def __init__(self, every: int):
        import cv2
        self.cv2, self.every, self.calls, self.frames = cv2, every, 0, []
        self.world = lab_world()
        self.w, self.h = int(7.0 * self.SCALE), int(5.0 * self.SCALE)
        self.trail: list[tuple[int, int]] = []

    def __call__(self, run: Run) -> None:
        self.calls += 1
        if self.calls % self.every == 0 or run.phase in ("Moved without being told", "Arrived"):
            self.frames.append(self.draw(run))

    def px(self, x: float, y: float) -> tuple[int, int]:
        """World metres to panel pixels, y up."""
        return int((x + 3.5) * self.SCALE), int((2.5 - y) * self.SCALE)

    def robot(self, panel, pose, colour) -> None:
        cv2, (x, y, a) = self.cv2, pose
        centre = self.px(x, y)
        cv2.circle(panel, centre, int(ROBOT_RADIUS * self.SCALE), colour, 2, cv2.LINE_AA)
        cv2.line(panel, centre, self.px(x + 0.28 * math.cos(a), y + 0.28 * math.sin(a)), colour, 2, cv2.LINE_AA)

    def grid_image(self, cells: np.ndarray) -> np.ndarray:
        """Cells of the world-aligned grid (row 0 = lowest y) as a panel."""
        return self.cv2.resize(np.flipud(cells), (self.w, self.h), interpolation=self.cv2.INTER_NEAREST)

    def draw(self, run: Run) -> np.ndarray:
        cv2 = self.cv2
        truth = self.grid_image(np.where(self.world.grid[..., None], np.uint8(self.WALL), np.uint8(self.FREE)))
        angles, ranges = FastSim(self.world, *run.sim.pose).scan()
        heading = run.sim.yaw + LIDAR_YAW_OFFSET + angles
        overlay = truth.copy()
        fan = [self.px(run.sim.x, run.sim.y)] + [self.px(run.sim.x + r * math.cos(b), run.sim.y + r * math.sin(b))
                                                 for r, b in zip(ranges[::3], heading[::3])]
        cv2.fillPoly(overlay, [np.array(fan)], (120, 96, 60), cv2.LINE_AA)
        truth = cv2.addWeighted(overlay, 0.45, truth, 0.55, 0)
        self.robot(truth, run.sim.pose, self.ROBOT)

        # The robot's map, resampled into the world frame only so that both panels line up.
        occupancy, grid = run.mapper.grid.occupancy(), run.mapper.grid
        rows, cols = np.mgrid[0:self.world.grid.shape[0], 0:self.world.grid.shape[1]]
        wx, wy = -3.5 + (cols + 0.5) * RES, -2.5 + (rows + 0.5) * RES
        ix, iy, ia = inverse(run.start)
        mx, my = ix + math.cos(ia) * wx - math.sin(ia) * wy, iy + math.sin(ia) * wx + math.cos(ia) * wy
        cx, cy = ((mx - grid.origin[0]) / RES).astype(int), ((my - grid.origin[1]) / RES).astype(int)
        ok = (cx >= 0) & (cy >= 0) & (cx < occupancy.shape[1]) & (cy < occupancy.shape[0])
        seen = np.full(self.world.grid.shape, -1, np.int8)
        seen[ok] = occupancy[cy[ok], cx[ok]]
        colours = np.full((*seen.shape, 3), self.UNKNOWN, np.uint8)
        colours[seen == 0], colours[seen == 100] = self.FREE, self.WALL
        known = self.grid_image(colours)
        if run.filter is not None and run.phase != "Moved without being told":
            for p in run.filter.particles[::2]:
                x, y, _ = compose(run.start, tuple(p))
                cv2.circle(known, self.px(x, y), 1, self.CLOUD, -1, cv2.LINE_AA)
        if run.path:
            line = [compose(run.start, (*run.pose[:2], 0.0))[:2]] + [compose(run.start, (*p, 0.0))[:2] for p in run.path]
            cv2.polylines(known, [np.array([self.px(*p) for p in line])], False, self.PATH, 2, cv2.LINE_AA)
            cv2.circle(known, self.px(*line[-1]), 5, self.PATH, -1, cv2.LINE_AA)
        if run.phase != "Moved without being told":
            self.robot(known, compose(run.start, run.pose), self.ROBOT)

        frame = np.full((self.h + self.HEAD + self.PAD, 2 * self.w + 3 * self.PAD, 3), self.BG, np.uint8)
        frame[self.HEAD:self.HEAD + self.h, self.PAD:self.PAD + self.w] = truth
        frame[self.HEAD:self.HEAD + self.h, 2 * self.PAD + self.w:2 * self.PAD + 2 * self.w] = known
        font = cv2.FONT_HERSHEY_DUPLEX
        cv2.putText(frame, "Simulated lab", (self.PAD, 30), font, 0.6, self.DIM, 1, cv2.LINE_AA)
        cv2.putText(frame, "What the robot knows", (2 * self.PAD + self.w, 30), font, 0.6, self.DIM, 1, cv2.LINE_AA)
        (tw, _), _ = cv2.getTextSize(run.phase, font, 0.6, 1)
        cv2.putText(frame, run.phase, (frame.shape[1] - self.PAD - tw, 30), font, 0.6, self.TEXT, 1, cv2.LINE_AA)
        return frame

    def save(self, path: str, ms: int) -> None:
        from PIL import Image
        images = [Image.fromarray(f[..., ::-1]) for f in self.frames]
        sample = Image.fromarray(np.vstack([np.asarray(i) for i in images[::max(1, len(images) // 8)]]))
        palette = sample.quantize(96, dither=Image.Dither.NONE)        # one palette, so nothing flickers
        images = [i.quantize(palette=palette, dither=Image.Dither.NONE) for i in images]
        durations = [ms] * (len(images) - 1) + [2500]
        images[0].save(path, save_all=True, append_images=images[1:], duration=durations, loop=0)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--gif", help="also draw the run to this file")
    parser.add_argument("--every", type=int, default=6, help="draw every Nth scan")
    args = parser.parse_args()
    film = Film(args.every) if args.gif else None
    started = time.monotonic()
    result = simulate(args.seed, film)
    print(f"explored in {result['legs']} legs, {result['explore_s']:.0f} s simulated: "
          f"{100 * result['coverage']:.0f}% of the reachable floor mapped, "
          f"median pose error {100 * result['map_error_m']:.1f} cm")
    print(f"relocalized after being moved: {100 * result['relocalized_m']:.1f} cm, {result['relocalized_deg']:.1f} deg off")
    print(f"navigation goal {'reached' if result['arrived'] else 'NOT reached'}, "
          f"{100 * result['goal_error_m']:.1f} cm from it, {result['travelled_m']:.1f} m driven in total")
    if film:
        film.save(args.gif, 90)
        print(f"{args.gif}: {len(film.frames)} frames")
    print(f"done in {time.monotonic() - started:.0f} s")


if __name__ == "__main__":
    main()
