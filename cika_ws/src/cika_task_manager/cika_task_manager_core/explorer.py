"""
explorer.py
────────────────────────────────────────────────────────────────────────────
Where to look next for waste, when the task manager has no target.

The map (nav_msgs/OccupancyGrid, from SLAM or the map server) is divided into
square cells of `cell` metres. For every cell the explorer remembers when the
camera last looked at it: mark_seen() is called a few times a second with the
robot's pose and marks the cells inside the camera's view cone (within range,
not hidden behind an occupied map cell).

A cell is interesting when
  - it is mostly free floor and the camera hasn't looked at it for
    revisit_time (waste can turn up anywhere, so the floor is patrolled again), or
  - it is mostly unknown, next to free floor, and the camera has never looked
    that way (the edge of the map: exploration while SLAM builds it).

pick_goal() returns the reachable free spot from which the most interesting
cells are in camera range, less a cost per metre of travel. Reachable: at least
`clearance` from any occupied map cell, and connected to the robot through
free floor at least robot_radius from obstacles, so the robot is never sent
into a gap it doesn't fit through (between two racks, say). The task manager
drives there and turns a full circle to look around, then calls visited():
whatever the goal was chosen for counts as looked at, even if something
blocked the view, so the robot never keeps returning to a place it can't see.

With first_pass=True, floor counts as looked at once seen at all (no revisits):
pick_goal() then returns None once the whole reachable map has been looked at,
which is how the task manager knows the mission is done.

Plain numpy, no ROS: the node owns subscriptions, TF and Nav2.
"""

import math
from dataclasses import dataclass, field

import numpy as np
from scipy import ndimage

OCCUPIED = 65  # OccupancyGrid value from which a cell blocks the view and the robot
FREE = 25      # below this a cell is free floor (-1 is unknown)


@dataclass
class Goal:
    x: float
    y: float
    yaw: float
    gain: int                                  # interesting cells in view from here
    cells: list = field(default_factory=list)  # their keys


class Explorer:

    def __init__(self, cell=1.0, view_range=3.5, view_min=0.9, hfov=1.2,
                 revisit_time=300.0, clearance=0.8, robot_radius=0.45, dist_weight=1.0,
                 min_goal_dist=1.0, fail_time=120.0, fail_radius=1.5, step=0.5, min_gain=4):
        self.cell = cell                  # m, side of a cell
        self.view_range = view_range      # m, the detector is reliable up to here
        self.view_min = view_min          # m, nearer floor is below the camera's view
        self.hfov = hfov                  # rad
        self.revisit_time = revisit_time  # s, free floor is looked at again after this
        self.clearance = clearance        # m, no occupied map cell this close to a goal
        self.robot_radius = robot_radius  # m, narrower gaps don't connect free floor
        self.dist_weight = dist_weight    # interesting cells per metre of travel
        self.min_goal_dist = min_goal_dist
        self.fail_time = fail_time        # s, a goal Nav2 failed on is skipped this long...
        self.fail_radius = fail_radius    # m, ...with any other goal this close to it
        self.step = step                  # m, spacing of the candidate goals
        self.min_gain = min_gain          # cells; a spot with fewer in view isn't worth the trip

        self.seen: dict[tuple[int, int], float] = {}  # cell → last time looked at
        self._failed: list[tuple[float, float, float]] = []  # (x, y, expiry)
        self.map = None

    # ── Map ───────────────────────────────────────────────────────────────────
    def set_map(self, msg):
        info = msg.info
        self.map = np.asarray(msg.data, dtype=np.int16).reshape(info.height, info.width)
        self.res = info.resolution
        self.ox = info.origin.position.x  # slam_toolbox and map_server: no origin rotation
        self.oy = info.origin.position.y

        # Free / unknown fraction of every cell, as (ny, nx) arrays from cell (i0, j0).
        h, w = self.map.shape
        ix = np.floor((self.ox + (np.arange(w) + 0.5) * self.res) / self.cell).astype(int)
        iy = np.floor((self.oy + (np.arange(h) + 0.5) * self.res) / self.cell).astype(int)
        self.i0, self.j0 = ix.min(), iy.min()
        nx, ny = ix.max() - self.i0 + 1, iy.max() - self.j0 + 1
        flat = ((iy - self.j0)[:, None] * nx + (ix - self.i0)[None, :]).ravel()
        g = self.map.ravel()
        per_cell = (self.cell / self.res) ** 2

        def frac(mask):
            return np.bincount(flat, weights=mask.astype(float), minlength=nx * ny).reshape(ny, nx) / per_cell
        self.free_frac = frac((g >= 0) & (g < FREE))
        self.unk_frac = frac(g < 0)

    def _key_ok(self, i, j) -> bool:
        return 0 <= i - self.i0 < self.free_frac.shape[1] and 0 <= j - self.j0 < self.free_frac.shape[0]

    def _centre(self, i, j):
        return (i + 0.5) * self.cell, (j + 0.5) * self.cell

    def _value(self, x, y) -> int:
        """Map value at (x, y); unknown outside the map."""
        c = int((x - self.ox) / self.res)
        r = int((y - self.oy) / self.res)
        if 0 <= r < self.map.shape[0] and 0 <= c < self.map.shape[1]:
            return int(self.map[r, c])
        return -1

    def _line_of_sight(self, x0, y0, x1, y1) -> bool:
        """No occupied map cell between the two points (unknown doesn't block).
        Stops half a cell short: the end point's own cell may hold an obstacle."""
        d = math.hypot(x1 - x0, y1 - y0) - self.cell / 2
        if d <= 0:
            return True
        n = int(d / (self.res / 2)) + 1
        t = np.linspace(0.0, d / math.hypot(x1 - x0, y1 - y0), n)
        c = ((x0 + t * (x1 - x0) - self.ox) / self.res).astype(int)
        r = ((y0 + t * (y1 - y0) - self.oy) / self.res).astype(int)
        ok = (r >= 0) & (r < self.map.shape[0]) & (c >= 0) & (c < self.map.shape[1])
        return not np.any(self.map[r[ok], c[ok]] >= OCCUPIED)

    # ── What the camera has seen ──────────────────────────────────────────────
    def mark_seen(self, x, y, yaw, now):
        """Mark the cells in the camera's view from robot pose (x, y, yaw)."""
        if self.map is None:
            return
        r = self.view_range
        for i in range(math.floor((x - r) / self.cell), math.floor((x + r) / self.cell) + 1):
            for j in range(math.floor((y - r) / self.cell), math.floor((y + r) / self.cell) + 1):
                if not self._key_ok(i, j):
                    continue
                cx, cy = self._centre(i, j)
                d = math.hypot(cx - x, cy - y)
                if not self.view_min <= d <= r:
                    continue
                bearing = math.atan2(cy - y, cx - x) - yaw
                if abs(math.atan2(math.sin(bearing), math.cos(bearing))) > self.hfov / 2:
                    continue
                if self._line_of_sight(x, y, cx, cy):
                    self.seen[(i, j)] = now

    def _interesting(self, now, first_pass=False) -> np.ndarray:
        """(ny, nx) bool: cells worth looking at."""
        ny, nx = self.free_frac.shape
        last = np.full((ny, nx), -np.inf)
        for (i, j), t in self.seen.items():
            if self._key_ok(i, j):
                last[j - self.j0, i - self.i0] = t
        floor = self.free_frac >= 0.25
        stale = floor & (np.isinf(last) if first_pass else now - last > self.revisit_time)
        near_floor = np.zeros_like(floor)
        near_floor[1:, :] |= floor[:-1, :]
        near_floor[:-1, :] |= floor[1:, :]
        near_floor[:, 1:] |= floor[:, :-1]
        near_floor[:, :-1] |= floor[:, 1:]
        frontier = (self.unk_frac >= 0.25) & near_floor & np.isinf(last)
        return stale | frontier

    # ── Goals ─────────────────────────────────────────────────────────────────
    @staticmethod
    def _disk(radius_cells):
        r = int(math.ceil(radius_cells))
        yy, xx = np.mgrid[-r:r + 1, -r:r + 1]
        return xx * xx + yy * yy <= radius_cells * radius_cells

    def _reachable(self, x, y):
        """(h, w) bool: free cells the robot's centre can get to from (x, y)."""
        occ = self.map >= OCCUPIED
        blocked = ndimage.binary_dilation(occ, structure=self._disk(self.robot_radius / self.res))
        free = (self.map >= 0) & (self.map < FREE) & ~blocked
        labels, _ = ndimage.label(free, structure=np.ones((3, 3)))
        # The robot's own cell can be off that floor (close to something, or not
        # yet mapped): take the nearest labelled cell within a metre.
        c = int((x - self.ox) / self.res)
        r = int((y - self.oy) / self.res)
        k = int(1.0 / self.res)
        win = labels[max(r - k, 0):r + k + 1, max(c - k, 0):c + k + 1]
        rr, cc = np.nonzero(win)
        if len(rr) == 0:
            return np.zeros_like(free)
        r0, c0 = max(r - k, 0), max(c - k, 0)
        n = np.argmin((rr + r0 - r) ** 2 + (cc + c0 - c) ** 2)
        return labels == win[rr[n], cc[n]]

    def pick_goal(self, x, y, now, first_pass=False) -> Goal | None:
        """Best place to look from, for a robot at (x, y); None if nothing is worth it.
        first_pass: only floor never looked at counts, no revisits."""
        if self.map is None:
            return None
        self._failed = [f for f in self._failed if f[2] > now]
        js, is_ = np.nonzero(self._interesting(now, first_pass))
        if len(js) == 0:
            return None
        keys = [(int(i) + self.i0, int(j) + self.j0) for i, j in zip(is_, js)]
        centres = np.array([self._centre(i, j) for i, j in keys])

        # Candidates: a lattice over the map; free, clear of obstacles, not failed.
        h, w = self.map.shape
        reach = self._reachable(x, y)
        if not reach.any():
            return None
        near = ndimage.binary_dilation(self.map >= OCCUPIED,
                                       structure=self._disk(self.clearance / self.res))
        ok = reach & ~near
        cands = []
        for gy in np.arange(self.oy + self.step / 2, self.oy + h * self.res, self.step):
            for gx in np.arange(self.ox + self.step / 2, self.ox + w * self.res, self.step):
                d = math.hypot(gx - x, gy - y)
                if d < self.min_goal_dist:
                    continue
                c = int((gx - self.ox) / self.res)
                r = int((gy - self.oy) / self.res)
                if not (0 <= r < h and 0 <= c < w and ok[r, c]):
                    continue
                if any(math.hypot(gx - fx, gy - fy) < self.fail_radius for fx, fy, _ in self._failed):
                    continue
                cands.append((gx, gy, d))
        if not cands:
            return None
        cand = np.array(cands)

        # Rough gain (range only) for all, then line of sight for the best few.
        dist = np.hypot(cand[:, None, 0] - centres[None, :, 0], cand[:, None, 1] - centres[None, :, 1])
        in_range = (dist >= self.view_min) & (dist <= self.view_range)
        rough = in_range.sum(axis=1) - self.dist_weight * cand[:, 2]
        best = None
        for n in np.argsort(-rough)[:15]:
            gx, gy, d = cand[n]
            cells = [m for m in np.nonzero(in_range[n])[0]
                     if self._line_of_sight(gx, gy, *centres[m])]
            if len(cells) < self.min_gain:
                continue
            score = len(cells) - self.dist_weight * d
            if best is None or score > best[0]:
                best = (score, gx, gy, cells)
        if best is None:
            return None
        _, gx, gy, cells = best
        mx, my = centres[cells].mean(axis=0)
        return Goal(float(gx), float(gy), math.atan2(my - gy, mx - gx), len(cells),
                    [keys[m] for m in cells])

    def visited(self, goal: Goal, now):
        """The robot looked around from goal: what it was chosen for counts as seen."""
        for key in goal.cells:
            self.seen[key] = now

    def any_failed(self, now) -> bool:
        """True while goals Nav2 failed on are being skipped (they may be reachable later)."""
        return any(f[2] > now for f in self._failed)

    def failed(self, goal: Goal, now):
        self._failed.append((goal.x, goal.y, now + self.fail_time))
