"""Hybrid A* and the actual shipped 4,641 holonomic motion templates.

The search and template scoring are reconstructions, not recovered C++ source.
"""
import heapq
import itertools
from pathlib import Path
import numpy as np
import yaml
from scipy.spatial import cKDTree
from .geometry import wrap, rotation, untransform, integrate
from .maps import ROOT, GridMap


def load_config(relative):
    return yaml.safe_load((ROOT / relative).read_text())


class HybridAStar:
    def __init__(self, grid, resolution=None, origin=(0, 0), config=None):
        self.map = grid if isinstance(grid, GridMap) else GridMap(grid, resolution, origin)
        self.c = load_config("opt/robot/share/global_planner/config/config_astar.yaml")
        self.c.update(config or {})
        self.expanded = 0
        self.length = self.c.get("robot_length", .84)
        self.width = self.c.get("robot_width", .50)
        self._free_cache = {}

    def _key(self, p, direction=1):
        # Preserve continuous pose in each node, quantize only the visited key.
        q = np.floor((p[:2] - self.map.origin) / max(self.map.resolution, .2)).astype(int)
        return int(q[0]), int(q[1]), int(np.floor((float(wrap(p[2])) + np.pi) / (np.pi / 18))) % 36, direction

    def _guide(self, goal):
        """2D obstacle-aware guide; weighted search is intentionally nonoptimal."""
        from scipy import ndimage
        occ = self.map.clearance < self.width / 2 + .06
        h, w = occ.shape
        q = self.map.indices(goal[:2])
        distance = np.full((h, w), np.inf)
        if not (0 <= q[0] < w and 0 <= q[1] < h):
            return distance
        distance[q[1], q[0]] = 0
        heap = [(0., int(q[0]), int(q[1]))]
        while heap:
            d, x, y = heapq.heappop(heap)
            if d != distance[y, x]:
                continue
            for dx, dy in ((1,0),(-1,0),(0,1),(0,-1),(1,1),(1,-1),(-1,1),(-1,-1)):
                xx, yy = x + dx, y + dy
                if not (0 <= xx < w and 0 <= yy < h) or occ[yy, xx]:
                    continue
                if dx and dy and (occ[y, xx] or occ[yy, x]):
                    continue
                nd = d + np.hypot(dx, dy) * self.map.resolution
                if nd < distance[yy, xx]:
                    distance[yy, xx] = nd
                    heapq.heappush(heap, (nd, xx, yy))
        return distance

    def _segment(self, p, curvature, direction):
        n = max(2, int(np.ceil(self.c["step_size"] / min(self.c["sample_interval"], .1))))
        delta = self.c["step_size"] / n * direction
        states = []
        for _ in range(n):
            p = integrate(p, [direction, 0., direction * curvature], abs(delta))
            if not self.map.footprint_free(p, self.length, self.width):
                return None
            states.append(p)
        return np.array(states)

    def plan(self, start, goal):
        start, goal = np.asarray(start, float), np.asarray(goal, float)
        self._free_cache.clear()
        if not self.map.footprint_free(start, self.length, self.width) or not self.map.footprint_free(goal, self.length, self.width):
            return np.empty((0, 3))
        guide = self._guide(goal)

        def heuristic(p):
            x, y = self.map.indices(p[:2])
            d = guide[y, x] if 0 <= y < guide.shape[0] and 0 <= x < guide.shape[1] else np.inf
            if not np.isfinite(d):
                return np.inf
            heading = np.arctan2(goal[1]-p[1], goal[0]-p[0])
            # calcuNodeCost has the observed 1-cos(bearing-yaw) term.
            return d + self.c["weight_heading"] * (1-np.cos(heading-p[2]))

        counter = itertools.count()
        heap = [(heuristic(start), next(counter), 0)]
        nodes = [(start, 0., None, np.empty((0, 3)), 1, 0.)]
        best = {self._key(start): 0.}
        self.expanded = 0
        limit = self.c.get("max_expansions", 25000)
        steering = np.linspace(-self.c["max_steer"], self.c["max_steer"], 2 * self.c["num_steerind"] + 1)
        while heap and self.expanded < limit:
            _, _, index = heapq.heappop(heap)
            p, cost, parent, seg, direct, prev_steer = nodes[index]
            if cost > best.get(self._key(p, direct), np.inf) + 1e-8:
                continue
            self.expanded += 1
            dist = np.linalg.norm(goal[:2]-p[:2])
            if dist < self.c.get("connector_distance", .85):
                count = max(2, int(np.ceil(dist/.05)))
                # Quadruped can translate and rotate independently at the end.
                delta_yaw = float(wrap(goal[2]-p[2]))
                count = max(count, int(np.ceil(abs(delta_yaw)/.08)))
                tail = p + np.linspace(0, 1, count+1)[1:, None] * np.r_[goal[:2]-p[:2], delta_yaw]
                if all(self.map.footprint_free(q, self.length, self.width) for q in tail):
                    pieces = [tail]
                    while index is not None:
                        node = nodes[index]
                        pieces.append(node[3])
                        index = node[2]
                    return np.vstack([start[None]] + pieces[::-1])
            for direction in (1, -1):
                for steer in steering:
                    segment = self._segment(p.copy(), float(steer), direction)
                    if segment is None:
                        continue
                    end = segment[-1]
                    x, y = self.map.indices(end[:2])
                    obs = max(0., 1. - self.map.clearance[y, x])
                    step = self.c["step_size"] * (self.c["cost_backward"] if direction < 0 else 1.)
                    step *= self.c["cost_steer"] if abs(steer) > .05 else 1.
                    step += self.c["cost_steerchange"] * abs(steer-prev_steer) + self.c["cost_gear"] * obs
                    if direction != direct:
                        step += self.c["cost_gear"]
                    newcost = cost + step  # no cost_reduce: prevents negative/cyclic path preference
                    key = self._key(end, direction)
                    if newcost >= best.get(key, np.inf):
                        continue
                    best[key] = newcost
                    nodes.append((end, newcost, index, segment, direction, steer))
                    score = self.c["weight_a"] * newcost + self.c["weight_b"] * heuristic(end)
                    heapq.heappush(heap, (score, next(counter), len(nodes)-1))
        return np.empty((0, 3))


class TemplatePlanner:
    """Select actual vendor trajectories; return body vx, vy, yaw-rate."""
    def __init__(self, config=None):
        self.c = load_config("opt/robot/share/planner/config/localplanner.yaml")
        self.c.update(config or {})
        folder = ROOT / "opt/robot/share/planner/paths/first"
        p = np.loadtxt(folder / "pathList.ply")
        e = np.loadtxt(folder / "path_end.ply")
        if p.shape != (46410, 4) or e.shape != (4641, 8):
            raise ValueError("Shipped motion template dimensions differ")
        if not np.array_equal(p[:, 3].astype(int), np.repeat(np.arange(4641), 10)):
            raise ValueError("Unordered path template ids")
        self.points = p[:, :2].reshape(4641, 10, 2)
        self.ends, self.velocity = e[:, :2], e[:, 4:7]
        self.yaws = e[:, 3]
        self.last = np.zeros(3)
        self.selected_id = 1215
        self.state = "idle"
        self.radius = self.c.get("collision_radius", np.hypot(.84, .50)/2 + .06)
        self.times = np.linspace(.1, 1., 10)

    def _safe(self, pose, cmd, obstacle_tree):
        if obstacle_tree is None:
            return True
        # Test the returned command including braking distance, not just the selected template.
        duration = max(1., np.linalg.norm(cmd[:2]) / max(.1, self.c.get("brake_acceleration", 1.)))
        poses = np.array([integrate(pose, cmd, t) for t in np.arange(0., duration+.025, .025)])
        return np.min(obstacle_tree.query(poses[:, :2])[0]) > self.radius

    def command(self, pose, path, obstacles, dt=.1):
        pose, path = np.asarray(pose), np.asarray(path)
        obstacles = np.asarray(obstacles).reshape(-1, 2)
        tree = cKDTree(obstacles) if len(obstacles) else None
        if len(path) == 0:
            self.state, self.last = "no_path", np.zeros(3)
            return self.last.copy()
        distance = np.linalg.norm(path[-1, :2]-pose[:2])
        yaw_error = float(wrap(path[-1, 2]-pose[2]))
        if distance < self.c["xy_tolerance"]:
            cmd = np.array([0., 0., np.clip(1.5*yaw_error, -.7, .7)])
            self.state = "final_yaw"
            if abs(yaw_error) < self.c["yaw_tolerance"]:
                cmd[:] = 0
                self.state = "done"
        elif distance < self.c["dwa_fine_tune_distance"]:
            target = untransform(path[-1:, :2], pose)[0]
            cmd = np.r_[np.clip(target, [-.4,-.3], [.4,.3]), np.clip(yaw_error, -.6, .6)]
            self.state = "fine_tune"
        else:
            nearest = int(np.argmin(np.linalg.norm(path[:, :2]-pose[:2], axis=1)))
            remaining = path[nearest:]
            distance_along = np.r_[0., np.cumsum(np.linalg.norm(np.diff(remaining[:, :2], axis=0), axis=1))]
            lookahead = min(self.c["lookAheadDis"], distance_along[-1])
            target_index = int(np.searchsorted(distance_along, lookahead))
            target = untransform(remaining[target_index:target_index+1, :2], pose)[0]
            bearing = np.arctan2(target[1], target[0])
            cost = self.c["weight_goal"] * np.linalg.norm(self.ends-target, axis=1)
            cost += self.c["weight_yaw"] * np.abs(wrap(self.yaws-bearing))
            cost += self.c["weight_spdy"] * np.abs(self.velocity[:, 1])
            cost += .10 * np.linalg.norm(self.velocity-self.last, axis=1)
            valid = (self.velocity[:, 0] <= self.c["maxSpeedX"]) & (self.velocity[:, 0] >= -.2)
            valid &= np.abs(self.velocity[:, 1]) <= self.c["maxSpeedY"]
            valid &= np.abs(self.velocity[:, 2]) <= self.c["maxTheta"]
            if tree is not None:
                # Exact template coordinates, conservative circumscribed robot footprint.
                world = self.points @ rotation(pose[2]).T + pose[:2]
                clearance = tree.query(world.reshape(-1, 2))[0].reshape(4641, 10).min(axis=1)
                valid &= clearance > self.radius
                cost += self.c["weight_ob1"] * np.maximum(0., .9-clearance)
                cost += self.c["weight_ob2"] * np.maximum(0., .7-clearance)
                cost += self.c["weight_ob3"] * np.maximum(0., .6-clearance)
            cost[~valid] = np.inf
            self.selected_id = int(np.argmin(cost))
            cmd = self.velocity[self.selected_id].copy() if np.isfinite(cost[self.selected_id]) else np.zeros(3)
            self.state = "track" if np.isfinite(cost[self.selected_id]) else "blocked"
        # Vendor x_acc_increment is per control cycle. Apply symmetrical simulation limit.
        inc = self.c["x_acc_increment"] * dt / .1
        cmd[:2] = np.clip(cmd[:2], self.last[:2]-inc, self.last[:2]+inc)
        if not self._safe(pose, cmd, tree):
            cmd = np.zeros(3)
            self.state = "blocked"
        self.last = cmd
        return cmd.copy()


LocalPlanner = TemplatePlanner


class LinePlanner:
    """Evidence-guided AlignLine/TrackXY/NearGoalFinetune/FinalYaw states."""
    def __init__(self, config=None):
        self.c = load_config("opt/robot/share/planner/config/localplanner.yaml")
        self.c.update(config or {})
        self.state = "AlignLine"
        self.last_v = 0.

    def command(self, pose, goal, obstacles=(), dt=.1):
        target = untransform(np.asarray(goal)[None, :2], pose)[0]
        distance = np.linalg.norm(target)
        yaw_error = float(wrap(goal[2]-pose[2]))
        line_error = np.arctan2(target[1], target[0])
        cmd = np.zeros(3)
        if distance <= self.c["xy_tolerance"]:
            self.state = "Done" if abs(yaw_error) <= self.c["yaw_tolerance"] else "FinalYaw"
            if self.state != "Done":
                cmd[2] = np.clip(1.5*yaw_error, -self.c["handle_turn_fixed_yaw"], self.c["handle_turn_fixed_yaw"])
        elif distance < self.c["r_align"]:
            self.state = "NearGoalFinetune"
            cmd[:2] = np.clip(target, [-.25,-.3],[.25,.3])
        elif abs(line_error) > .35:
            self.state = "AlignLine"
            cmd[2] = np.sign(line_error) * self.c["handle_turn_fixed_yaw"]
        else:
            self.state = "TrackXY"
            cmd[0] = min(self.c["maxSpeedX"], self.c["barking_deceleration"] * distance)
            cmd[0] = min(cmd[0], self.last_v + self.c["x_acc_increment"] * dt/.1)
            cmd[2] = np.clip(self.c["turn_yaw_kp"]*line_error, -self.c["maxTheta"], self.c["maxTheta"])
        obs = np.asarray(obstacles).reshape(-1, 2)
        if len(obs):
            tree = cKDTree(obs)
            swept = np.array([integrate(pose, cmd, t)[:2] for t in np.arange(0., 1.05, .05)])
            if tree.query(swept)[0].min() < np.hypot(.84,.5)/2+.06:
                cmd[:] = 0
                self.state = "Blocked"
        self.last_v = cmd[0]
        return cmd
