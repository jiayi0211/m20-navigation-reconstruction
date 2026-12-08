"""Hybrid A* and the actual shipped 4,641 holonomic motion templates.

The search and template scoring are reconstructions, not recovered C++ source.
"""
import heapq
import itertools
from pathlib import Path
import numpy as np
import yaml
from scipy import ndimage
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra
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
        self.length = float(self.c.get("robot_length", .84))
        self.width = float(self.c.get("robot_width", .50))
        self.margin = float(self.c.get("footprint_margin", .03))
        # Exact geometric clearance bounds for sound O(1) fast-path screening.
        self._r_outer = float(np.hypot(self.length / 2 + self.margin, self.width / 2 + self.margin))
        self._r_inner = float(self.width / 2 + self.margin)
        # Precompute body-frame footprint sample points for exact checks in the boundary band.
        xs = np.linspace(-self.length / 2 - self.margin, self.length / 2 + self.margin,
                         max(3, int(np.ceil((self.length + 2 * self.margin) / (self.map.resolution * .7))) + 1))
        ys = np.linspace(-self.width / 2 - self.margin, self.width / 2 + self.margin,
                         max(3, int(np.ceil((self.width + 2 * self.margin) / (self.map.resolution * .7))) + 1))
        gx, gy = np.meshgrid(xs, ys)
        self._footprint_local = np.c_[gx.ravel(), gy.ravel()]

    def _footprint_free_exact(self, p):
        """Sound collision check: O(1) clearance bounds + exact continuous footprint test."""
        q = self.map.indices(p[:2])
        h, w = self.map.occupied.shape
        if not (0 <= q[0] < w and 0 <= q[1] < h):
            return False
        clr = float(self.map.clearance[q[1], q[0]])
        cell_diag = self.map.resolution * np.sqrt(2.0)
        if clr > self._r_outer + cell_diag:
            return True
        if clr < self._r_inner - cell_diag:
            return False
        world = self._footprint_local @ rotation(p[2]).T + p[:2]
        return not self.map.blocked(world).any()

    def _key(self, p, direction=1):
        # Preserve continuous pose in each node, quantize only the visited key.
        q = np.floor((p[:2] - self.map.origin) / max(self.map.resolution, .2)).astype(int)
        return int(q[0]), int(q[1]), int(np.floor((float(wrap(p[2])) + np.pi) / (np.pi / 18))) % 36, direction

    def _guide(self, goal):
        """2D obstacle-aware guide via sparse C-level Dijkstra."""
        occ = self.map.clearance < self.width / 2 + .06
        h, w = occ.shape
        q = self.map.indices(goal[:2])
        distance = np.full((h, w), np.inf)
        if not (0 <= q[0] < w and 0 <= q[1] < h) or occ[q[1], q[0]]:
            return distance
        free = ~occ
        ids = np.arange(h * w, dtype=np.int32).reshape(h, w)
        rows, cols, weights = [], [], []
        res = float(self.map.resolution)
        diag = res * np.sqrt(2.0)

        # Horizontal edges
        m = free[:, :-1] & free[:, 1:]
        u, v = ids[:, :-1][m], ids[:, 1:][m]
        rows.extend([u, v]); cols.extend([v, u]); weights.extend([np.full(len(u), res)] * 2)
        # Vertical edges
        m = free[:-1, :] & free[1:, :]
        u, v = ids[:-1, :][m], ids[1:, :][m]
        rows.extend([u, v]); cols.extend([v, u]); weights.extend([np.full(len(u), res)] * 2)
        # Diagonal edges (no corner cutting)
        m = free[:-1, :-1] & free[1:, 1:] & free[:-1, 1:] & free[1:, :-1]
        u, v = ids[:-1, :-1][m], ids[1:, 1:][m]
        rows.extend([u, v]); cols.extend([v, u]); weights.extend([np.full(len(u), diag)] * 2)
        m = free[:-1, 1:] & free[1:, :-1] & free[:-1, :-1] & free[1:, 1:]
        u, v = ids[:-1, 1:][m], ids[1:, :-1][m]
        rows.extend([u, v]); cols.extend([v, u]); weights.extend([np.full(len(u), diag)] * 2)

        graph = coo_matrix(
            (np.concatenate(weights), (np.concatenate(rows), np.concatenate(cols))),
            shape=(h * w, h * w),
        ).tocsr()
        dist_flat = dijkstra(graph, directed=False, indices=int(q[1] * w + q[0]))
        return dist_flat.reshape(h, w)

    def _segment(self, p, curvature, direction):
        n = max(2, int(np.ceil(self.c["step_size"] / min(self.c["sample_interval"], .1))))
        delta = self.c["step_size"] / n * direction
        states = []
        for _ in range(n):
            p = integrate(p, [direction, 0., direction * curvature], abs(delta))
            if not self._footprint_free_exact(p):
                return None
            states.append(p)
        return np.array(states)

    def plan(self, start, goal):
        start, goal = np.asarray(start, float), np.asarray(goal, float)
        if not self._footprint_free_exact(start) or not self._footprint_free_exact(goal):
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
                if all(self._footprint_free_exact(q) for q in tail):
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
    """Select actual vendor trajectories; return body vx, vy, yaw-rate.

    Uses a 2-circle covering footprint for the 0.84m x 0.50m quadruped body,
    local ROI distance-field screening with exact local-KDTree top-K verification,
    and linear-deceleration braking checks.
    """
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
        self.times = np.linspace(.1, 1., 10)

        # Two-circle covering of the 0.84m x 0.50m rectangular body (+ margin).
        self.robot_length = float(self.c.get("robot_length", .84))
        self.robot_width = float(self.c.get("robot_width", .50))
        self.footprint_margin = float(self.c.get("footprint_margin", .04))
        if "collision_radius" in (config or {}):
            self._circle_offsets = np.array([0.0])
            self.radius = float(self.c["collision_radius"])
        else:
            half_seg = self.robot_length / 4.0
            self._circle_offsets = np.array([-half_seg, half_seg])
            self.radius = float(np.hypot(half_seg, self.robot_width / 2.0) + self.footprint_margin)

        # Precompute velocity-valid subset and exact 2-circle body-frame centers.
        vel_mask = ((self.velocity[:, 0] <= self.c["maxSpeedX"]) &
                    (self.velocity[:, 0] >= -.2) &
                    (np.abs(self.velocity[:, 1]) <= self.c["maxSpeedY"]) &
                    (np.abs(self.velocity[:, 2]) <= self.c["maxTheta"]))
        self._valid_ids = np.flatnonzero(vel_mask)
        self._valid_ends = self.ends[self._valid_ids]
        self._valid_yaws = self.yaws[self._valid_ids]
        self._valid_vel = self.velocity[self._valid_ids]
        valid_pts = self.points[self._valid_ids]  # (M, 10, 2)
        # Verified: e[:, 3] == wz * 1.0, so heading at t_k is t_k * wz.
        step_yaws = self._valid_vel[:, 2:3] * self.times[None, :]  # (M, 10)
        headings = np.stack([np.cos(step_yaws), np.sin(step_yaws)], axis=-1)  # (M, 10, 2)
        circles = [valid_pts + off * headings for off in self._circle_offsets]
        self._circle_pts = np.concatenate(circles, axis=1)  # (M, 10*C, 2)
        self._max_reach = float(np.linalg.norm(self._circle_pts, axis=-1).max()) if len(self._valid_ids) else 2.0
        self._edt_res = float(self.c.get("local_edt_resolution", .05))
        self._verify_top_k = int(self.c.get("verify_top_k", 12))

    def _footprint_centers(self, poses):
        """Return world-frame circle centers for an array of SE2 poses (N, 3)."""
        poses = np.atleast_2d(poses)
        if len(self._circle_offsets) == 1 and self._circle_offsets[0] == 0.0:
            return poses[:, :2]
        headings = np.c_[np.cos(poses[:, 2]), np.sin(poses[:, 2])]
        return np.vstack([poses[:, :2] + off * headings for off in self._circle_offsets])

    def _local_obstacles(self, pose, obstacles):
        if len(obstacles) == 0:
            return obstacles
        roi = self._max_reach + self.radius + 1.0
        diff = np.abs(obstacles - pose[:2])
        return obstacles[(diff[:, 0] <= roi) & (diff[:, 1] <= roi)]

    def _local_edt(self, pose, local_obs):
        """Build a fast local Euclidean distance field centered on pose[:2]."""
        res = self._edt_res
        roi = self._max_reach + self.radius + 0.9
        half = int(np.ceil(roi / res))
        size = 2 * half + 1
        occ = np.zeros((size, size), dtype=bool)
        if len(local_obs):
            idx = np.rint((local_obs - pose[:2]) / res).astype(int) + half
            valid = (idx[:, 0] >= 0) & (idx[:, 0] < size) & (idx[:, 1] >= 0) & (idx[:, 1] < size)
            occ[idx[valid, 1], idx[valid, 0]] = True
        if not occ.any():
            return np.full((size, size), roi + 1.0), half
        return ndimage.distance_transform_edt(~occ) * res, half

    def _safe(self, pose, cmd, obstacle_tree, dt=.1):
        """Verify 2-circle footprint safety over reaction step + linear-deceleration braking."""
        if obstacle_tree is None:
            return True
        speed = float(np.linalg.norm(cmd[:2]))
        yaw_rate = abs(float(cmd[2]))
        brake_acc = max(.1, float(self.c.get("brake_acceleration", 1.0)))
        brake_w = max(.2, float(self.c.get("brake_angular_acceleration", 1.5)))
        t_brake = max(speed / brake_acc, yaw_rate / brake_w, .25)
        step_dt = .05
        cur = np.asarray(pose, float).copy()
        poses = [cur.copy()]
        # Reaction interval at commanded velocity.
        n_react = max(1, int(np.ceil(dt / step_dt)))
        dt_r = dt / n_react
        for _ in range(n_react):
            cur = integrate(cur, cmd, dt_r)
            poses.append(cur.copy())
        # Linear deceleration to full stop.
        n_brake = max(1, int(np.ceil(t_brake / step_dt)))
        dt_b = t_brake / n_brake
        for k in range(n_brake):
            scale = max(0.0, 1.0 - (k + 0.5) / n_brake)
            cur = integrate(cur, cmd * scale, dt_b)
            poses.append(cur.copy())
        centers = self._footprint_centers(np.asarray(poses))
        return float(np.min(obstacle_tree.query(centers)[0])) > self.radius

    def command(self, pose, path, obstacles, dt=.1):
        pose, path = np.asarray(pose, float), np.asarray(path, float)
        obstacles = np.asarray(obstacles, float).reshape(-1, 2)
        local_obs = self._local_obstacles(pose, obstacles)
        tree = cKDTree(local_obs) if len(local_obs) else None
        if len(path) == 0:
            self.state, self.last = "no_path", np.zeros(3)
            return self.last.copy()
        distance = float(np.linalg.norm(path[-1, :2] - pose[:2]))
        yaw_error = float(wrap(path[-1, 2] - pose[2]))
        if distance < self.c["xy_tolerance"]:
            cmd = np.array([0., 0., np.clip(1.5 * yaw_error, -.7, .7)])
            self.state = "final_yaw"
            if abs(yaw_error) < self.c["yaw_tolerance"]:
                cmd[:] = 0
                self.state = "done"
        elif distance < self.c["dwa_fine_tune_distance"]:
            target = untransform(path[-1:, :2], pose)[0]
            cmd = np.r_[np.clip(target, [-.4, -.3], [.4, .3]), np.clip(yaw_error, -.6, .6)]
            self.state = "fine_tune"
        else:
            nearest = int(np.argmin(np.linalg.norm(path[:, :2] - pose[:2], axis=1)))
            remaining = path[nearest:]
            distance_along = np.r_[0., np.cumsum(np.linalg.norm(np.diff(remaining[:, :2], axis=0), axis=1))]
            lookahead = min(self.c["lookAheadDis"], distance_along[-1])
            target_index = int(np.searchsorted(distance_along, lookahead))
            target = untransform(remaining[target_index:target_index + 1, :2], pose)[0]
            bearing = np.arctan2(target[1], target[0])

            base_cost = self.c["weight_goal"] * np.linalg.norm(self._valid_ends - target, axis=1)
            base_cost += self.c["weight_yaw"] * np.abs(wrap(self._valid_yaws - bearing))
            base_cost += self.c["weight_spdy"] * np.abs(self._valid_vel[:, 1])
            base_cost += .10 * np.linalg.norm(self._valid_vel - self.last, axis=1)

            if tree is not None and len(self._valid_ids):
                rot_t = rotation(pose[2]).T
                # Stage 1: Fast local EDT screening across all velocity-valid templates.
                edt, half = self._local_edt(pose, local_obs)
                res = self._edt_res
                rel_pts = self._circle_pts @ rot_t  # (M, 10*C, 2) relative to pose[:2]
                grid_idx = np.rint(rel_pts / res).astype(int) + half
                size = edt.shape[0]
                np.clip(grid_idx, 0, size - 1, out=grid_idx)
                edt_clr = edt[grid_idx[:, :, 1], grid_idx[:, :, 0]].min(axis=1)
                # Conservative half-cell diagonal buffer prevents false-negative pruning.
                cell_diag = 0.5 * np.sqrt(2.0) * res
                screened = edt_clr + cell_diag > self.radius

                # Keep surface-clearance penalty bands equivalent to original thresholds.
                ob1_th = self.radius + .35
                ob2_th = self.radius + .15
                ob3_th = self.radius + .05
                est_cost = base_cost.copy()
                est_cost += self.c["weight_ob1"] * np.maximum(0., ob1_th - edt_clr)
                est_cost += self.c["weight_ob2"] * np.maximum(0., ob2_th - edt_clr)
                est_cost += self.c["weight_ob3"] * np.maximum(0., ob3_th - edt_clr)
                est_cost[~screened] = np.inf

                # Stage 2: Exact local-KDTree 2-circle verification on top-K candidates.
                finite = np.flatnonzero(np.isfinite(est_cost))
                chosen_local = None
                if len(finite):
                    k = min(self._verify_top_k, len(finite))
                    top_part = finite[np.argpartition(est_cost[finite], k - 1)[:k]]
                    top_sorted = top_part[np.argsort(est_cost[top_part])]
                    best_exact_cost = np.inf
                    for idx in top_sorted:
                        world_c = rel_pts[idx] + pose[:2]
                        exact_clr = float(tree.query(world_c)[0].min())
                        if exact_clr <= self.radius:
                            continue
                        exact_cost = float(base_cost[idx]
                                           + self.c["weight_ob1"] * max(0., ob1_th - exact_clr)
                                           + self.c["weight_ob2"] * max(0., ob2_th - exact_clr)
                                           + self.c["weight_ob3"] * max(0., ob3_th - exact_clr))
                        if exact_cost < best_exact_cost:
                            best_exact_cost = exact_cost
                            chosen_local = idx
                if chosen_local is not None:
                    self.selected_id = int(self._valid_ids[chosen_local])
                    cmd = self._valid_vel[chosen_local].copy()
                    self.state = "track"
                else:
                    cmd = np.zeros(3)
                    self.state = "blocked"
            elif len(self._valid_ids):
                best_local = int(np.argmin(base_cost))
                self.selected_id = int(self._valid_ids[best_local])
                cmd = self._valid_vel[best_local].copy()
                self.state = "track"
            else:
                cmd = np.zeros(3)
                self.state = "blocked"

        # Vendor x_acc_increment is per control cycle. Apply symmetric limits on vx, vy, and wz.
        inc_xy = self.c["x_acc_increment"] * dt / .1
        inc_w = self.c.get("w_acc_increment", .35) * dt / .1
        cmd[:2] = np.clip(cmd[:2], self.last[:2] - inc_xy, self.last[:2] + inc_xy)
        cmd[2] = float(np.clip(cmd[2], self.last[2] - inc_w, self.last[2] + inc_w))
        if not self._safe(pose, cmd, tree, dt=dt):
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
