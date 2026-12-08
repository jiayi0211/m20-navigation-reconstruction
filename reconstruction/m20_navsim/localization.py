"""Planar lidar/IMU/odometry fusion, discrete B&B, and health monitoring.

These implementations reconstruct the evidenced algorithm families in SE(2).
They do not claim binary equivalence to the vendor's six-DoF GTSAM stack.
"""
from collections import deque
from dataclasses import dataclass
import heapq
import itertools
import time
import numpy as np
from scipy.spatial import cKDTree
from scipy.optimize import least_squares
import yaml
from .maps import ROOT
from .geometry import rotation, transform, untransform, compose, between, wrap


@dataclass
class Match:
    pose: np.ndarray
    rmse: float
    inlier_ratio: float
    covariance: np.ndarray
    converged: bool
    iterations: int


class PointToLineICP:
    def __init__(self, points, config=None):
        self.points = np.asarray(points, float)[:, :2]
        if len(self.points) < 6:
            raise ValueError("ICP needs at least 6 map points")
        self.tree = cKDTree(self.points)
        self.c = {"max_iterations": 20, "convergence_thresh_rot": 1e-4,
                  "convergence_thresh_trans": 1e-4, "eval_inlier_distance_thresh": .3,
                  "optimization_distance": .667}
        self.c.update(config or {})
        for key in ("convergence_thresh_rot", "convergence_thresh_trans"):
            self.c[key] = float(self.c[key])
        _, ids = self.tree.query(self.points, k=min(9, len(self.points)))
        local = self.points[ids]
        centered = local - local.mean(axis=1, keepdims=True)
        covariance = np.einsum("nki,nkj->nij", centered, centered)
        _, axes = np.linalg.eigh(covariance)
        self.normals = axes[:, :, 0]

    def align(self, scan, initial):
        scan = np.asarray(scan, float).reshape(-1, 2)
        scan = scan[np.isfinite(scan).all(axis=1)]
        p = np.asarray(initial, float).copy()
        covariance = np.eye(3)*1e3
        converged = False
        it = 0
        if len(scan) < 6:
            return Match(p, float("inf"), 0., covariance, False, 0)
        for it in range(1, self.c["max_iterations"]+1):
            rotated = scan @ rotation(p[2]).T
            world = rotated + p[:2]
            distance, ids = self.tree.query(world)
            good = distance < self.c["optimization_distance"]
            if good.sum() < 6:
                break
            n = self.normals[ids[good]]
            error = np.sum((world[good] - self.points[ids[good]])*n, axis=1)
            jac = np.c_[n, n[:, 0]*(-rotated[good, 1]) + n[:, 1]*rotated[good, 0]]
            weight = np.minimum(1., .10 / np.maximum(np.abs(error), 1e-9))
            hessian = jac.T @ (weight[:, None]*jac) + np.eye(3)*1e-6
            delta = -np.linalg.solve(hessian, jac.T @ (weight*error))
            delta[:2] = np.clip(delta[:2], -.25, .25)
            delta[2] = np.clip(delta[2], -.15, .15)
            p += delta
            p[2] = wrap(p[2])
            sigma = max(1e-5, np.mean(error**2))
            covariance = np.linalg.inv(hessian)*sigma
            if np.linalg.norm(delta[:2]) < self.c["convergence_thresh_trans"] and abs(delta[2]) < self.c["convergence_thresh_rot"]:
                converged = True
                break
        distance, ids = self.tree.query(transform(scan, p))
        valid = distance < self.c["eval_inlier_distance_thresh"]
        rmse = np.sqrt(np.mean(distance[valid]**2)) if valid.any() else float("inf")
        return Match(p, float(rmse), float(valid.mean()), covariance, converged, it)


class BranchAndBoundRelocalizer:
    """Translation branch-and-bound with admissible nearest-distance bounds.

    Yaw is enumerated on a discrete lattice. For a translation box, nearest
    distance at its center minus its circumradius bounds every point's distance.
    A point outside threshold+radius cannot match anywhere in that box. Thus
    the count is an upper bound; pruning is valid for this discrete objective.
    """
    def __init__(self, points, resolution=.25, yaw_step=np.deg2rad(5), threshold=.30):
        self.points = np.asarray(points)[:, :2]
        self.tree = cKDTree(self.points)
        self.resolution, self.yaw_step, self.threshold = resolution, yaw_step, threshold

    def search(self, scan, bounds=None, yaw_bounds=(-np.pi, np.pi), timeout=20., max_nodes=100000, cancel=None):
        start = time.monotonic()
        scan = np.asarray(scan).reshape(-1, 2)
        if len(scan) < 6:
            return {"success": False, "reason": "too_few_points", "pose": None, "score": 0., "nodes": 0}
        # Deterministic subsampling bounds search cost, independent of truth.
        scan = scan[::max(1, int(np.ceil(len(scan)/120)))]
        if bounds is None:
            bounds = (self.points.min(axis=0), self.points.max(axis=0))
        lo, hi = np.asarray(bounds[0]), np.asarray(bounds[1])
        if np.any(hi < lo):
            raise ValueError("Invalid relocalization bounds")
        counts = np.floor((hi-lo)/self.resolution).astype(int)+1
        yaws = np.arange(yaw_bounds[0], yaw_bounds[1], self.yaw_step)
        rotated = [scan @ rotation(y).T for y in yaws]
        serial = itertools.count()
        heap = []
        best_score, best_pose, nodes = -1, None, 0

        def push(ai, ix, iy, nx, ny):
            center = lo + self.resolution*np.array([ix+(nx-1)/2, iy+(ny-1)/2])
            radius = self.resolution*np.hypot(nx-1, ny-1)/2
            distances = self.tree.query(rotated[ai] + center)[0]
            upper = int(np.sum(distances <= self.threshold+radius+1e-10))
            if upper > best_score:
                heapq.heappush(heap, (-upper, radius, next(serial), ai, ix, iy, nx, ny))

        # Tiled roots tighten the bound early without changing the search grid.
        for ai in range(len(yaws)):
            for ix in range(0, counts[0], 16):
                for iy in range(0, counts[1], 16):
                    push(ai, ix, iy, min(16, counts[0]-ix), min(16, counts[1]-iy))
            if time.monotonic()-start > timeout:
                return {"success": False, "reason": "timeout_initialization", "pose": None,
                        "score": 0., "nodes": 0, "elapsed_s": time.monotonic()-start}
        reason = "exhausted"
        while heap:
            if cancel is not None and cancel():
                reason = "cancelled"
                break
            if time.monotonic()-start > timeout or nodes >= max_nodes:
                reason = "budget"
                break
            neg_upper, _, _, ai, ix, iy, nx, ny = heapq.heappop(heap)
            if -neg_upper <= best_score:
                continue
            nodes += 1
            if nx == 1 and ny == 1:
                best_score = -neg_upper
                best_pose = np.r_[lo+self.resolution*np.array([ix, iy]), yaws[ai]]
            elif nx >= ny:
                n = nx//2
                push(ai, ix, iy, n, ny)
                push(ai, ix+n, iy, nx-n, ny)
            else:
                n = ny//2
                push(ai, ix, iy, nx, n)
                push(ai, ix, iy+n, nx, ny-n)
        return {"success": best_pose is not None and reason != "cancelled", "reason": reason,
                "pose": best_pose, "score": max(0, best_score)/len(scan), "nodes": nodes,
                "elapsed_s": time.monotonic()-start, "optimal_on_lattice": not heap and reason == "exhausted"}


class FixedLagSmoother:
    """Small SE2 factor window. Boundary pose is frozen, not Schur-marginalized."""
    def __init__(self, lag=3., max_frames=12):
        self.lag, self.max_frames = lag, max_frames
        self.frames = []

    def add(self, timestamp, prediction, delta, prior=None, covariance=None):
        self.frames.append({"t": timestamp, "pose": prediction.copy(), "delta": delta.copy(),
                            "prior": None if prior is None else prior.copy(), "cov": covariance})
        while len(self.frames) > 1 and (timestamp-self.frames[0]["t"] > self.lag or len(self.frames) > self.max_frames):
            self.frames.pop(0)
        n = len(self.frames)
        anchor = self.frames[0]["pose"].copy()

        def residual(flat):
            poses = flat.reshape(n, 3)
            out = []
            a = poses[0]-anchor
            a[2] = wrap(a[2])
            out.extend(a/np.array([.02,.02,.015]))
            for i, f in enumerate(self.frames):
                if i:
                    r = between(poses[i-1], poses[i])-f["delta"]
                    r[2] = wrap(r[2])
                    out.extend(r/np.array([.07,.07,.035]))
                if f["prior"] is not None:
                    r = poses[i]-f["prior"]
                    r[2] = wrap(r[2])
                    std = np.clip(np.sqrt(np.maximum(np.diag(f["cov"]), 1e-6)), [.025,.025,.01], [.20,.20,.10])
                    out.extend(r/std)
            return np.asarray(out)
        initial = np.array([f["pose"] for f in self.frames])
        solution = least_squares(residual, initial.ravel(), max_nfev=5, loss="huber", f_scale=2.)
        for f, pose in zip(self.frames, solution.x.reshape(n, 3)):
            f["pose"] = pose
        return self.frames[-1]["pose"].copy()


class LocalizationMonitor:
    def __init__(self, config):
        self.c = config
        self.state = "initializing"
        self.history = deque(maxlen=config["matching_error_win_size"])
        self.recovery_since = None
        self.last_timestamp = None

    def update(self, stamp, match, global_inserted, speed=0., angular_speed=0.):
        valid = match.rmse <= self.c["matching_error_th"] and match.inlier_ratio >= self.c["inlier_ratio_th"]
        if not np.isfinite(stamp) or (self.last_timestamp is not None and stamp <= self.last_timestamp):
            self.state = "lost"
            self.recovery_since = None
            return self.state
        stale = self.last_timestamp is not None and stamp-self.last_timestamp > self.c["odom_update_time_limit"]
        self.last_timestamp = stamp
        self.history.append((stamp, valid))
        while self.history and stamp-self.history[0][0] > self.c["matching_error_check_duration"]:
            self.history.popleft()
        bad_fraction = 1-np.mean([v for _, v in self.history])
        excessive = speed > self.c["vel_linear_limit"] or angular_speed > self.c["vel_angular_limit"]
        if stale or excessive or (not valid and bad_fraction >= self.c["matching_error_frac_th"]):
            self.state = "lost"
            self.recovery_since = None
        strict = match.rmse <= self.c["recovery_matching_error_th"] and match.inlier_ratio >= self.c["recovery_inlier_ratio_th"] and global_inserted
        if self.state in ("initializing", "lost", "recovering"):
            if strict:
                if self.recovery_since is None:
                    self.recovery_since = stamp
                self.state = "recovering"
                if stamp-self.recovery_since >= self.c["recovery_judge_duration"]:
                    self.state = "tracking"
            else:
                self.recovery_since = None
        return self.state


class Localizer:
    def __init__(self, map_points, config=None):
        self.config = yaml.safe_load((ROOT / "opt/robot/share/localization/conf/params.yaml").read_text())
        for key, values in (config or {}).items():
            self.config[key].update(values)
        self.icp = PointToLineICP(map_points, self.config["static_map_registration"]["registration"])
        self.relocator = BranchAndBoundRelocalizer(map_points)
        self.smoother = FixedLagSmoother(self.config["optimization"]["smoother_lag"])
        self.monitor = LocalizationMonitor(self.config["monitor"])
        self.pose = np.zeros(3)
        self.streak = 0
        self.last_stamp = None

    def initialize(self, pose):
        self.pose = np.asarray(pose, float).copy()
        self.smoother.frames.clear()
        self.monitor = LocalizationMonitor(self.config["monitor"])
        self.streak = 0
        self.last_stamp = None

    def update(self, scan_points, odom_delta, imu_delta_yaw=None, timestamp=None):
        timestamp = time.monotonic() if timestamp is None else float(timestamp)
        if self.last_stamp is not None and timestamp <= self.last_stamp:
            self.monitor.state = "lost"
            self.monitor.recovery_since = None
            self.streak = 0
            return {"pose": self.pose.copy(), "state": "lost", "rmse": float("inf"),
                    "inlier_ratio": 0., "global_inserted": False, "accepted_frames": 0,
                    "reason": "nonmonotonic_timestamp"}
        delta = np.asarray(odom_delta, float).copy()
        if imu_delta_yaw is not None:
            delta[2] = wrap(delta[2] + .8*float(wrap(imu_delta_yaw-delta[2])))
        prediction = compose(self.pose, delta)
        match = self.icp.align(scan_points, prediction)
        gate = self.config["static_map_registration"]
        admitted = match.inlier_ratio >= gate["valid_global_registration_ratio_thresh"] and match.rmse <= gate["valid_global_registration_matching_error_thresh"]
        # Original map-block unmappable metric is not available in this planar map.
        self.streak = self.streak+1 if admitted else 0
        inserted = self.streak >= gate["admission_required_consecutive_success"]
        self.pose = self.smoother.add(timestamp, prediction, delta,
                                     match.pose if inserted else None, match.covariance)
        dt = timestamp-self.last_stamp if self.last_stamp is not None else .1
        state = self.monitor.update(timestamp, match, inserted, np.linalg.norm(delta[:2])/dt, abs(delta[2])/dt)
        self.last_stamp = timestamp
        return {"pose": self.pose.copy(), "state": state, "rmse": match.rmse,
                "inlier_ratio": match.inlier_ratio, "converged": match.converged,
                "global_inserted": inserted, "accepted_frames": self.streak}

    def relocalize(self, scan, bounds=None, **kwargs):
        result = self.relocator.search(scan, bounds, **kwargs)
        if result["success"]:
            match = self.icp.align(scan, result["pose"])
            result["pose"], result["rmse"], result["inlier_ratio"] = match.pose, match.rmse, match.inlier_ratio
            result["success"] = match.inlier_ratio >= .9 and match.rmse <= .25 and result["reason"] != "cancelled"
            if result["success"]:
                self.initialize(match.pose)
        return result


def deskew(scan, offsets, body_velocity):
    """Transform individual planar returns from acquisition time to scan end."""
    from .geometry import integrate
    scan, offsets = np.asarray(scan), np.asarray(offsets)
    if len(scan) != len(offsets):
        raise ValueError("Each lidar point needs one time offset")
    return np.array([transform(p[None], integrate(np.zeros(3), body_velocity, float(t)))[0]
                     for p, t in zip(scan, offsets)])
