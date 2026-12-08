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
    degenerate: bool = False
    min_eigenvalue: float = 0.0
    unmappable_ratio: float = 0.0
    mappable_inlier_ratio: float = 0.0


class PointToLineICP:
    _DEGENERATE_VAR = 1e4

    def __init__(self, points, config=None):
        self.points = np.asarray(points, float)[:, :2]
        if len(self.points) < 6:
            raise ValueError("ICP needs at least 6 map points")
        self.tree = cKDTree(self.points)
        self.c = {
            "max_iterations": 20,
            "convergence_thresh_rot": 1e-4,
            "convergence_thresh_trans": 1e-4,
            "eval_inlier_distance_thresh": .3,
            "eval_inlier_dynamic_enable": True,
            "eval_inlier_z_range_coeff": 0.00135,
            "eval_inlier_max_distance_thresh": 1.0,
            "optimization_distance": .667,
            "degeneracy_eigen_thresh": 1.0,
        }
        self.c.update(config or {})
        for key in ("convergence_thresh_rot", "convergence_thresh_trans"):
            self.c[key] = float(self.c[key])
        _, ids = self.tree.query(self.points, k=min(9, len(self.points)))
        local = self.points[ids]
        centered = local - local.mean(axis=1, keepdims=True)
        covariance = np.einsum("nki,nkj->nij", centered, centered)
        _, axes = np.linalg.eigh(covariance)
        self.normals = axes[:, :, 0]

    def _eval_thresholds(self, scan):
        base = float(self.c["eval_inlier_distance_thresh"])
        if not self.c.get("eval_inlier_dynamic_enable", False):
            return np.full(len(scan), base)
        k = float(self.c.get("eval_inlier_z_range_coeff", 0.00135))
        max_th = float(self.c.get("eval_inlier_max_distance_thresh", 1.0))
        ranges = np.linalg.norm(scan, axis=1)
        # Planar scan has no z column; use nominal 0.5m sensor height scale for range relaxation.
        return np.minimum(max_th, base + k * 0.5 * ranges)

    def align(self, scan, initial):
        scan = np.asarray(scan, float).reshape(-1, 2)
        scan = scan[np.isfinite(scan).all(axis=1)]
        p = np.asarray(initial, float).copy()
        covariance = np.eye(3) * self._DEGENERATE_VAR
        converged = False
        degenerate = False
        min_eig = 0.0
        it = 0
        if len(scan) < 6:
            return Match(p, float("inf"), 0., covariance, False, 0, True, 0.0, 1.0, 0.0)
        deg_th = float(self.c.get("degeneracy_eigen_thresh", 1.0))
        for it in range(1, int(self.c["max_iterations"]) + 1):
            rotated = scan @ rotation(p[2]).T
            world = rotated + p[:2]
            distance, ids = self.tree.query(world)
            good = distance < self.c["optimization_distance"]
            if good.sum() < 6:
                break
            n = self.normals[ids[good]]
            error = np.sum((world[good] - self.points[ids[good]]) * n, axis=1)
            jac = np.c_[n, n[:, 0] * (-rotated[good, 1]) + n[:, 1] * rotated[good, 0]]
            weight = np.minimum(1., .10 / np.maximum(np.abs(error), 1e-9))
            hessian = jac.T @ (weight[:, None] * jac)
            rhs = jac.T @ (weight * error)

            # Zhang-style eigenvalue degeneracy projection on the 3x3 normal matrix.
            eigvals, eigvecs = np.linalg.eigh(0.5 * (hessian + hessian.T))
            min_eig = float(eigvals[0])
            observ = eigvals >= deg_th
            sigma = max(1e-5, float(np.mean(error ** 2)))
            if not np.all(observ):
                degenerate = True
                if not np.any(observ):
                    covariance = np.eye(3) * self._DEGENERATE_VAR
                    break
                inv_eigs = np.where(observ, 1.0 / np.maximum(eigvals, 1e-6), 0.0)
                delta = -(eigvecs * inv_eigs) @ (eigvecs.T @ rhs)
                # Keep degenerate directions unscaled by small observable-axis residual variance.
                var_eigs = np.where(observ, sigma / np.maximum(eigvals, 1e-6), self._DEGENERATE_VAR)
                covariance = (eigvecs * var_eigs) @ eigvecs.T
            else:
                h_reg = hessian + np.eye(3) * 1e-6
                delta = -np.linalg.solve(h_reg, rhs)
                covariance = np.linalg.inv(h_reg) * sigma

            delta[:2] = np.clip(delta[:2], -.25, .25)
            delta[2] = np.clip(delta[2], -.15, .15)
            p += delta
            p[2] = wrap(p[2])
            if np.linalg.norm(delta[:2]) < self.c["convergence_thresh_trans"] and abs(delta[2]) < self.c["convergence_thresh_rot"]:
                converged = True
                break
        distance, _ = self.tree.query(transform(scan, p))
        thresh = self._eval_thresholds(scan)
        valid = distance < thresh
        mappable = distance < self.c["optimization_distance"]
        unmappable_ratio = float(1.0 - np.mean(mappable))
        mappable_inlier_ratio = float(np.mean(valid[mappable])) if mappable.sum() >= 6 else 0.0
        rmse = np.sqrt(np.mean(distance[valid] ** 2)) if valid.any() else float("inf")
        return Match(p, float(rmse), float(valid.mean()), covariance, converged, it,
                     degenerate, min_eig, unmappable_ratio, mappable_inlier_ratio)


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


def _se2_boxminus(a, b):
    d = np.asarray(a, float) - np.asarray(b, float)
    d[2] = float(wrap(d[2]))
    return d


def _se2_odom_residual_jacobians(p_prev, p_curr, delta):
    """Exact SE2 relative-pose residual between(p_prev, p_curr) - delta and Jacobians."""
    rt = rotation(p_prev[2]).T
    diff = p_curr[:2] - p_prev[:2]
    t_local = rt @ diff
    r = np.array([t_local[0] - delta[0], t_local[1] - delta[1],
                  float(wrap(p_curr[2] - p_prev[2] - delta[2]))])
    j_prev = np.zeros((3, 3))
    j_prev[:2, :2] = -rt
    j_prev[0, 2] = t_local[1]
    j_prev[1, 2] = -t_local[0]
    j_prev[2, 2] = -1.0
    j_curr = np.zeros((3, 3))
    j_curr[:2, :2] = rt
    j_curr[2, 2] = 1.0
    return r, j_prev, j_curr


def _huber_weight(whitened_residual, delta=2.0):
    norm = float(np.linalg.norm(whitened_residual))
    return 1.0 if norm <= delta else delta / norm


class FixedLagSmoother:
    """SE2 fixed-lag smoother with analytic Jacobians and Schur-complement marginalization."""
    _ODOM_SIGMA = np.array([.07, .07, .035])
    _INIT_SIGMA = np.array([.02, .02, .015])
    _PRIOR_MIN_STD = np.array([.025, .025, .01])

    def __init__(self, lag=3., max_frames=12, max_iterations=8, huber_delta=2.0):
        self.lag, self.max_frames = lag, max_frames
        self.max_iterations = max_iterations
        self.huber_delta = huber_delta
        self.frames = []
        self._marg_h = None
        self._marg_b = None
        self._marg_pose = None

    def reset(self):
        self.frames.clear()
        self._marg_h = None
        self._marg_b = None
        self._marg_pose = None

    @classmethod
    def _prior_info(cls, covariance):
        """Build full 3x3 information matrix preserving degenerate directions without upper clamping."""
        cov = np.asarray(covariance, float)
        cov = 0.5 * (cov + cov.T)
        # Floor covariance along each coordinate axis to avoid overconfident ICP priors,
        # while leaving large degenerate-direction eigenvalues unclamped.
        cov_floored = cov + np.diag(cls._PRIOR_MIN_STD ** 2)
        eigvals, eigvecs = np.linalg.eigh(cov_floored)
        eigvals = np.maximum(eigvals, 1e-6)
        info = (eigvecs * (1.0 / eigvals)) @ eigvecs.T
        sqrt_info = (eigvecs * (1.0 / np.sqrt(eigvals))) @ eigvecs.T
        return 0.5 * (info + info.T), sqrt_info

    def _marginalize_oldest(self):
        """Eliminate frame 0 into an exact 3x3 Schur-complement prior on frame 1."""
        f0 = self.frames[0]
        f1 = self.frames[1]
        p0, p1 = f0["pose"], f1["pose"]

        h00 = np.zeros((3, 3))
        h01 = np.zeros((3, 3))
        h11 = np.zeros((3, 3))
        b0 = np.zeros(3)
        b1 = np.zeros(3)

        if self._marg_h is not None:
            dx0 = _se2_boxminus(p0, self._marg_pose)
            h00 += self._marg_h
            b0 += self._marg_b + self._marg_h @ dx0

        if f0["prior"] is not None:
            info, sqrt_info = self._prior_info(f0["cov"])
            r = _se2_boxminus(p0, f0["prior"])
            w = _huber_weight(sqrt_info @ r, self.huber_delta)
            w_info = w * info
            h00 += w_info
            b0 += w_info @ r

        r_od, j0, j1 = _se2_odom_residual_jacobians(p0, p1, f1["delta"])
        inv_var_od = 1.0 / (self._ODOM_SIGMA ** 2)
        w_od = _huber_weight(r_od / self._ODOM_SIGMA, self.huber_delta)
        w_mat = np.diag(w_od * inv_var_od)
        h00 += j0.T @ w_mat @ j0
        h01 += j0.T @ w_mat @ j1
        h11 += j1.T @ w_mat @ j1
        b0 += j0.T @ (w_mat @ r_od)
        b1 += j1.T @ (w_mat @ r_od)

        h00_reg = h00 + np.eye(3) * 1e-9
        h00_inv_h01 = np.linalg.solve(h00_reg, h01)
        h00_inv_b0 = np.linalg.solve(h00_reg, b0)
        h_schur = h11 - h01.T @ h00_inv_h01
        h_schur = 0.5 * (h_schur + h_schur.T)
        eigvals, eigvecs = np.linalg.eigh(h_schur)
        h_schur = (eigvecs * np.maximum(eigvals, 0.0)) @ eigvecs.T

        self._marg_h = h_schur
        self._marg_b = b1 - h01.T @ h00_inv_b0
        self._marg_pose = p1.copy()
        self.frames.pop(0)

    def add(self, timestamp, prediction, delta, prior=None, covariance=None):
        if not self.frames:
            self._marg_h = np.diag(1.0 / (self._INIT_SIGMA ** 2))
            self._marg_b = np.zeros(3)
            self._marg_pose = np.asarray(prediction, float).copy()
        self.frames.append({"t": timestamp, "pose": np.asarray(prediction, float).copy(),
                            "delta": np.asarray(delta, float).copy(),
                            "prior": None if prior is None else np.asarray(prior, float).copy(),
                            "cov": covariance})
        while len(self.frames) > 1 and (timestamp - self.frames[0]["t"] > self.lag or len(self.frames) > self.max_frames):
            self._marginalize_oldest()

        n = len(self.frames)
        poses = np.array([f["pose"] for f in self.frames], dtype=float)
        inv_var_od = 1.0 / (self._ODOM_SIGMA ** 2)

        for _ in range(self.max_iterations):
            h = np.zeros((3 * n, 3 * n))
            g = np.zeros(3 * n)

            if self._marg_h is not None:
                dx0 = _se2_boxminus(poses[0], self._marg_pose)
                h[:3, :3] += self._marg_h
                g[:3] += self._marg_b + self._marg_h @ dx0

            for i, f in enumerate(self.frames):
                si = slice(3 * i, 3 * (i + 1))
                if i:
                    sp = slice(3 * (i - 1), 3 * i)
                    r, j0, j1 = _se2_odom_residual_jacobians(poses[i - 1], poses[i], f["delta"])
                    w = _huber_weight(r / self._ODOM_SIGMA, self.huber_delta)
                    w_mat = np.diag(w * inv_var_od)
                    h[sp, sp] += j0.T @ w_mat @ j0
                    h[sp, si] += j0.T @ w_mat @ j1
                    h[si, sp] += j1.T @ w_mat @ j0
                    h[si, si] += j1.T @ w_mat @ j1
                    g[sp] += j0.T @ (w_mat @ r)
                    g[si] += j1.T @ (w_mat @ r)
                if f["prior"] is not None:
                    info, sqrt_info = self._prior_info(f["cov"])
                    r = _se2_boxminus(poses[i], f["prior"])
                    w = _huber_weight(sqrt_info @ r, self.huber_delta)
                    w_info = w * info
                    h[si, si] += w_info
                    g[si] += w_info @ r

            h[np.diag_indices_from(h)] += 1e-6
            step = -np.linalg.solve(h, g).reshape(n, 3)
            poses[:, :2] += step[:, :2]
            poses[:, 2] = wrap(poses[:, 2] + step[:, 2])
            if np.max(np.abs(step)) < 1e-6:
                break

        for f, pose in zip(self.frames, poses):
            f["pose"] = pose
        return self.frames[-1]["pose"].copy()


class LocalizationMonitor:
    def __init__(self, config):
        self.c = config
        self.state = "initializing"
        self.history = deque(maxlen=config["matching_error_win_size"])
        self.recovery_since = None
        self.last_timestamp = None

    def _effective_inlier_ratio(self, match):
        """Use mappable-point inlier ratio when unmappable occlusion stays within monitor threshold."""
        unmap_th = float(self.c.get("unmappable_ratio_th", 0.3))
        if match.unmappable_ratio <= unmap_th and match.mappable_inlier_ratio > 0.0:
            return match.mappable_inlier_ratio
        return match.inlier_ratio

    def update(self, stamp, match, global_inserted, speed=0., angular_speed=0.):
        eff_ratio = self._effective_inlier_ratio(match)
        unmap_ok = match.unmappable_ratio <= float(self.c.get("unmappable_ratio_th", 0.3))
        valid = (match.rmse <= self.c["matching_error_th"]
                 and eff_ratio >= self.c["inlier_ratio_th"]
                 and unmap_ok)
        if not np.isfinite(stamp) or (self.last_timestamp is not None and stamp <= self.last_timestamp):
            self.state = "lost"
            self.recovery_since = None
            return self.state
        stale = self.last_timestamp is not None and stamp - self.last_timestamp > self.c["odom_update_time_limit"]
        self.last_timestamp = stamp
        self.history.append((stamp, valid))
        while self.history and stamp - self.history[0][0] > self.c["matching_error_check_duration"]:
            self.history.popleft()
        bad_fraction = 1 - np.mean([v for _, v in self.history])
        excessive = speed > self.c["vel_linear_limit"] or angular_speed > self.c["vel_angular_limit"]
        if stale or excessive or (not valid and bad_fraction >= self.c["matching_error_frac_th"]):
            self.state = "lost"
            self.recovery_since = None
        strict = (match.rmse <= self.c["recovery_matching_error_th"]
                  and eff_ratio >= self.c["recovery_inlier_ratio_th"]
                  and unmap_ok
                  and global_inserted)
        if self.state in ("initializing", "lost", "recovering"):
            if strict:
                if self.recovery_since is None:
                    self.recovery_since = stamp
                self.state = "recovering"
                if stamp - self.recovery_since >= self.c["recovery_judge_duration"]:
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
        self.smoother.reset()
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
            delta[2] = wrap(delta[2] + .8 * float(wrap(imu_delta_yaw - delta[2])))
        prediction = compose(self.pose, delta)
        match = self.icp.align(scan_points, prediction)
        gate = self.config["static_map_registration"]
        unmap_limit = float(gate.get("valid_global_registration_unmappable_ratio_thresh", 0.7))
        eff_ratio = match.mappable_inlier_ratio if (match.unmappable_ratio <= unmap_limit and match.mappable_inlier_ratio > 0.0) else match.inlier_ratio
        admitted = (eff_ratio >= gate["valid_global_registration_ratio_thresh"]
                    and match.rmse <= gate["valid_global_registration_matching_error_thresh"]
                    and match.unmappable_ratio <= unmap_limit)
        self.streak = self.streak + 1 if admitted else 0
        inserted = self.streak >= gate["admission_required_consecutive_success"]
        self.pose = self.smoother.add(timestamp, prediction, delta,
                                     match.pose if inserted else None, match.covariance)
        dt = timestamp - self.last_stamp if self.last_stamp is not None else .1
        state = self.monitor.update(timestamp, match, inserted, np.linalg.norm(delta[:2]) / dt, abs(delta[2]) / dt)
        self.last_stamp = timestamp
        return {"pose": self.pose.copy(), "state": state, "rmse": match.rmse,
                "inlier_ratio": match.inlier_ratio, "unmappable_ratio": match.unmappable_ratio,
                "converged": match.converged, "degenerate": match.degenerate,
                "min_eigenvalue": match.min_eigenvalue,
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
