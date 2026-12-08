"""Six-DoF point-to-plane registration, hierarchical 3D BBS, and 15-DoF ESKF + pose graph."""
from dataclasses import dataclass, field
import heapq
import itertools
import time
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation


def skew(x):
    a, b, c = x
    return np.array([[0., -c, b], [c, 0., -a], [-b, a, 0.]])


def _so3_right_jacobian_inv(phi):
    """Exact inverse right Jacobian of SO(3) at rotation vector phi."""
    theta = float(np.linalg.norm(phi))
    hat = skew(phi)
    if theta < 1e-5:
        return np.eye(3) + 0.5 * hat + (1.0 / 12.0) * (hat @ hat)
    half_cot = 0.5 * (1.0 + np.cos(theta)) / (theta * np.sin(theta))
    return np.eye(3) + 0.5 * hat + (1.0 / (theta * theta) - half_cot) * (hat @ hat)


def _se3_boxminus(a, b):
    """Decoupled translation + right-invariant SO(3) difference."""
    return np.r_[a[:3, 3] - b[:3, 3], Rotation.from_matrix(b[:3, :3].T @ a[:3, :3]).as_rotvec()]


def _se3_boxplus(pose, step):
    out = pose.copy()
    out[:3, 3] = pose[:3, 3] + step[:3]
    out[:3, :3] = pose[:3, :3] @ Rotation.from_rotvec(step[3:]).as_matrix()
    return out


def _se3_prior_residual_jacobian(pose, prior):
    r = _se3_boxminus(pose, prior)
    j = np.eye(6)
    j[3:, 3:] = _so3_right_jacobian_inv(r[3:])
    return r, j


def _se3_relative_residual_jacobians(a, b, rel):
    """Residual of a^{-1} b vs rel and exact Jacobians w.r.t. decoupled right perturbations."""
    ra_t = a[:3, :3].T
    diff = b[:3, 3] - a[:3, 3]
    t_ab = ra_t @ diff
    r_ab = ra_t @ b[:3, :3]
    r_t = t_ab - rel[:3, 3]
    r_phi = Rotation.from_matrix(rel[:3, :3].T @ r_ab).as_rotvec()
    r = np.r_[r_t, r_phi]

    jr_inv = _so3_right_jacobian_inv(r_phi)
    j_a = np.zeros((6, 6))
    j_a[:3, :3] = -ra_t
    j_a[:3, 3:] = skew(t_ab)
    j_a[3:, 3:] = -jr_inv @ r_ab.T

    j_b = np.zeros((6, 6))
    j_b[:3, :3] = ra_t
    j_b[3:, 3:] = jr_inv
    return r, j_a, j_b


def _huber_weight_6d(whitened_residual, delta=1.0):
    norm = float(np.linalg.norm(whitened_residual))
    return 1.0 if norm <= delta else delta / norm


def transform3d(points, pose):
    return np.asarray(points) @ pose[:3, :3].T + pose[:3, 3]


def pose_vector(pose):
    return np.r_[pose[:3, 3], Rotation.from_matrix(pose[:3, :3]).as_rotvec()]


def pose_matrix(vector):
    pose = np.eye(4)
    pose[:3, 3] = vector[:3]
    pose[:3, :3] = Rotation.from_rotvec(vector[3:]).as_matrix()
    return pose


class PointToPlaneICP:
    _DEGENERATE_VAR = 1e4

    def __init__(self, map_points, max_iterations=20, max_correspondence=.667,
                 evaluation_distance=.3, eval_dynamic=True, eval_z_range_coeff=0.00135,
                 eval_max_distance=1.0, degeneracy_eigen_thresh=1.0):
        self.points = np.asarray(map_points, float).reshape(-1, 3)
        if len(self.points) < 12:
            raise ValueError("At least 12 finite map points are required")
        self.tree = cKDTree(self.points)
        _, ids = self.tree.query(self.points, k=12)
        q = self.points[ids]
        q = q - q.mean(axis=1, keepdims=True)
        eigenvalues, eigenvectors = np.linalg.eigh(np.einsum("nki,nkj->nij", q, q))
        self.normals = eigenvectors[:, :, 0]
        self.planarity = eigenvalues[:, 0] / np.maximum(eigenvalues.sum(axis=1), 1e-12)
        self.iterations = int(max_iterations)
        self.max_distance = float(max_correspondence)
        self.eval_distance = float(evaluation_distance)
        self.eval_dynamic = bool(eval_dynamic)
        self.eval_z_range_coeff = float(eval_z_range_coeff)
        self.eval_max_distance = float(eval_max_distance)
        self.degeneracy_eigen_thresh = float(degeneracy_eigen_thresh)

    def _eval_thresholds(self, scan):
        if not self.eval_dynamic:
            return np.full(len(scan), self.eval_distance)
        ranges = np.linalg.norm(scan, axis=1)
        return np.minimum(self.eval_max_distance,
                          self.eval_distance + self.eval_z_range_coeff * np.abs(scan[:, 2]) * ranges)

    def align(self, scan, initial=None):
        scan = np.asarray(scan, float).reshape(-1, 3)
        scan = scan[np.isfinite(scan).all(axis=1)]
        pose = np.eye(4) if initial is None else np.array(initial, float).copy()
        converged = False
        degenerate = False
        min_eig = 0.0
        h = np.zeros((6, 6))
        eigvals = np.zeros(6)
        eigvecs = np.eye(6)
        iteration = 0
        for iteration in range(1, self.iterations + 1):
            world = transform3d(scan, pose)
            distance, ids = self.tree.query(world)
            mask = (distance < self.max_distance) & (self.planarity[ids] < .15)
            if mask.sum() < 12:
                break
            n = self.normals[ids[mask]]
            p = world[mask]
            residual = np.sum(n * (p - self.points[ids[mask]]), axis=1)
            jac = np.c_[n, np.cross(p, n)]
            weight = np.minimum(1., .1 / np.maximum(np.abs(residual), 1e-10))
            h = jac.T @ (jac * weight[:, None])
            rhs = jac.T @ (weight * residual)

            eigvals, eigvecs = np.linalg.eigh(0.5 * (h + h.T))
            min_eig = float(eigvals[0])
            observ = eigvals >= self.degeneracy_eigen_thresh
            if not np.all(observ):
                degenerate = True
                if not np.any(observ):
                    break
                inv_eigs = np.where(observ, 1.0 / np.maximum(eigvals, 1e-8), 0.0)
                delta = -(eigvecs * inv_eigs) @ (eigvecs.T @ rhs)
            else:
                delta = -np.linalg.solve(h + np.eye(6) * 1e-8, rhs)

            norm = float(np.linalg.norm(delta[:3]))
            angle = float(np.linalg.norm(delta[3:]))
            if norm > .5:
                delta[:3] *= .5 / norm
            if angle > .2:
                delta[3:] *= .2 / angle
            dr = Rotation.from_rotvec(delta[3:]).as_matrix()
            pose[:3, :3] = dr @ pose[:3, :3]
            pose[:3, 3] = dr @ pose[:3, 3] + delta[:3]
            if norm < 1e-4 and angle < 1e-4:
                converged = True
                break
        distance, _ = self.tree.query(transform3d(scan, pose))
        thresh = self._eval_thresholds(scan)
        mask = distance < thresh
        rmse = float(np.sqrt(np.mean(distance[mask] ** 2))) if mask.any() else float("inf")
        h_reg = h + np.eye(6) * 1e-8
        if np.isfinite(rmse) and np.any(eigvals >= self.degeneracy_eigen_thresh):
            sigma2 = max(1e-6, rmse ** 2)
            observ = eigvals >= self.degeneracy_eigen_thresh
            var_eigs = np.where(observ, sigma2 / np.maximum(eigvals, 1e-8), self._DEGENERATE_VAR)
            covariance = (eigvecs * var_eigs) @ eigvecs.T
        else:
            covariance = np.eye(6) * self._DEGENERATE_VAR
        return dict(pose=pose, rmse=rmse, inlier_ratio=float(mask.mean()) if len(mask) else 0.,
                    covariance=covariance, converged=converged, iterations=iteration,
                    condition_number=float(np.linalg.cond(h_reg)),
                    degenerate=degenerate, min_eigenvalue=min_eig)


def _pack_voxel_keys(ijk):
    """Pack integer 3D voxel coordinates into sortable 64-bit keys (supports +/-524287 per axis)."""
    bias = np.int64(1 << 19)
    x = ijk[:, 0].astype(np.int64) + bias
    y = ijk[:, 1].astype(np.int64) + bias
    z = ijk[:, 2].astype(np.int64) + bias
    return (x << 40) | (y << 20) | z


class BBS3D:
    """Hierarchical multi-level 3D voxel-grid Branch-and-Bound relocalizer.

    Reconstructs the multi-resolution 3D voxel pyramid and 6DoF search
    (x, y, z, roll, pitch, yaw) evidenced in cpu_bbs3d/bbs3d.hpp.
    """
    def __init__(self, map_points, min_voxel_res=0.5, max_level=6):
        self.points = np.asarray(map_points, float).reshape(-1, 3)
        self.points = self.points[np.isfinite(self.points).all(axis=1)]
        if len(self.points) < 12:
            raise ValueError("BBS3D needs at least 12 finite map points")
        self.min_res = float(min_voxel_res)
        self.max_level = int(max_level)
        self.levels = []
        base_ijk = np.floor(self.points / self.min_res).astype(np.int64)
        base_ijk = np.unique(base_ijk, axis=0)
        dilate_offsets = np.array([[dx, dy, dz]
                                   for dx in (0, -1) for dy in (0, -1) for dz in (0, -1)], dtype=np.int64)
        for level in range(self.max_level):
            shifted = base_ijk >> level
            if level > 0:
                # Pre-dilate by {0, -1}^3 so checking floor((p + box_min)/s_l) is an admissible upper bound.
                expanded = (shifted[:, None, :] + dilate_offsets[None, :, :]).reshape(-1, 3)
                keys = np.unique(_pack_voxel_keys(expanded))
            else:
                keys = np.unique(_pack_voxel_keys(shifted))
            self.levels.append(keys)

    def _score_level(self, rotated_scan, origin_xyz, level):
        res = self.min_res * (1 << level)
        ijk = np.floor((rotated_scan + origin_xyz) / res).astype(np.int64)
        keys = _pack_voxel_keys(ijk)
        table = self.levels[level]
        idx = np.searchsorted(table, keys)
        in_bounds = idx < len(table)
        matched = np.zeros(len(keys), dtype=bool)
        matched[in_bounds] = table[idx[in_bounds]] == keys[in_bounds]
        return int(matched.sum())

    def search(self, scan, trans_bounds=None, roll_bounds=(-0.02, 0.02), pitch_bounds=(-0.02, 0.02),
               yaw_bounds=(-np.pi, np.pi), rp_step=0.02, yaw_step=np.deg2rad(10.0),
               score_threshold=0.1, timeout=15.0, max_nodes=80000, max_scan_points=250,
               refine_icp=True, refine_max_rmse=0.25, refine_min_inlier_ratio=0.5, cancel=None):
        start = time.monotonic()
        scan = np.asarray(scan, float).reshape(-1, 3)
        scan = scan[np.isfinite(scan).all(axis=1)]
        if len(scan) < 12:
            return {"success": False, "reason": "too_few_points", "pose": None, "score": 0.0, "nodes": 0}
        sub = scan[::max(1, int(np.ceil(len(scan) / max_scan_points)))]
        if trans_bounds is None:
            lo = self.points.min(axis=0)
            hi = self.points.max(axis=0)
        else:
            lo = np.asarray(trans_bounds[0], float)
            hi = np.asarray(trans_bounds[1], float)
        if np.any(hi < lo):
            raise ValueError("Invalid 3D relocalization bounds")

        def _grid_vals(bounds, step):
            if bounds[1] <= bounds[0] + 1e-12:
                return np.array([float(bounds[0])])
            vals = np.arange(bounds[0], bounds[1] + 1e-9, step)
            return vals if len(vals) else np.array([float(bounds[0])])

        rolls = _grid_vals(roll_bounds, rp_step)
        pitches = _grid_vals(pitch_bounds, rp_step)
        yaws = np.arange(yaw_bounds[0], yaw_bounds[1], yaw_step)
        if not len(yaws):
            yaws = np.array([float(yaw_bounds[0])])

        rotations = []
        rotated_scans = []
        for r in rolls:
            for p in pitches:
                for y in yaws:
                    rmat = Rotation.from_euler("xyz", [r, p, y]).as_matrix()
                    rotations.append(rmat)
                    rotated_scans.append(sub @ rmat.T)

        top_level = self.max_level - 1
        top_res = self.min_res * (1 << top_level)
        counts = np.maximum(1, np.ceil((hi - lo + 1e-9) / top_res).astype(int))
        # Always require at least 1 matched voxel so zero-overlap scans can never report success.
        min_score_int = max(1, int(np.ceil(score_threshold * len(sub))))

        serial = itertools.count()
        heap = []
        best_score = min_score_int - 1
        best_pose = None
        nodes = 0

        for ri, rscan in enumerate(rotated_scans):
            for ix in range(counts[0]):
                for iy in range(counts[1]):
                    for iz in range(counts[2]):
                        box_min = lo + top_res * np.array([ix, iy, iz])
                        upper = self._score_level(rscan, box_min, top_level)
                        if upper > best_score:
                            heapq.heappush(heap, (-upper, top_level, next(serial), ri, box_min))
            if time.monotonic() - start > timeout:
                return {"success": False, "reason": "timeout_initialization", "pose": None,
                        "score": 0.0, "nodes": 0, "elapsed_s": time.monotonic() - start}

        reason = "exhausted"
        child_offsets = np.array([[dx, dy, dz]
                                  for dx in (0, 1) for dy in (0, 1) for dz in (0, 1)], dtype=float)
        while heap:
            if cancel is not None and cancel():
                reason = "cancelled"
                break
            if time.monotonic() - start > timeout or nodes >= max_nodes:
                reason = "budget"
                break
            neg_upper, level, _, ri, box_min = heapq.heappop(heap)
            if -neg_upper <= best_score:
                continue
            nodes += 1
            if level == 0:
                best_score = -neg_upper
                pose = np.eye(4)
                pose[:3, :3] = rotations[ri]
                pose[:3, 3] = box_min
                best_pose = pose
            else:
                next_level = level - 1
                step = self.min_res * (1 << next_level)
                rscan = rotated_scans[ri]
                for off in child_offsets:
                    child_min = box_min + off * step
                    if np.any(child_min > hi + 1e-9):
                        continue
                    upper = self._score_level(rscan, child_min, next_level)
                    if upper > best_score:
                        heapq.heappush(heap, (-upper, next_level, next(serial), ri, child_min))

        matched_score = max(0, best_score) / len(sub) if best_pose is not None else 0.0
        coarse_ok = best_pose is not None and reason != "cancelled" and best_score >= min_score_int
        result = {
            "success": bool(coarse_ok),
            "reason": reason if coarse_ok else ("no_match" if best_pose is None and reason == "exhausted" else reason),
            "pose": best_pose,
            "score": float(matched_score),
            "nodes": nodes,
            "elapsed_s": time.monotonic() - start,
            "optimal_on_lattice": not heap and reason == "exhausted",
        }
        if result["success"] and refine_icp:
            icp = PointToPlaneICP(self.points)
            refined = icp.align(scan, best_pose)
            result["coarse_pose"] = best_pose
            result["pose"] = refined["pose"]
            result["rmse"] = refined["rmse"]
            result["inlier_ratio"] = refined["inlier_ratio"]
            icp_ok = (np.isfinite(refined["rmse"])
                      and refined["rmse"] <= refine_max_rmse
                      and refined["inlier_ratio"] >= refine_min_inlier_ratio)
            result["success"] = bool(icp_ok)
            if not icp_ok:
                result["pose"] = None
                result["reason"] = "icp_rejected"
        return result


@dataclass
class InertialState:
    position: np.ndarray = field(default_factory=lambda: np.zeros(3))
    rotation: np.ndarray = field(default_factory=lambda: np.eye(3))
    velocity: np.ndarray = field(default_factory=lambda: np.zeros(3))
    gyro_bias: np.ndarray = field(default_factory=lambda: np.zeros(3))
    accel_bias: np.ndarray = field(default_factory=lambda: np.zeros(3))

    def matrix(self):
        p = np.eye(4)
        p[:3, :3] = self.rotation
        p[:3, 3] = self.position
        return p

    def propagate(self, acceleration, gyro, dt, gravity=np.array([0., 0., -9.80511])):
        if dt <= 0 or not np.isfinite(dt):
            raise ValueError("IMU dt must be finite and positive")
        omega = np.asarray(gyro, float) - self.gyro_bias
        mid = self.rotation @ Rotation.from_rotvec(omega * dt / 2).as_matrix()
        a = mid @ (np.asarray(acceleration, float) - self.accel_bias) + gravity
        self.position = self.position + self.velocity * dt + .5 * a * dt ** 2
        self.velocity = self.velocity + a * dt
        self.rotation = self.rotation @ Rotation.from_rotvec(omega * dt).as_matrix()
        return self


def deskew3d(points, acquisition_poses, end_pose):
    """Known/interpolated IMU poses at each return; transform into scan-end frame."""
    points = np.asarray(points)
    acquisition_poses = np.asarray(acquisition_poses)
    if acquisition_poses.shape != (len(points), 4, 4):
        raise ValueError("One acquisition pose is required per point")
    world = np.einsum("nij,nj->ni", acquisition_poses[:, :3, :3], points) + acquisition_poses[:, :3, 3]
    return (world - end_pose[:3, 3]) @ end_pose[:3, :3]


class PoseGraph6D:
    """Fixed-window SE3 pose graph with analytic Jacobians and Schur marginalization."""
    _REL_SIGMA = np.array([.07] * 3 + [.035] * 3)
    _INIT_SIGMA = np.array([.02] * 3 + [.01] * 3)
    _PRIOR_MIN_STD = np.array([.01] * 6)

    def __init__(self, window=8, max_iterations=8, huber_delta=1.0):
        self.window = window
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
    def _prior_info(cls, cov):
        cov = np.asarray(cov, float)
        cov = 0.5 * (cov + cov.T) + np.diag(cls._PRIOR_MIN_STD ** 2)
        eigvals, eigvecs = np.linalg.eigh(cov)
        eigvals = np.maximum(eigvals, 1e-6)
        info = (eigvecs * (1.0 / eigvals)) @ eigvecs.T
        sqrt_info = (eigvecs * (1.0 / np.sqrt(eigvals))) @ eigvecs.T
        return 0.5 * (info + info.T), sqrt_info

    def _marginalize_oldest(self):
        f0, f1 = self.frames[0], self.frames[1]
        p0, p1 = f0["pose"], f1["pose"]
        h00 = np.zeros((6, 6))
        h01 = np.zeros((6, 6))
        h11 = np.zeros((6, 6))
        b0 = np.zeros(6)
        b1 = np.zeros(6)

        if self._marg_h is not None:
            dx0 = _se3_boxminus(p0, self._marg_pose)
            h00 += self._marg_h
            b0 += self._marg_b + self._marg_h @ dx0

        if f0["map_prior"] is not None:
            info, sqrt_info = self._prior_info(f0["cov"])
            r, jp = _se3_prior_residual_jacobian(p0, f0["map_prior"])
            w = _huber_weight_6d(sqrt_info @ r, self.huber_delta)
            w_info = w * info
            h00 += jp.T @ w_info @ jp
            b0 += jp.T @ (w_info @ r)

        if f1["relative"] is not None:
            r_rel, j0, j1 = _se3_relative_residual_jacobians(p0, p1, f1["relative"])
            inv_var_rel = 1.0 / (self._REL_SIGMA ** 2)
            w = _huber_weight_6d(r_rel / self._REL_SIGMA, self.huber_delta)
            w_mat = np.diag(w * inv_var_rel)
            h00 += j0.T @ w_mat @ j0
            h01 += j0.T @ w_mat @ j1
            h11 += j1.T @ w_mat @ j1
            b0 += j0.T @ (w_mat @ r_rel)
            b1 += j1.T @ (w_mat @ r_rel)

        h00_reg = h00 + np.eye(6) * 1e-9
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

    def add(self, predicted, relative=None, map_prior=None, covariance=None):
        if not self.frames:
            self._marg_h = np.diag(1.0 / (self._INIT_SIGMA ** 2))
            self._marg_b = np.zeros(6)
            self._marg_pose = np.asarray(predicted, float).copy()
        self.frames.append(dict(pose=np.asarray(predicted, float).copy(),
                                relative=relative, map_prior=map_prior, cov=covariance))
        if len(self.frames) > self.window:
            self._marginalize_oldest()

        n = len(self.frames)
        poses = [f["pose"].copy() for f in self.frames]
        inv_var_rel = 1.0 / (self._REL_SIGMA ** 2)

        for _ in range(self.max_iterations):
            h = np.zeros((6 * n, 6 * n))
            g = np.zeros(6 * n)

            if self._marg_h is not None:
                dx0 = _se3_boxminus(poses[0], self._marg_pose)
                h[:6, :6] += self._marg_h
                g[:6] += self._marg_b + self._marg_h @ dx0

            for i, f in enumerate(self.frames):
                si = slice(6 * i, 6 * (i + 1))
                if i and f["relative"] is not None:
                    sp = slice(6 * (i - 1), 6 * i)
                    r, j0, j1 = _se3_relative_residual_jacobians(poses[i - 1], poses[i], f["relative"])
                    w = _huber_weight_6d(r / self._REL_SIGMA, self.huber_delta)
                    w_mat = np.diag(w * inv_var_rel)
                    h[sp, sp] += j0.T @ w_mat @ j0
                    h[sp, si] += j0.T @ w_mat @ j1
                    h[si, sp] += j1.T @ w_mat @ j0
                    h[si, si] += j1.T @ w_mat @ j1
                    g[sp] += j0.T @ (w_mat @ r)
                    g[si] += j1.T @ (w_mat @ r)
                if f["map_prior"] is not None:
                    info, sqrt_info = self._prior_info(f["cov"])
                    r, jp = _se3_prior_residual_jacobian(poses[i], f["map_prior"])
                    w = _huber_weight_6d(sqrt_info @ r, self.huber_delta)
                    w_info = w * info
                    h[si, si] += jp.T @ w_info @ jp
                    g[si] += jp.T @ (w_info @ r)

            h[np.diag_indices_from(h)] += 1e-6
            steps = -np.linalg.solve(h, g).reshape(n, 6)
            for i in range(n):
                poses[i] = _se3_boxplus(poses[i], steps[i])
            if np.max(np.abs(steps)) < 1e-6:
                break

        for f, pose in zip(self.frames, poses):
            f["pose"] = pose
        return self.frames[-1]["pose"].copy()


class Localizer6D:
    """15-DoF ESKF (pose, velocity, gyro/accel bias) + 6DoF pose graph fusion.

    IMU tuples are (dt, specific_acceleration_xyz, angular_velocity_xyz).
    The scan is already deskewed in the body frame. Fixed known extrinsics
    must be applied by the caller.
    """
    def __init__(self, map_points, initial_pose=None):
        from .localization import LocalizationMonitor
        import yaml
        from .maps import ROOT
        self.config = yaml.safe_load((ROOT / "opt/robot/share/localization/conf/params.yaml").read_text())
        reg_cfg = self.config["static_map_registration"]["registration"]
        self.icp = PointToPlaneICP(
            map_points,
            max_iterations=reg_cfg["max_iterations"],
            evaluation_distance=reg_cfg["eval_inlier_distance_thresh"],
            eval_dynamic=reg_cfg.get("eval_inlier_dynamic_enable", True),
            eval_z_range_coeff=reg_cfg.get("eval_inlier_z_range_coeff", 0.00135),
            eval_max_distance=reg_cfg.get("eval_inlier_max_distance_thresh", 1.0),
        )
        self.state = InertialState()
        if initial_pose is not None:
            self.state.position = initial_pose[:3, 3].copy()
            self.state.rotation = initial_pose[:3, :3].copy()
        self.gravity = np.array([0., 0., -float(self.config["optimization"].get("imu_gravity", 9.80511))])
        # 15-DoF error state: [dp(3), dtheta(3), dv(3), dbg(3), dba(3)]
        self.cov = np.diag([.05] * 3 + [.02] * 3 + [.5] * 3 + [1e-2] * 3 + [5e-2] * 3)
        self.graph = PoseGraph6D()
        self.monitor = LocalizationMonitor(self.config["monitor"])
        self.streak = 0
        self.last_timestamp = None

    def _eskf_propagate(self, acceleration, gyro, dt):
        acc = np.asarray(acceleration, float) - self.state.accel_bias
        omega = np.asarray(gyro, float) - self.state.gyro_bias
        r = self.state.rotation
        self.state.propagate(acceleration, gyro, dt, gravity=self.gravity)

        f = np.eye(15)
        f[0:3, 6:9] = np.eye(3) * dt
        f[3:6, 3:6] = Rotation.from_rotvec(-omega * dt).as_matrix()
        f[3:6, 9:12] = -np.eye(3) * dt
        f[6:9, 3:6] = -r @ skew(acc) * dt
        f[6:9, 12:15] = -r * dt

        q = np.zeros((15, 15))
        q[0:3, 0:3] = np.eye(3) * (1e-4 * dt)
        q[3:6, 3:6] = np.eye(3) * (2e-4 * dt)
        q[6:9, 6:9] = np.eye(3) * (2e-2 * dt)
        q[9:12, 9:12] = np.eye(3) * (1e-5 * dt)
        q[12:15, 12:15] = np.eye(3) * (1e-4 * dt)
        self.cov = f @ self.cov @ f.T + q
        self.cov = 0.5 * (self.cov + self.cov.T)

    def _eskf_inject(self, dx):
        self.state.position = self.state.position + dx[0:3]
        self.state.rotation = self.state.rotation @ Rotation.from_rotvec(dx[3:6]).as_matrix()
        self.state.velocity = self.state.velocity + dx[6:9]
        self.state.gyro_bias = np.clip(self.state.gyro_bias + dx[9:12], -0.5, 0.5)
        self.state.accel_bias = np.clip(self.state.accel_bias + dx[12:15], -2.0, 2.0)

    def _eskf_pose_update(self, meas_pose, meas_cov):
        h = np.zeros((6, 15))
        h[0:3, 0:3] = np.eye(3)
        h[3:6, 3:6] = np.eye(3)
        innov = np.r_[
            meas_pose[:3, 3] - self.state.position,
            Rotation.from_matrix(self.state.rotation.T @ meas_pose[:3, :3]).as_rotvec(),
        ]
        # Preserve full covariance structure (including large degenerate eigenvalues).
        r_mat = 0.5 * (meas_cov + meas_cov.T) + np.eye(6) * 1e-5
        s = h @ self.cov @ h.T + r_mat
        k = np.linalg.solve(s, (self.cov @ h.T).T).T
        dx = k @ innov
        self._eskf_inject(dx)
        ikh = np.eye(15) - k @ h
        self.cov = ikh @ self.cov @ ikh.T + k @ r_mat @ k.T
        self.cov = 0.5 * (self.cov + self.cov.T)

    def update(self, scan, imu_samples, timestamp, leg_delta=None):
        from .localization import Match
        old = self.state.matrix()
        if self.last_timestamp is not None and timestamp <= self.last_timestamp:
            raise ValueError("Nonmonotonic 6DoF sensor timestamp")
        for dt_imu, acceleration, gyro in imu_samples:
            self._eskf_propagate(acceleration, gyro, dt_imu)
        if leg_delta is not None:
            leg_pose = old @ leg_delta
            leg_cov = np.diag(self.config["optimization"].get("leg_odom_cov", [0.005] * 6))
            self._eskf_pose_update(leg_pose, leg_cov)
        prediction = self.state.matrix()
        relative = np.linalg.inv(old) @ prediction
        match = self.icp.align(scan, prediction)
        gate = self.config["static_map_registration"]
        good = (match["inlier_ratio"] >= gate["valid_global_registration_ratio_thresh"]
                and match["rmse"] <= gate["valid_global_registration_matching_error_thresh"])
        self.streak = self.streak + 1 if good else 0
        inserted = self.streak >= gate["admission_required_consecutive_success"]
        if inserted:
            self._eskf_pose_update(match["pose"], match["covariance"])
        pose = self.graph.add(self.state.matrix(), relative, match["pose"] if inserted else None, match["covariance"])
        dt = timestamp - self.last_timestamp if self.last_timestamp is not None else .1
        dt = max(dt, 1e-6)
        self.state.position = pose[:3, 3].copy()
        self.state.rotation = pose[:3, :3].copy()
        proxy = Match(np.zeros(3), match["rmse"], match["inlier_ratio"], np.eye(3),
                      match["converged"], match["iterations"],
                      match["degenerate"], match["min_eigenvalue"])
        speed = float(np.linalg.norm(relative[:3, 3]) / dt)
        angular = float(Rotation.from_matrix(relative[:3, :3]).magnitude() / dt)
        health = self.monitor.update(timestamp, proxy, inserted, speed, angular)
        self.last_timestamp = timestamp
        return dict(pose=pose, state=health, rmse=match["rmse"], inlier_ratio=match["inlier_ratio"],
                    global_inserted=inserted, accepted_frames=self.streak,
                    velocity=self.state.velocity.copy(),
                    gyro_bias=self.state.gyro_bias.copy(),
                    accel_bias=self.state.accel_bias.copy(),
                    degenerate=match["degenerate"])
