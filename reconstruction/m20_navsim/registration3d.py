"""Six-DoF point-to-plane registration and inertial propagation kernels.

Not a replacement for the original GTSAM/IKFoM covariance and bias estimator.
"""
from dataclasses import dataclass, field
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation


def skew(x):
    a,b,c=x
    return np.array([[0.,-c,b],[c,0.,-a],[-b,a,0.]])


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
    return np.asarray(points) @ pose[:3,:3].T + pose[:3,3]


def pose_vector(pose):
    return np.r_[pose[:3,3],Rotation.from_matrix(pose[:3,:3]).as_rotvec()]


def pose_matrix(vector):
    pose=np.eye(4)
    pose[:3,3]=vector[:3]
    pose[:3,:3]=Rotation.from_rotvec(vector[3:]).as_matrix()
    return pose


class PointToPlaneICP:
    def __init__(self, map_points, max_iterations=20, max_correspondence=.667, evaluation_distance=.3):
        self.points=np.asarray(map_points,float).reshape(-1,3)
        if len(self.points)<12:
            raise ValueError("At least 12 finite map points are required")
        self.tree=cKDTree(self.points)
        _,ids=self.tree.query(self.points,k=12)
        q=self.points[ids];q=q-q.mean(axis=1,keepdims=True)
        eigenvalues,eigenvectors=np.linalg.eigh(np.einsum("nki,nkj->nij",q,q))
        self.normals=eigenvectors[:,:,0]
        self.planarity=eigenvalues[:,0]/np.maximum(eigenvalues.sum(axis=1),1e-12)
        self.iterations,self.max_distance,self.eval_distance=max_iterations,max_correspondence,evaluation_distance

    def align(self, scan, initial=None):
        scan=np.asarray(scan,float).reshape(-1,3)
        scan=scan[np.isfinite(scan).all(axis=1)]
        pose=np.eye(4) if initial is None else np.array(initial,float).copy()
        converged=False;h=np.eye(6)*1e-8;iteration=0
        for iteration in range(1,self.iterations+1):
            world=transform3d(scan,pose)
            distance,ids=self.tree.query(world)
            mask=(distance<self.max_distance)&(self.planarity[ids]<.15)
            if mask.sum()<12:
                break
            n=self.normals[ids[mask]];p=world[mask]
            residual=np.sum(n*(p-self.points[ids[mask]]),axis=1)
            jac=np.c_[n,np.cross(p,n)]
            weight=np.minimum(1.,.1/np.maximum(abs(residual),1e-10))
            h=jac.T@(jac*weight[:,None])+np.eye(6)*1e-8
            delta=-np.linalg.solve(h,jac.T@(weight*residual))
            norm=np.linalg.norm(delta[:3]);angle=np.linalg.norm(delta[3:])
            if norm>.5:delta[:3]*=.5/norm
            if angle>.2:delta[3:]*=.2/angle
            dr=Rotation.from_rotvec(delta[3:]).as_matrix()
            pose[:3,:3]=dr@pose[:3,:3]
            pose[:3,3]=dr@pose[:3,3]+delta[:3]
            if norm<1e-4 and angle<1e-4:
                converged=True;break
        distance,_=self.tree.query(transform3d(scan,pose))
        mask=distance<self.eval_distance
        rmse=float(np.sqrt(np.mean(distance[mask]**2))) if mask.any() else float("inf")
        covariance=np.linalg.pinv(h)*max(1e-6,rmse**2) if np.isfinite(rmse) else np.eye(6)*1e6
        return dict(pose=pose,rmse=rmse,inlier_ratio=float(mask.mean()) if len(mask) else 0.,
                    covariance=covariance,converged=converged,iterations=iteration,
                    condition_number=float(np.linalg.cond(h)))


@dataclass
class InertialState:
    position: np.ndarray = field(default_factory=lambda:np.zeros(3))
    rotation: np.ndarray = field(default_factory=lambda:np.eye(3))
    velocity: np.ndarray = field(default_factory=lambda:np.zeros(3))
    gyro_bias: np.ndarray = field(default_factory=lambda:np.zeros(3))
    accel_bias: np.ndarray = field(default_factory=lambda:np.zeros(3))

    def matrix(self):
        p=np.eye(4);p[:3,:3]=self.rotation;p[:3,3]=self.position
        return p

    def propagate(self, acceleration, gyro, dt, gravity=np.array([0.,0.,-9.80511])):
        if dt<=0 or not np.isfinite(dt):
            raise ValueError("IMU dt must be finite and positive")
        omega=np.asarray(gyro)-self.gyro_bias
        mid=self.rotation@Rotation.from_rotvec(omega*dt/2).as_matrix()
        a=mid@(np.asarray(acceleration)-self.accel_bias)+gravity
        self.position=self.position+self.velocity*dt+.5*a*dt**2
        self.velocity=self.velocity+a*dt
        self.rotation=self.rotation@Rotation.from_rotvec(omega*dt).as_matrix()
        return self


def deskew3d(points, acquisition_poses, end_pose):
    """Known/interpolated IMU poses at each return; transform into scan-end frame."""
    points=np.asarray(points)
    acquisition_poses=np.asarray(acquisition_poses)
    if acquisition_poses.shape!=(len(points),4,4):
        raise ValueError("One acquisition pose is required per point")
    world=np.einsum("nij,nj->ni",acquisition_poses[:,:3,:3],points)+acquisition_poses[:,:3,3]
    return (world-end_pose[:3,3])@end_pose[:3,:3]


class PoseGraph6D:
    """Fixed-window SE3 pose graph with analytic Jacobians and Schur marginalization.

    Pose-only surrogate: the original joint velocity/bias/gravity graph remains
    unimplemented; pose marginalization uses an exact 6x6 Schur complement.
    """
    _REL_SIGMA = np.array([.07]*3 + [.035]*3)
    _INIT_SIGMA = np.array([.02]*3 + [.01]*3)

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

    @staticmethod
    def _prior_inv_var(cov):
        sigma = np.clip(np.sqrt(np.maximum(np.diag(cov), 1e-6)), .01, .2)
        return 1.0 / (sigma ** 2)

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
            inv_var = self._prior_inv_var(f0["cov"])
            r, jp = _se3_prior_residual_jacobian(p0, f0["map_prior"])
            w = _huber_weight_6d(r * np.sqrt(inv_var), self.huber_delta)
            w_mat = np.diag(w * inv_var)
            h00 += jp.T @ w_mat @ jp
            b0 += jp.T @ (w_mat @ r)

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
                    inv_var = self._prior_inv_var(f["cov"])
                    r, jp = _se3_prior_residual_jacobian(poses[i], f["map_prior"])
                    w = _huber_weight_6d(r * np.sqrt(inv_var), self.huber_delta)
                    w_mat = np.diag(w * inv_var)
                    h[si, si] += jp.T @ w_mat @ jp
                    g[si] += jp.T @ (w_mat @ r)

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
    """Runnable 6DoF fusion surrogate, accepting only sensor measurements.

    IMU tuples are (dt, specific_acceleration_xyz, angular_velocity_xyz).
    The scan is already deskewed in the body frame. Fixed known extrinsics
    must be applied by the caller. Biases are propagated, not estimated.
    """
    def __init__(self,map_points,initial_pose=None):
        from .localization import LocalizationMonitor
        import yaml
        from .maps import ROOT
        self.config=yaml.safe_load((ROOT/"opt/robot/share/localization/conf/params.yaml").read_text())
        self.icp=PointToPlaneICP(map_points)
        self.state=InertialState()
        if initial_pose is not None:
            self.state.position=initial_pose[:3,3].copy()
            self.state.rotation=initial_pose[:3,:3].copy()
        self.graph=PoseGraph6D()
        self.monitor=LocalizationMonitor(self.config["monitor"])
        self.streak=0
        self.last_timestamp=None

    def update(self,scan,imu_samples,timestamp,leg_delta=None):
        from .localization import Match
        old=self.state.matrix()
        if self.last_timestamp is not None and timestamp<=self.last_timestamp:
            raise ValueError("Nonmonotonic 6DoF sensor timestamp")
        for dt,acceleration,gyro in imu_samples:
            self.state.propagate(acceleration,gyro,dt)
        prediction=self.state.matrix()
        if leg_delta is not None:
            leg_prediction=old@leg_delta
            prediction[:3,3]=.2*prediction[:3,3]+.8*leg_prediction[:3,3]
        relative=np.linalg.inv(old)@prediction
        match=self.icp.align(scan,prediction)
        gate=self.config["static_map_registration"]
        good=match["inlier_ratio"]>=gate["valid_global_registration_ratio_thresh"] and match["rmse"]<=gate["valid_global_registration_matching_error_thresh"]
        self.streak=self.streak+1 if good else 0
        inserted=self.streak>=gate["admission_required_consecutive_success"]
        pose=self.graph.add(prediction,relative,match["pose"] if inserted else None,match["covariance"])
        dt=timestamp-self.last_timestamp if self.last_timestamp is not None else .1
        dt=max(dt,1e-6)
        self.state.position=pose[:3,3].copy();self.state.rotation=pose[:3,:3].copy()
        self.state.velocity=.5*self.state.velocity+.5*(pose[:3,3]-old[:3,3])/dt
        proxy=Match(np.zeros(3),match["rmse"],match["inlier_ratio"],np.eye(3),match["converged"],match["iterations"])
        speed=np.linalg.norm(relative[:3,3])/dt
        angular=Rotation.from_matrix(relative[:3,:3]).magnitude()/dt
        health=self.monitor.update(timestamp,proxy,inserted,speed,angular)
        self.last_timestamp=timestamp
        return dict(pose=pose,state=health,rmse=match["rmse"],inlier_ratio=match["inlier_ratio"],
                    global_inserted=inserted,accepted_frames=self.streak)
