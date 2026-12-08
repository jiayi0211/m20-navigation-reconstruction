"""Six-DoF point-to-plane registration and inertial propagation kernels.

Not a replacement for the original GTSAM/IKFoM covariance and bias estimator.
"""
from dataclasses import dataclass, field
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from scipy.optimize import least_squares


def skew(x):
    a,b,c=x
    return np.array([[0.,-c,b],[c,0.,-a],[-b,a,0.]])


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
    """Fixed-window pose priors and relative odometry in SE3.

    Pose-only surrogate: the original joint velocity/bias/gravity graph,
    incremental elimination, and Schur marginal priors remain unimplemented.
    """
    def __init__(self, window=8):
        self.window=window;self.frames=[]

    def add(self, predicted, relative=None, map_prior=None, covariance=None):
        self.frames.append(dict(pose=predicted.copy(),relative=relative,map_prior=map_prior,cov=covariance))
        if len(self.frames)>self.window:self.frames.pop(0)
        anchor=self.frames[0]["pose"].copy()

        def difference(a,b):
            return np.r_[a[:3,3]-b[:3,3],Rotation.from_matrix(b[:3,:3].T@a[:3,:3]).as_rotvec()]

        def residual(x):
            matrices=[pose_matrix(v) for v in x.reshape(-1,6)]
            out=list(difference(matrices[0],anchor)/np.array([.02]*3+[.01]*3))
            for i,(matrix,f) in enumerate(zip(matrices,self.frames)):
                if i and f["relative"] is not None:
                    actual=np.linalg.inv(matrices[i-1])@matrix
                    out.extend(difference(actual,f["relative"])/np.array([.07]*3+[.035]*3))
                if f["map_prior"] is not None:
                    sigma=np.clip(np.sqrt(np.maximum(np.diag(f["cov"]),1e-6)),.01,.2)
                    out.extend(difference(matrix,f["map_prior"])/sigma)
            return np.array(out)
        x=np.array([pose_vector(f["pose"]) for f in self.frames]).ravel()
        result=least_squares(residual,x,max_nfev=5,loss="huber")
        for f,v in zip(self.frames,result.x.reshape(-1,6)):f["pose"]=pose_matrix(v)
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
