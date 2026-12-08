"""Planar scan-to-map SLAM surrogate; vendor IKFoM implementation is absent."""
import numpy as np
from .geometry import transform, compose, between
from .localization import PointToLineICP
from .maps import GridMap


class LidarMapper:
    def __init__(self, resolution=.10, shape=(220,300), origin=(-5.,-5.)):
        self.resolution, self.shape, self.origin = resolution, shape, np.asarray(origin)
        self.logodds = np.zeros(shape)
        self.observed = np.zeros(shape,bool)
        self.pose = np.zeros(3)
        self.points = np.empty((0,2))
        self.trajectory = []

    def update(self, scan, odom_delta, imu_delta_yaw=None):
        delta = np.asarray(odom_delta).copy()
        if imu_delta_yaw is not None:
            delta[2] = .2*delta[2]+.8*imu_delta_yaw
        prediction = compose(self.pose,delta)
        if len(self.points) > 30 and len(scan)>10:
            match = PointToLineICP(self.points).align(scan,prediction)
            self.pose = match.pose if match.inlier_ratio>.6 and match.rmse<.25 else prediction
        else:
            self.pose = prediction
        endpoints = transform(scan,self.pose)
        self.points = np.vstack([self.points,endpoints])
        voxels = np.floor(self.points/.1).astype(int)
        _, ids = np.unique(voxels,axis=0,return_index=True)
        self.points = self.points[ids]
        # Log odds ray integration. Each scan cell is counted once to avoid
        # beam-density-dependent confidence; occupied endpoints take precedence.
        free_cells, occupied_cells = [], []
        for endpoint in endpoints:
            n = max(2,int(np.ceil(np.linalg.norm(endpoint-self.pose[:2])/self.resolution*2)))
            ray = np.linspace(self.pose[:2],endpoint,n)
            q = np.floor((ray-self.origin)/self.resolution).astype(int)
            free_cells.extend(q[:-1])
            occupied_cells.append(q[-1])
        for cells, update in ((free_cells,-.35),(occupied_cells,.85)):
            if not cells:
                continue
            q = np.unique(np.asarray(cells),axis=0)
            valid=(q[:,0]>=0)&(q[:,0]<self.shape[1])&(q[:,1]>=0)&(q[:,1]<self.shape[0])
            q=q[valid]
            self.logodds[q[:,1],q[:,0]] += update
            self.observed[q[:,1],q[:,0]] = True
        self.logodds = np.clip(self.logodds,-4.,4.)
        self.trajectory.append(self.pose.copy())
        return self.pose.copy()

    def grid(self):
        return GridMap((self.logodds>0.65)|~self.observed,self.resolution,self.origin,~self.observed)
