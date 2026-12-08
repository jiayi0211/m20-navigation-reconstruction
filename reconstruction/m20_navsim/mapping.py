"""Planar scan-to-map SLAM surrogate with incremental local-submap ICP."""
import numpy as np
from .geometry import transform, compose
from .localization import PointToLineICP
from .maps import GridMap


class LidarMapper:
    def __init__(self, resolution=.10, shape=(220, 300), origin=(-5., -5.),
                 local_radius=16.0, rebuild_distance=0.5, rebuild_new_points=40):
        self.resolution, self.shape, self.origin = resolution, shape, np.asarray(origin, float)
        self.local_radius = float(local_radius)
        self.rebuild_distance = float(rebuild_distance)
        self.rebuild_new_points = int(rebuild_new_points)
        self.logodds = np.zeros(shape)
        self.observed = np.zeros(shape, bool)
        self.pose = np.zeros(3)
        self._voxel_map = {}
        self.points = np.empty((0, 2))
        self.trajectory = []
        self._submap_icp = None
        self._submap_center = None
        self._points_since_rebuild = 0

    def _get_local_icp(self, center):
        need_rebuild = (
            self._submap_icp is None
            or self._submap_center is None
            or float(np.linalg.norm(center - self._submap_center)) >= self.rebuild_distance
            or self._points_since_rebuild >= self.rebuild_new_points
        )
        if need_rebuild:
            diff = self.points - center
            local = self.points[(diff[:, 0] ** 2 + diff[:, 1] ** 2) <= self.local_radius ** 2]
            if len(local) < 12:
                local = self.points
            self._submap_icp = PointToLineICP(local)
            self._submap_center = center.copy()
            self._points_since_rebuild = 0
        return self._submap_icp

    def update(self, scan, odom_delta, imu_delta_yaw=None):
        delta = np.asarray(odom_delta, float).copy()
        if imu_delta_yaw is not None:
            delta[2] = .2 * delta[2] + .8 * imu_delta_yaw
        prediction = compose(self.pose, delta)
        if len(self.points) > 30 and len(scan) > 10:
            icp = self._get_local_icp(prediction[:2])
            match = icp.align(scan, prediction)
            self.pose = match.pose if match.inlier_ratio > .6 and match.rmse < .25 else prediction
        else:
            self.pose = prediction

        endpoints = transform(scan, self.pose)
        if len(endpoints):
            voxels = np.floor(endpoints / .1).astype(int)
            added = 0
            for pt, v in zip(endpoints, voxels):
                key = (int(v[0]), int(v[1]))
                if key not in self._voxel_map:
                    self._voxel_map[key] = pt
                    added += 1
            if added:
                self.points = np.array(list(self._voxel_map.values()), dtype=float)
                self._points_since_rebuild += added

        # Log odds ray integration. Each scan cell is counted once to avoid
        # beam-density-dependent confidence; occupied endpoints take precedence.
        free_cells, occupied_cells = [], []
        for endpoint in endpoints:
            n = max(2, int(np.ceil(np.linalg.norm(endpoint - self.pose[:2]) / self.resolution * 2)))
            ray = np.linspace(self.pose[:2], endpoint, n)
            q = np.floor((ray - self.origin) / self.resolution).astype(int)
            free_cells.extend(q[:-1])
            occupied_cells.append(q[-1])
        for cells, update in ((free_cells, -.35), (occupied_cells, .85)):
            if not cells:
                continue
            q = np.unique(np.asarray(cells), axis=0)
            valid = (q[:, 0] >= 0) & (q[:, 0] < self.shape[1]) & (q[:, 1] >= 0) & (q[:, 1] < self.shape[0])
            q = q[valid]
            self.logodds[q[:, 1], q[:, 0]] += update
            self.observed[q[:, 1], q[:, 0]] = True
        self.logodds = np.clip(self.logodds, -4., 4.)
        self.trajectory.append(self.pose.copy())
        return self.pose.copy()

    def grid(self):
        return GridMap((self.logodds > 0.65) | ~self.observed, self.resolution, self.origin, ~self.observed)
