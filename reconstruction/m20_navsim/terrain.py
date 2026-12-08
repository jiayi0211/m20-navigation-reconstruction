"""2.5D elevation and traversability reconstruction, with explicit unknowns."""
import numpy as np
from scipy import ndimage
import yaml
from .maps import ROOT


class ElevationTraversability:
    def __init__(self, config=None):
        c = yaml.safe_load((ROOT / "opt/robot/share/traversability_estimation/config_simu/traversability_estimation_params_m20_simu.yaml").read_text())
        self.c = c["traversability_estimation_node"]["ros__parameters"]
        self.c.update(config or {})
        self.history = []

    def accumulate(self, points_map, timestamp, ttl=2.):
        """Input must already be transformed into a fixed map coordinate frame."""
        self.history = [(t,p) for t,p in self.history if timestamp-t <= ttl]
        self.history.append((timestamp, np.asarray(points_map).copy()))
        return np.vstack([p for _,p in self.history])

    def build(self, points, resolution, origin, shape):
        points = np.asarray(points, float).reshape(-1, 3)
        points = points[np.isfinite(points).all(axis=1)]
        rows, cols = shape
        q = np.floor((points[:, :2]-origin)/resolution).astype(int)
        good = (q[:,0]>=0)&(q[:,0]<cols)&(q[:,1]>=0)&(q[:,1]<rows)
        points, q = points[good], q[good]
        height, top = np.full(shape, np.nan), np.full(shape, np.nan)
        count = np.zeros(shape, int)
        if len(q):
            ids = q[:,1]*cols+q[:,0]
            order = np.argsort(ids)
            starts = np.r_[0, np.flatnonzero(np.diff(ids[order]))+1, len(ids)]
            for a,b in zip(starts[:-1], starts[1:]):
                selected = order[a:b]
                y,x = q[selected[0],1], q[selected[0],0]
                height[y,x] = np.percentile(points[selected,2], 15)
                top[y,x] = points[selected,2].max()
                count[y,x] = b-a
        observed = count > 0
        slope, roughness, step = (np.full(shape, np.nan) for _ in range(3))
        for y,x in zip(*np.nonzero(observed)):
            ya,yb,xa,xb = max(0,y-1),min(rows,y+2),max(0,x-1),min(cols,x+2)
            sub = height[ya:yb,xa:xb]
            yy,xx = np.nonzero(np.isfinite(sub))
            if len(xx) < 3:
                continue
            a = np.c_[(xx+xa-x)*resolution,(yy+ya-y)*resolution,np.ones(len(xx))]
            if np.linalg.matrix_rank(a) < 3:
                continue
            z = sub[yy,xx]
            coeff = np.linalg.lstsq(a,z,rcond=None)[0]
            residual = z-a@coeff
            slope[y,x] = np.arctan(np.linalg.norm(coeff[:2]))
            roughness[y,x] = np.sqrt(np.mean(residual**2))
            # Remove the fitted slope so smooth ramps do not become steps.
            step[y,x] = np.ptp(residual)
        protrusion = top-height
        obstacle = observed & ((protrusion > self.c["obstacle_z_threshold"]) |
                              (step > self.c["step_critical"]))
        # slope_angle_threshold switches vendor slope mode, not an evidenced
        # absolute passability limit. A separate, labelled simulation option is used.
        obstacle |= observed & (slope > self.c.get("simulation_max_slope", .55))
        obstacle |= observed & (roughness > self.c.get("simulation_max_roughness", .12))
        unknown = ~observed | ~np.isfinite(slope)
        cost = self.c["costmap_height_weight"]*np.nan_to_num(protrusion) + self.c["costmap_roughness_weight"]*np.nan_to_num(roughness)
        return dict(height=height, count=count, slope=slope, roughness=roughness,
                    step=step, obstacle=obstacle, observed=observed, unknown=unknown,
                    cost=cost, costmap_enabled=self.c["costmap_switch"])
