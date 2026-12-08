"""2.5D elevation and traversability reconstruction, with explicit unknowns."""
import numpy as np
import yaml
from .maps import ROOT


class ElevationTraversability:
    def __init__(self, config=None):
        c = yaml.safe_load((ROOT / "opt/robot/share/traversability_estimation/config_simu/traversability_estimation_params_m20_simu.yaml").read_text())
        self.c = c["traversability_estimation_node"]["ros__parameters"]
        self.c.update(config or {})
        self.history = []

    def clear_history(self):
        self.history.clear()

    def accumulate(self, points_map, timestamp, ttl=2.):
        """Input must already be transformed into a fixed map coordinate frame."""
        self.history = [(t, p) for t, p in self.history if timestamp - t <= ttl]
        pts = np.asarray(points_map, float).reshape(-1, 3)
        if len(pts):
            self.history.append((timestamp, pts.copy()))
        return np.vstack([p for _, p in self.history]) if self.history else np.empty((0, 3))

    def build(self, points, resolution, origin, shape):
        points = np.asarray(points, float).reshape(-1, 3)
        points = points[np.isfinite(points).all(axis=1)]
        rows, cols = shape
        q = np.floor((points[:, :2] - origin) / resolution).astype(int)
        good = (q[:, 0] >= 0) & (q[:, 0] < cols) & (q[:, 1] >= 0) & (q[:, 1] < rows)
        points, q = points[good], q[good]
        height, top = np.full(shape, np.nan), np.full(shape, np.nan)
        count = np.zeros(shape, int)
        if len(q):
            ids = q[:, 1] * cols + q[:, 0]
            zs = points[:, 2]
            # Single C-level lexsort by (cell_id, z) replaces per-cell np.percentile loops.
            order = np.lexsort((zs, ids))
            ids_s = ids[order]
            zs_s = zs[order]
            starts = np.r_[0, np.flatnonzero(np.diff(ids_s)) + 1, len(ids_s)]
            cell_counts = np.diff(starts)
            cell_ids = ids_s[starts[:-1]]
            cy, cx = np.divmod(cell_ids, cols)
            pos = 0.15 * (cell_counts - 1)
            lo = np.floor(pos).astype(int)
            hi = np.ceil(pos).astype(int)
            frac = pos - lo
            base = starts[:-1]
            height[cy, cx] = zs_s[base + lo] * (1.0 - frac) + zs_s[base + hi] * frac
            top[cy, cx] = zs_s[starts[1:] - 1]
            count[cy, cx] = cell_counts

        observed = count > 0
        slope, roughness, step = (np.full(shape, np.nan) for _ in range(3))

        # Vectorized 3x3 local plane fit: solve normal equations for all observed cells at once.
        if observed.any():
            pad_h = np.pad(height, 1, mode="constant", constant_values=np.nan)
            pad_obs = np.isfinite(pad_h)
            offsets = [(dy, dx) for dy in (-1, 0, 1) for dx in (-1, 0, 1)]
            z_stack = np.stack([pad_h[1 + dy:1 + dy + rows, 1 + dx:1 + dx + cols] for dy, dx in offsets], axis=-1)
            m_stack = np.stack([pad_obs[1 + dy:1 + dy + rows, 1 + dx:1 + dx + cols] for dy, dx in offsets], axis=-1)
            dx_vec = np.array([dx * resolution for _, dx in offsets], dtype=float)
            dy_vec = np.array([dy * resolution for dy, _ in offsets], dtype=float)

            oy, ox = np.nonzero(observed)
            m = m_stack[oy, ox]  # (N, 9)
            z = np.where(m, z_stack[oy, ox], 0.0)  # (N, 9)
            n_valid = m.sum(axis=1)
            enough = n_valid >= 3
            if enough.any():
                oy_e, ox_e = oy[enough], ox[enough]
                m_e = m[enough].astype(float)
                z_e = z[enough]
                s_xx = m_e @ (dx_vec ** 2)
                s_yy = m_e @ (dy_vec ** 2)
                s_xy = m_e @ (dx_vec * dy_vec)
                s_x = m_e @ dx_vec
                s_y = m_e @ dy_vec
                s_1 = m_e.sum(axis=1)

                rhs_x = z_e @ dx_vec
                rhs_y = z_e @ dy_vec
                rhs_1 = z_e.sum(axis=1)

                ata = np.zeros((len(oy_e), 3, 3))
                ata[:, 0, 0] = s_xx; ata[:, 0, 1] = s_xy; ata[:, 0, 2] = s_x
                ata[:, 1, 0] = s_xy; ata[:, 1, 1] = s_yy; ata[:, 1, 2] = s_y
                ata[:, 2, 0] = s_x;  ata[:, 2, 1] = s_y;  ata[:, 2, 2] = s_1
                atb = np.stack([rhs_x, rhs_y, rhs_1], axis=-1)

                det = np.linalg.det(ata)
                nonsingular = np.abs(det) > 1e-12
                if nonsingular.any():
                    coeff = np.linalg.solve(ata[nonsingular], atb[nonsingular])  # (K, 3)
                    fitted = (coeff[:, 0:1] * dx_vec[None, :]
                              + coeff[:, 1:2] * dy_vec[None, :]
                              + coeff[:, 2:3])
                    mask_k = m[enough][nonsingular]
                    res = np.where(mask_k, z_e[nonsingular] - fitted, 0.0)
                    cnt_k = mask_k.sum(axis=1)
                    rms = np.sqrt(np.sum(res ** 2, axis=1) / cnt_k)
                    res_max = np.where(mask_k, res, -np.inf).max(axis=1)
                    res_min = np.where(mask_k, res, np.inf).min(axis=1)

                    ky, kx = oy_e[nonsingular], ox_e[nonsingular]
                    slope[ky, kx] = np.arctan(np.hypot(coeff[:, 0], coeff[:, 1]))
                    roughness[ky, kx] = rms
                    # Remove the fitted slope so smooth ramps do not become steps.
                    step[ky, kx] = res_max - res_min

        protrusion = top - height
        obstacle = observed & ((protrusion > self.c["obstacle_z_threshold"]) |
                               (step > self.c["step_critical"]))
        # slope_angle_threshold switches vendor slope mode, not an evidenced
        # absolute passability limit. A separate, labelled simulation option is used.
        obstacle |= observed & (slope > self.c.get("simulation_max_slope", .55))
        obstacle |= observed & (roughness > self.c.get("simulation_max_roughness", .12))
        unknown = ~observed | ~np.isfinite(slope)
        cost = (self.c["costmap_height_weight"] * np.nan_to_num(protrusion)
                + self.c["costmap_roughness_weight"] * np.nan_to_num(roughness))
        return dict(height=height, count=count, slope=slope, roughness=roughness,
                    step=step, obstacle=obstacle, observed=observed, unknown=unknown,
                    cost=cost, costmap_enabled=self.c["costmap_switch"])
