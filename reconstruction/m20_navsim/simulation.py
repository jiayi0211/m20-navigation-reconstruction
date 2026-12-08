"""Deterministic sensor/estimator/controller/plant closed-loop simulation."""
from pathlib import Path
import json
import time
import numpy as np
from scipy import ndimage
from .maps import GridMap, synthetic_map, MAP_DIR
from .geometry import integrate, transform, wrap
from .planning import HybridAStar, TemplatePlanner
from .localization import Localizer
from .terrain import ElevationTraversability


class SensorSimulator:
    """Truth is private to the simulated environment and evaluation layer."""
    def __init__(self, grid, start, rng):
        self.grid, self.truth, self.rng = grid, np.asarray(start, float), rng
        self.collisions = 0

    def measure(self, previous_command, dt, environment, drop_lidar=False):
        # Small actuator error, noisy leg odometry and IMU; no truth pose is
        # passed through the estimator/controller APIs.
        actual = np.asarray(previous_command) * np.array([.995, 1.005, 1.002])
        candidate = integrate(self.truth, actual, dt)
        if not environment.footprint_free(candidate):
            self.collisions += 1
            actual[:] = 0.
        self.truth = integrate(self.truth, actual, dt)
        measured_velocity = actual.copy()
        measured_velocity[:2] += self.rng.normal(0, .012, 2)
        measured_velocity[0] += .006
        measured_velocity[2] += self.rng.normal(0, .006)
        odom_delta = integrate(np.zeros(3), measured_velocity, dt)
        imu_delta = actual[2] * dt + self.rng.normal(0, .002) * np.sqrt(dt) + .0002 * dt
        scan = np.empty((0, 2)) if drop_lidar else environment.lidar(self.truth, self.rng, beams=360)
        return scan, odom_delta, imu_delta


def real_map_endpoints(grid):
    labels, count = ndimage.label(grid.clearance > .8)
    sizes = np.bincount(labels.ravel())
    sizes[0] = 0
    if count == 0:
        raise ValueError("No connected free area for M20 footprint")
    y, x = np.nonzero(labels == int(sizes.argmax()))
    xy = grid.origin + (np.c_[x, y] + .5) * grid.resolution
    index = int(np.argmin(np.linalg.norm(xy, axis=1)))
    start = xy[index]
    distance = np.linalg.norm(xy - start, axis=1)
    # Keep an inspectable, bounded test route on the copied real map.
    target_index = np.argmin(abs(distance - 8.) + .03 * np.abs(xy[:, 1] - start[1]))
    goal = xy[target_index]
    yaw = np.arctan2(goal[1] - start[1], goal[0] - start[0])
    return np.r_[start, yaw], np.r_[goal, yaw]


def _grid_with_observed_obstacles(base_grid, observed_xy, inflate_cells=1):
    """Build a temporary planning grid fusing static map and live sensor obstacles."""
    occ = base_grid.occupied.copy()
    if len(observed_xy):
        q = base_grid.indices(observed_xy)
        h, w = occ.shape
        valid = (q[:, 0] >= 0) & (q[:, 0] < w) & (q[:, 1] >= 0) & (q[:, 1] < h)
        if valid.any():
            dyn = np.zeros_like(occ)
            dyn[q[valid, 1], q[valid, 0]] = True
            if inflate_cells > 0:
                dyn = ndimage.binary_dilation(dyn, iterations=inflate_cells)
            occ |= dyn
    return GridMap(occ, base_grid.resolution, base_grid.origin, base_grid.unknown)


def _novel_obstacles(base_grid, observed_xy, static_margin=0.25):
    """Filter live observations to unmapped obstacles away from static walls."""
    if not len(observed_xy):
        return np.empty((0, 2))
    q = base_grid.indices(observed_xy)
    h, w = base_grid.occupied.shape
    valid = (q[:, 0] >= 0) & (q[:, 0] < w) & (q[:, 1] >= 0) & (q[:, 1] < h)
    if not valid.any():
        return np.empty((0, 2))
    pts = observed_xy[valid]
    qv = q[valid]
    return pts[base_grid.clearance[qv[:, 1], qv[:, 0]] > static_margin]


def _path_obstructed(path, pose, novel_obs, lookahead=4.5, clearance=0.55):
    """Return True if the upcoming reference path intersects novel obstacles."""
    if not len(path) or not len(novel_obs):
        return False
    nearest = int(np.argmin(np.linalg.norm(path[:, :2] - pose[:2], axis=1)))
    ahead = path[nearest:, :2]
    window = ahead[np.linalg.norm(ahead - pose[:2], axis=1) <= lookahead]
    if not len(window):
        return False
    d_obs = np.linalg.norm(window[:, None, :] - novel_obs[None, :, :], axis=2)
    return bool(np.min(d_obs) < clearance)


def run_navigation(scenario="baseline", output="results/baseline", seed=7, max_steps=1000):
    output = Path(output)
    output.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(seed)
    grid = GridMap.load(MAP_DIR / "occ_grid.yaml") if scenario == "realmap" else synthetic_map()
    start, goal = real_map_endpoints(grid) if scenario == "realmap" else (np.array([2., 2., 0.]), np.array([19., 12., 0.]))
    map_points = grid.boundary_points(include_unknown=True)
    # Map, start/goal are task inputs. The estimator never receives truth.
    localizer = Localizer(map_points)
    localizer.initialize(start + np.array([.10, .06, .015]))
    planner = HybridAStar(grid)
    wall_start = time.monotonic()
    path = planner.plan(localizer.pose, goal)
    planning_s = time.monotonic() - wall_start
    if not len(path):
        raise RuntimeError("Hybrid A* found no safe path")
    controller = TemplatePlanner({"maxSpeedX": 1., "maxSpeedY": .5})
    terrain = ElevationTraversability()
    terrain_obstacles = np.empty((0, 2))
    terrain_updates = 0
    plant = SensorSimulator(grid, start, rng)
    command = np.zeros(3)
    records, scans, odom_records, imu_records = [], [], [], []
    states, controller_states = [], []
    dt = .1
    min_clearance = float("inf")
    dynamic_seen = 0
    dynamic_replans = 0
    blocked_streak = 0
    path_blocked_streak = 0
    last_replan_stamp = -10.0
    for i in range(max_steps):
        stamp = i * dt
        environment = grid
        # Environment-only obstacle event. Its position is never sent to a planner.
        if scenario == "dynamic" and 11. <= stamp < 24.:
            occupied = grid.occupied.copy()
            yy, xx = np.indices(occupied.shape)
            world = grid.origin + np.stack([xx + .5, yy + .5], axis=-1) * grid.resolution
            center = np.array([7., 7.])
            occupied |= np.linalg.norm(world - center, axis=-1) < .6
            environment = GridMap(occupied, grid.resolution, grid.origin)
        dropped = scenario == "loss" and 17. <= stamp < 22.
        scan, odom, imu = plant.measure(command, dt, environment, dropped)
        result = localizer.update(scan, odom, imu, stamp)
        estimate = result["pose"]
        # Scan endpoints in the estimated map frame are the only dynamic input.
        measured_obstacles = transform(scan, estimate)
        if len(scan) and i % 5 == 0:
            # Flat-floor 2.5D sensor model: horizontal wall returns at z=.6m,
            # and downward ground returns on the unobstructed part of each ray.
            # This model is a simulation assumption, not recovered sensor data.
            body_floor = np.concatenate([scan * f for f in (.25, .5, .75, .90)])
            floor = transform(body_floor, estimate)
            cloud = np.vstack([np.c_[floor, np.zeros(len(floor))],
                               np.c_[measured_obstacles, np.full(len(scan), .6)]])
            accumulated = terrain.accumulate(cloud, stamp, ttl=2.0)
            terrain_origin = estimate[:2] - 6.
            layers = terrain.build(accumulated, .2, terrain_origin, (60, 60))
            yy, xx = np.nonzero(layers["obstacle"])
            terrain_obstacles = terrain_origin + (np.c_[xx, yy] + .5) * .2
            terrain_updates += 1
        if not len(scan):
            terrain.clear_history()
            terrain_obstacles = np.empty((0, 2))
        obstacles = np.vstack([map_points, measured_obstacles, terrain_obstacles])
        if result["state"] == "tracking" and len(scan) >= 6:
            command = controller.command(estimate, path, obstacles, dt)
            live_obs = np.vstack([measured_obstacles, terrain_obstacles]) if len(terrain_obstacles) else measured_obstacles
            novel_obs = _novel_obstacles(grid, live_obs)
            blocked_streak = blocked_streak + 1 if controller.state == "blocked" else 0
            path_blocked_streak = (
                path_blocked_streak + 1 if _path_obstructed(path, estimate, novel_obs) else 0
            )
            if (blocked_streak >= 4 or path_blocked_streak >= 3) and stamp - last_replan_stamp >= 2.0:
                dyn_grid = _grid_with_observed_obstacles(grid, novel_obs if len(novel_obs) else live_obs, inflate_cells=1)
                detour = HybridAStar(dyn_grid, config={"max_expansions": 6000}).plan(estimate, goal)
                last_replan_stamp = stamp
                if len(detour):
                    path = detour
                    dynamic_replans += 1
                    blocked_streak = 0
                    path_blocked_streak = 0
                    command = controller.command(estimate, path, obstacles, dt)
        else:
            command = np.zeros(3)
            blocked_streak = 0
            path_blocked_streak = 0
        if scenario == "dynamic" and 11. <= stamp < 24. and controller.state == "blocked":
            dynamic_seen += 1
        truth = plant.truth.copy()
        q = environment.indices(truth[:2])
        min_clearance = min(min_clearance, environment.clearance[q[1], q[0]])
        records.append(np.r_[stamp, truth, estimate, command, result["rmse"], result["inlier_ratio"], result["global_inserted"]])
        scans.append(scan)
        odom_records.append(odom)
        imu_records.append(imu)
        states.append(result["state"])
        controller_states.append(controller.state)
        if controller.state == "done" and result["state"] == "tracking":
            break
    a = np.array(records)
    errors = np.linalg.norm(a[:, 1:3] - a[:, 4:6], axis=1)
    status_counts = {s: states.count(s) for s in sorted(set(states))}
    metrics = {"scenario": scenario, "seed": seed, "success": controller.state == "done",
               "steps": len(a), "simulation_seconds": float(a[-1, 0]),
               "wall_seconds": time.monotonic() - wall_start, "planning_seconds": planning_s,
               "hybrid_expansions": planner.expanded, "trajectory_templates": len(controller.points),
               "terrain_updates": terrain_updates, "dynamic_replans": dynamic_replans,
               "position_rmse_m": float(np.sqrt(np.mean(errors ** 2))), "max_position_error_m": float(errors.max()),
               "final_goal_error_m": float(np.linalg.norm(plant.truth[:2] - goal[:2])),
               "final_yaw_error_rad": abs(float(wrap(plant.truth[2] - goal[2]))),
               "collisions": plant.collisions, "minimum_center_clearance_m": min_clearance,
               "localization_states": status_counts, "dynamic_blocked_frames": dynamic_seen,
               "final_localization_state": states[-1], "final_controller_state": controller.state,
               "unsafe_commands_during_loss": int(np.sum((np.array(states) != "tracking") & (np.linalg.norm(a[:, 7:10], axis=1) > 1e-10))),
               "start": start.tolist(), "goal": goal.tolist(),
               "limits": "SE2 plant and localization; grid-raycast synthetic sensors, not original binary runtime"}
    (output / "metrics.json").write_text(json.dumps(metrics, indent=2, ensure_ascii=False) + "\n")
    np.savez_compressed(output / "trajectory.npz", records=a, path=path, states=np.array(states),
                        controller_states=np.array(controller_states), grid=grid.occupied, origin=grid.origin, resolution=grid.resolution, goal=goal)
    lengths = np.array([len(s) for s in scans])
    np.savez_compressed(output / "sensors.npz", scan_points=np.vstack(scans), scan_lengths=lengths,
                        odom=np.array(odom_records), imu_delta_yaw=np.array(imu_records),
                        timestamps=a[:, 0], initial_pose=start + np.array([.10, .06, .015]))
    render_result(output)
    return metrics


def render_result(output):
    import os
    os.environ.setdefault("MPLCONFIGDIR", "/tmp/m20-matplotlib")
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    output = Path(output)
    data = np.load(output / "trajectory.npz")
    a, p, g, o, r = data["records"], data["path"], data["grid"], data["origin"], float(data["resolution"])
    fig, (ax, err) = plt.subplots(1, 2, figsize=(13, 5), gridspec_kw={"width_ratios": [1.5, 1]})
    ax.imshow(g, origin="lower", cmap="gray_r", extent=[o[0], o[0] + g.shape[1] * r, o[1], o[1] + g.shape[0] * r], vmin=0, vmax=1)
    ax.plot(p[:, 0], p[:, 1], "--", color="#929aa5", label="Hybrid A* plan")
    ax.plot(a[:, 1], a[:, 2], color="#187c67", lw=2, label="Simulated truth")
    ax.plot(a[:, 4], a[:, 5], color="#e38836", lw=1, label="Estimated pose")
    ax.scatter(*data["goal"][:2], marker="*", s=100, color="#9f4d9c", label="Goal")
    if output.name == "dynamic":
        from matplotlib.patches import Circle
        ax.add_patch(Circle((7., 7.), .6, color="#b54d43", alpha=.6, label="Obstacle active 11-24s"))
    ax.set(xlabel="Map x (m)", ylabel="Map y (m)", title=output.name + " | M20 reconstruction")
    ax.legend(fontsize=8)
    ax.set_aspect("equal")
    error = np.linalg.norm(a[:, 1:3] - a[:, 4:6], axis=1)
    err.plot(a[:, 0], error, color="#e38836", label="Position error")
    states = data["states"]
    err.fill_between(a[:, 0], 0, max(.2, error.max()), where=states != "tracking", color="#dde3ed", alpha=.6, label="Initializing / lost / recovery")
    err.set(xlabel="Simulation time (s)", ylabel="Position error (m)", title="Noisy lidar + IMU + leg odometry")
    err.legend(fontsize=8)
    err.grid(alpha=.2)
    fig.tight_layout()
    fig.savefig(output / "trajectory.png", dpi=150)
    plt.close(fig)


def replay_sensors(path):
    path = Path(path)
    data = np.load(path)
    trajectory = np.load(path.with_name("trajectory.npz"))
    grid = GridMap(trajectory["grid"], float(trajectory["resolution"]), trajectory["origin"])
    localizer = Localizer(grid.boundary_points(include_unknown=True))
    localizer.initialize(data["initial_pose"])
    poses = []
    start = 0
    for i, length in enumerate(data["scan_lengths"]):
        scan = data["scan_points"][start:start + length]
        start += length
        poses.append(localizer.update(scan, data["odom"][i], data["imu_delta_yaw"][i], data["timestamps"][i])["pose"])
    difference = float(np.max(np.abs(np.array(poses) - trajectory["records"][:, 4:7])))
    return {"frames": len(poses), "max_replay_pose_difference": difference, "deterministic": difference < 1e-9}


def animate_result(output):
    """Render a standalone animated plot with the obstacle's actual lifetime."""
    import os
    os.environ.setdefault("MPLCONFIGDIR", "/tmp/m20-matplotlib")
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation, PillowWriter
    from matplotlib.patches import Circle
    output = Path(output)
    data = np.load(output / "trajectory.npz")
    a, p, g, o, r = data["records"], data["path"], data["grid"], data["origin"], float(data["resolution"])
    fig, ax = plt.subplots(figsize=(8, 6))
    ax.imshow(g, origin="lower", cmap="gray_r", extent=[o[0], o[0] + g.shape[1] * r, o[1], o[1] + g.shape[0] * r])
    ax.plot(p[:, 0], p[:, 1], "--", color="#a4adb8", label="Global plan")
    ax.scatter(*data["goal"][:2], marker="*", s=100, color="#9f4d9c")
    trail, = ax.plot([], [], c="#187c67", lw=2, label="Simulated motion")
    robot, = ax.plot([], [], "o", c="#187c67", markersize=7)
    estimate, = ax.plot([], [], "+", c="#e38836", markersize=8, label="Estimated pose")
    status = ax.text(.02, .97, "", transform=ax.transAxes, va="top", fontsize=9,
                     bbox=dict(facecolor="white", edgecolor="none", alpha=.8))
    obstacle = Circle((7., 7.), .6, color="#b54d43", alpha=.65)
    ax.add_patch(obstacle)
    ax.set(xlabel="Map x (m)", ylabel="Map y (m)", title="M20 offline navigation | " + output.name)
    ax.legend(loc="lower right", fontsize=8)
    ax.set_aspect("equal")
    fig.tight_layout()
    frames = list(range(0, len(a), 4))
    if frames[-1] != len(a) - 1:
        frames.append(len(a) - 1)

    def update(i):
        trail.set_data(a[:i + 1, 1], a[:i + 1, 2])
        robot.set_data([a[i, 1]], [a[i, 2]])
        estimate.set_data([a[i, 4]], [a[i, 5]])
        active = output.name == "dynamic" and 11. <= a[i, 0] < 24.
        obstacle.set_visible(active)
        status.set_text(f"t = {a[i, 0]:.1f} s | localization: {data['states'][i]}\ncontroller: {data['controller_states'][i]}" +
                        ("\nDynamic obstacle active" if active else ""))
        return trail, robot, estimate, status, obstacle
    animation = FuncAnimation(fig, update, frames=frames, interval=80, blit=False)
    animation.save(output / "replay.gif", writer=PillowWriter(fps=12))
    plt.close(fig)
