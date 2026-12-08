import numpy as np


def wrap(a):
    return (np.asarray(a) + np.pi) % (2 * np.pi) - np.pi


def rotation(yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, -s], [s, c]])


def transform(points, pose):
    return np.asarray(points)[..., :2] @ rotation(pose[2]).T + pose[:2]


def untransform(points, pose):
    return (np.asarray(points)[..., :2] - pose[:2]) @ rotation(pose[2])


def compose(a, b):
    return np.r_[transform(np.asarray(b[:2])[None], a)[0], wrap(a[2] + b[2])]


def between(a, b):
    return np.r_[untransform(np.asarray(b[:2])[None], a)[0], wrap(b[2] - a[2])]


def integrate(pose, velocity, dt):
    """Exact constant body twist integration for a holonomic quadruped."""
    vx, vy, w = velocity
    angle = w * dt
    if abs(w) < 1e-8:
        delta = np.array([vx * dt, vy * dt, angle])
    else:
        s, c = np.sin(angle) / w, (1 - np.cos(angle)) / w
        delta = np.array([s * vx - c * vy, c * vx + s * vy, angle])
    return compose(pose, delta)
