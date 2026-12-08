from pathlib import Path
from dataclasses import dataclass
import re
import numpy as np
import yaml
from scipy import ndimage
from .geometry import rotation

ROOT = Path(__file__).resolve().parents[2]
MAP_DIR = ROOT / "var/opt/robot/data/maps/map-20261020-104032"


def read_pgm(path):
    # A token parser, rather than splitting binary pixels on whitespace.
    data = Path(path).read_bytes()
    match = re.match(rb"P([25])\s+((?:#[^\n]*\n\s*)*)(\d+)\s+(\d+)\s+(\d+)\s", data)
    if not match:
        raise ValueError("Unsupported PGM header")
    mode, _, w, h, maximum = match.groups()
    w, h, maximum = int(w), int(h), int(maximum)
    payload = data[match.end():]
    if mode == b"5":
        dtype = np.uint8 if maximum < 256 else ">u2"
        pixels = np.frombuffer(payload, dtype=dtype, count=w * h)
    else:
        pixels = np.fromstring(payload.decode(), sep=" ", dtype=int)
    if pixels.size != w * h:
        raise ValueError("Truncated PGM")
    return pixels.reshape(h, w).astype(float) / maximum


def read_pcd(path, stride=1):
    """Read shipped PCD binary/ascii (not binary_compressed), preserve xyz."""
    header = {}
    with open(path, "rb") as f:
        while True:
            line = f.readline()
            if not line:
                raise ValueError("PCD DATA header absent")
            parts = line.decode("ascii").strip().split()
            if not parts or parts[0].startswith("#"):
                continue
            header[parts[0]] = parts[1:]
            if parts[0] == "DATA":
                break
        if parts[1] == "binary":
            fields = header["FIELDS"]
            counts = header.get("COUNT", ["1"] * len(fields))
            types = {"F": "f", "I": "i", "U": "u"}
            dtype = np.dtype([(n, "<" + types[t] + s, (int(c),))
                              for n, t, s, c in zip(fields, header["TYPE"], header["SIZE"], counts)])
            a = np.fromfile(f, dtype=dtype, count=int(header["POINTS"][0]))
            xyz = np.column_stack([a[n][:, 0] for n in ("x", "y", "z")])
        elif parts[1] == "ascii":
            a = np.loadtxt(f)
            xyz = a[:, [header["FIELDS"].index(n) for n in ("x", "y", "z")]]
        else:
            raise ValueError("binary_compressed PCD requires an LZF decoder")
    return xyz[::stride][np.isfinite(xyz[::stride]).all(axis=1)]


@dataclass
class GridMap:
    occupied: np.ndarray
    resolution: float
    origin: np.ndarray
    unknown: np.ndarray = None

    def __post_init__(self):
        self.occupied = np.asarray(self.occupied, bool)
        self.origin = np.asarray(self.origin, float)[:2]
        if self.unknown is None:
            self.unknown = np.zeros_like(self.occupied)
        self.clearance = ndimage.distance_transform_edt(~self.occupied) * self.resolution

    @classmethod
    def load(cls, yaml_path, unknown_blocked=True):
        p = Path(yaml_path)
        c = yaml.safe_load(p.read_text())
        # Original paths are absolute on robot; resolve locally by basename.
        img = np.flipud(read_pgm(p.parent / Path(c["image"]).name))
        probability = img if c.get("negate", 0) else 1 - img
        known_occ = probability >= c["occupied_thresh"]
        unknown = (probability > c["free_thresh"]) & ~known_occ
        return cls(known_occ | (unknown & unknown_blocked), c["resolution"], c["origin"], unknown)

    def indices(self, xy):
        return np.floor((np.asarray(xy) - self.origin) / self.resolution).astype(int)

    def blocked(self, xy):
        q = self.indices(xy)
        shape = q.shape[:-1]
        q = q.reshape(-1, 2)
        h, w = self.occupied.shape
        valid = (q[:, 0] >= 0) & (q[:, 0] < w) & (q[:, 1] >= 0) & (q[:, 1] < h)
        out = np.ones(len(q), bool)
        out[valid] = self.occupied[q[valid, 1], q[valid, 0]]
        return out.reshape(shape)

    def footprint_free(self, pose, length=0.84, width=0.50, margin=0.03):
        xs = np.linspace(-length / 2 - margin, length / 2 + margin,
                         max(3, int(np.ceil((length + 2 * margin) / (self.resolution * .7))) + 1))
        ys = np.linspace(-width / 2 - margin, width / 2 + margin,
                         max(3, int(np.ceil((width + 2 * margin) / (self.resolution * .7))) + 1))
        x, y = np.meshgrid(xs, ys)
        world = np.c_[x.ravel(), y.ravel()] @ rotation(pose[2]).T + pose[:2]
        return not self.blocked(world).any()

    def boundary_points(self, include_unknown=False):
        wall = self.occupied if include_unknown else self.occupied & ~self.unknown
        edge = wall & ~ndimage.binary_erosion(wall)
        y, x = np.nonzero(edge)
        return self.origin + (np.c_[x, y] + .5) * self.resolution

    def lidar(self, pose, rng, beams=360, max_range=14., noise=.012):
        angles = np.linspace(-np.pi, np.pi, beams, endpoint=False)
        directions = np.c_[np.cos(angles + pose[2]), np.sin(angles + pose[2])]
        ranges = np.arange(self.resolution * .5, max_range, self.resolution * .5)
        samples = pose[:2] + directions[:, None, :] * ranges[None, :, None]
        hit = self.blocked(samples)
        has_hit = hit.any(axis=1)
        distances = ranges[np.argmax(hit, axis=1)][has_hit]
        distances = np.maximum(.05, distances + rng.normal(0, noise, len(distances)))
        return np.c_[np.cos(angles[has_hit]), np.sin(angles[has_hit])] * distances[:, None]


def synthetic_map():
    grid = np.zeros((160, 220), bool)
    grid[:3] = grid[-3:] = True
    grid[:, :3] = grid[:, -3:] = True
    grid[3:105, 100:106] = True  # a wall with a southern passage
    grid[122:135, 40:70] = True
    grid[38:57, 155:175] = True
    return GridMap(grid, .1, np.array([0., 0.]))
