"""Loads the C++ library for the tests. Build it first: cmake -B build && cmake --build build"""
import ctypes
import os
import pathlib

import numpy as np

ROOT = pathlib.Path(__file__).resolve().parent.parent
BUILD = pathlib.Path(os.environ.get("BUILD", ROOT / "build"))
c = ctypes.CDLL(str(BUILD / "libbridge.so"))
D, I, P = ctypes.c_double, ctypes.c_int, ctypes.c_void_p
U = ctypes.c_uint32

for name, result, takes in [
    ("t_wrap", D, [D]), ("t_sinc_slope", D, [D]), ("t_advance", None, [P, D, D, D, P]), ("t_look", None, [P, P, P]),
    ("t_surprise", D, [P, P, P]), ("t_density", D, [D, P]), ("t_dice", None, [U, I, I, P]), ("t_comb", None, [P, I, D, P]),
    ("cloud_new", P, [I, P, D, D, U, I]), ("cloud_free", None, [P]), ("cloud_size", I, [P]), ("cloud_get", None, [P, P]),
    ("cloud_set", None, [P, P]), ("cloud_gather", None, [P, P, D, D]), ("cloud_scatter", None, [P]),
    ("cloud_move", None, [P, D, D, D]), ("cloud_weigh", None, [P, P, I, P, I]), ("cloud_renew", None, [P, P, I, P, I]),
    ("cloud_resize", None, [P, I]), ("cloud_worth", D, [P]), ("cloud_fit", D, [P]), ("cloud_fresh_share", D, [P]),
    ("cloud_belief", None, [P, P]), ("single_new", P, [P, D, D, I]), ("single_free", None, [P]),
    ("single_set", None, [P, P, P]), ("single_get", None, [P, P, P]), ("single_move", None, [P, D, D, D]),
    ("single_weigh", I, [P, P, I, P, I, P]), ("single_restarts", I, [P]), ("yard_posts", I, [I, P]),
    ("yard_free", I, [D, D, D]), ("t_scan", I, [P, I, P, U, P]), ("t_feel", None, [D, D, P, U, I, P]),
    ("t_round", None, [I, U, I, I, I, I, D, I, P]),
]:
    function = getattr(c, name)
    function.restype, function.argtypes = result, takes

ORDINARY, MIRRORED, ONE_MIRROR = 0, 1, 2
NO_FRESH, ANYWHERE, FROM_READINGS = 0, 1, 2


def flat(values):
    return np.ascontiguousarray(values, dtype=float)


def noise(speed_floor=0.05, speed_share=0.05, turn_floor=0.03, turn_share=0.05, range=0.25, bearing=0.04, junk=0.02, reach=9.0, scan_worth=1.0):
    return flat([speed_floor, speed_share, turn_floor, turn_share, range, bearing, junk, reach, scan_worth])


def advance(pose, speed, turn, dt):
    pose, out = flat(pose), np.empty(3)
    c.t_advance(pose.ctypes.data, speed, turn, dt, out.ctypes.data)
    return out


def look(pose, post):
    pose, post, out = flat(pose), flat(post), np.empty(2)
    c.t_look(pose.ctypes.data, post.ctypes.data, out.ctypes.data)
    return out


def surprise(seen, expected, sensors):
    seen, expected = flat(seen), flat(expected)
    return c.t_surprise(seen.ctypes.data, expected.ctypes.data, sensors.ctypes.data)


def comb(weights, offset):
    weights, out = flat(weights), np.empty(len(weights), np.int32)
    c.t_comb(weights.ctypes.data, len(weights), offset, out.ctypes.data)
    return out


def dice(seed, kind, count):
    out = np.empty(count)
    c.t_dice(seed, {"bits": 0, "even": 1, "bell": 2}[kind], count, out.ctypes.data)
    return out


def posts(which):
    out = np.empty(200)
    return out[: 2 * c.yard_posts(which, out.ctypes.data)].reshape(-1, 2).copy()


def scan(pose, which, sensors, seed):
    pose, out = flat(pose), np.empty(200)
    return out[: 2 * c.t_scan(pose.ctypes.data, which, sensors.ctypes.data, seed, out.ctypes.data)].reshape(-1, 2).copy()


def drive(which=ORDINARY, seed=1, size=300, fresh=FROM_READINGS, restart=True, warm=20, away=0.0, steps=200):
    """One row per step: truth, Kalman estimate and doubt, cloud estimate and doubt."""
    out = np.empty((steps, 11))
    c.t_round(which, seed, size, fresh, restart, warm, away, steps, out.ctypes.data)
    return out


class Cloud:
    def __init__(self, size, sensors, seed=1, fresh=FROM_READINGS, half=(16, 23)):
        self.at = c.cloud_new(size, sensors.ctypes.data, half[0], half[1], seed, fresh)

    def __del__(self):
        c.cloud_free(self.at)

    @property
    def rows(self):
        out = np.empty((c.cloud_size(self.at), 4))
        c.cloud_get(self.at, out.ctypes.data)
        return out

    @rows.setter
    def rows(self, values):
        values = flat(values)
        assert values.shape == (c.cloud_size(self.at), 4)
        c.cloud_set(self.at, values.ctypes.data)

    def gather(self, pose, metres, radians):
        pose = flat(pose)
        c.cloud_gather(self.at, pose.ctypes.data, metres, radians)

    def move(self, speed, turn, dt): c.cloud_move(self.at, speed, turn, dt)

    def weigh(self, readings, where):
        readings, where = flat(readings), flat(where)
        c.cloud_weigh(self.at, readings.ctypes.data, len(readings), where.ctypes.data, len(where))

    def renew(self, readings, where):
        readings, where = flat(readings), flat(where)
        c.cloud_renew(self.at, readings.ctypes.data, len(readings), where.ctypes.data, len(where))

    def resize(self, size): c.cloud_resize(self.at, size)

    def worth(self): return c.cloud_worth(self.at)

    def fit(self): return c.cloud_fit(self.at)

    def fresh_share(self): return c.cloud_fresh_share(self.at)

    def belief(self):
        out = np.empty(7)
        c.cloud_belief(self.at, out.ctypes.data)
        return out


class Single:
    def __init__(self, sensors, restart=True, half=(16, 23)):
        self.at = c.single_new(sensors.ctypes.data, half[0], half[1], restart)

    def __del__(self):
        c.single_free(self.at)

    def set(self, pose, spread):
        pose, spread = flat(pose), flat(spread)
        c.single_set(self.at, pose.ctypes.data, spread.ctypes.data)

    def get(self):
        pose, spread = np.empty(3), np.empty((3, 3))
        c.single_get(self.at, pose.ctypes.data, spread.ctypes.data)
        return pose, spread

    def move(self, speed, turn, dt): c.single_move(self.at, speed, turn, dt)

    def weigh(self, readings, where):
        readings, where, matches = flat(readings), flat(where), np.empty(len(readings), np.int32)
        c.single_weigh(self.at, readings.ctypes.data, len(readings), where.ctypes.data, len(where), matches.ctypes.data)
        return matches

    def restarts(self): return c.single_restarts(self.at)
