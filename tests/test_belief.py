"""The whole filter against slower, exact ways to compute the same belief, and against its world."""
import numpy as np
import pytest
from scipy import stats

from library import (ANYWHERE, FROM_READINGS, MIRRORED, NO_FRESH, ONE_MIRROR, ORDINARY, Cloud, advance, c, drive, look, noise, posts, scan)

POST = np.array([[4.0, 2.0]])
START, METRES, RADIANS = np.array([0.0, 0.0, 0.3]), 0.5, 0.1


def grid(cells, reach=4.5):
    """Every combination of x, y and heading around the start, with its share of the starting belief."""
    z = np.linspace(-reach, reach, cells)
    x, y, h = np.meshgrid(z, z, z, indexing="ij")
    weight = np.exp(-0.5 * (x**2 + y**2 + h**2)).ravel()
    return np.column_stack([START[0] + METRES * x.ravel(), START[1] + METRES * y.ravel(), START[2] + RADIANS * h.ravel()]), weight


def moved(cells, speed, turn, dt):
    """The exact arc from the textbook, written with sines. No shared code with the library."""
    x, y, h = cells.T
    radius = speed / turn
    return np.column_stack([x + radius * (np.sin(h + turn * dt) - np.sin(h)), y - radius * (np.cos(h + turn * dt) - np.cos(h)), h + turn * dt])


def scored(cells, reading, sr, sb, junk):
    arrow = (POST[0, 0] - cells[:, 0] + 1j * (POST[0, 1] - cells[:, 1])) * np.exp(-1j * cells[:, 2])
    off = np.angle(np.exp(1j * (reading[1] - np.angle(arrow))))
    return (1 - junk) * stats.norm.pdf(reading[0], np.abs(arrow), sr) * stats.norm.pdf(off, 0, sb) + junk / (9 * 2 * np.pi)


def moments(cells, weight):
    weight = weight / weight.sum()
    mean = weight @ cells
    return mean, (cells - mean).T @ ((cells - mean) * weight[:, None])


def agrees(one_cloud, seeds, mean, spread, shape=None):
    """The average over many clouds must hit the exact answer, to within its own sampling error."""
    clouds = [one_cloud(seed) for seed in range(seeds)]
    sd = np.sqrt(np.diag(spread))
    for which, exact, unit in ((0, mean, sd), (1, spread, np.outer(sd, sd)), (2, shape, 1)):
        if exact is None:
            continue
        got = np.array([cloud[which] for cloud in clouds])
        error = got.std(axis=0, ddof=1) / np.sqrt(seeds)
        assert np.all(error < 0.03 * unit)                        # sharp enough to mean something
        assert np.all(np.abs(got.mean(axis=0) - exact) < 4.5 * error + 1e-9)


def test_one_post_little_noise_matches_a_fine_grid():
    sr, sb = 0.1, 0.02
    sensors = noise(0, 0, 0, 0, range=sr, bearing=sb)
    cells, weight = grid(101)                                   # a million cells
    truth, rng, readings = START + [0.3, -0.2, 0.05], np.random.default_rng(1), []
    for _ in range(4):
        truth = advance(truth, 1.5, 0.4, 0.5)
        readings.append(look(truth, POST[0]) + rng.normal(0, [sr, sb]))
        cells = moved(cells, 1.5, 0.4, 0.5)
        weight = weight * scored(cells, readings[-1], sr, sb, 0.02)
    mean, spread = moments(cells, weight)
    # Mean and covariance miss the shape. Waves of three lengths across the belief catch it.
    waves = lambda x, w: w @ np.exp(1j * np.outer((x - mean[0]) / np.sqrt(spread[0, 0]), [1, 2, 3]))
    parts = lambda x, w: np.concatenate([waves(x, w).real, waves(x, w).imag])

    def one_cloud(seed):
        cloud = Cloud(100000, sensors, seed=seed, fresh=NO_FRESH)
        cloud.gather(START, METRES, RADIANS)
        for reading in readings:
            cloud.move(1.5, 0.4, 0.5)
            cloud.weigh([reading], POST)
        rows = cloud.rows
        return *moments(rows[:, :3], rows[:, 3]), parts(rows[:, 0], rows[:, 3])

    agrees(one_cloud, 24, mean, spread, parts(cells[:, 0], weight / weight.sum()))


def test_a_noisy_move_matches_a_fine_grid():
    sensors = noise(speed_floor=0.3, speed_share=0, turn_floor=0.2, turn_share=0, range=0.1, bearing=0.02)
    cells, weight = grid(41, reach=4)
    z = np.linspace(-4, 4, 15)
    zw = np.exp(-0.5 * z**2)
    parts, weights = [], []
    for a, wa in zip(z, zw):                                      # every speed with every turn rate
        for b, wb in zip(z, zw):
            there = moved(cells, 1.5 + 0.3 * a, 0.4 + 0.2 * b, 1.0)
            parts.append(there)
            weights.append(weight * wa * wb * scored(there, [3.0, 0.1], 0.1, 0.02, 0.02))
    mean, spread = moments(np.concatenate(parts), np.concatenate(weights))

    def one_cloud(seed):
        cloud = Cloud(100000, sensors, seed=seed, fresh=NO_FRESH)
        cloud.gather(START, METRES, RADIANS)
        cloud.move(1.5, 0.4, 1.0)
        cloud.weigh([[3.0, 0.1]], POST)
        return moments(cloud.rows[:, :3], cloud.rows[:, 3])

    agrees(one_cloud, 24, mean, spread)


def test_one_post_and_no_idea_gives_a_ring():
    # Any place 5 m from the post fits, if the truck faces the right way. Kalman has no shape for that.
    sensors, results = noise(range=0.2, bearing=0.05, junk=0), []
    for seed in range(24):
        cloud = Cloud(100000, sensors, seed=seed, fresh=NO_FRESH, half=(6.5, 6.5))
        cloud.weigh([[5.0, 0.7]], np.array([[0.0, 0.0]]))
        x, y, heading, w = cloud.rows.T
        away = np.hypot(x, y)
        toward = np.angle(np.exp(1j * (heading + 0.7 - np.arctan2(-y, -x))))        # zero if it faces the right way
        quarters = np.histogram(np.arctan2(y, x), 4, (-np.pi, np.pi), weights=w)[0]
        results.append([w @ away, w @ away**2, w @ toward, w @ toward**2, *quarters])
    r = np.linspace(4, 6, 2001)
    ring = r * np.exp(-0.5 * ((r - 5) / 0.2) ** 2)                # area grows with r, so the mean sits a little outside
    exact = [ring @ r / ring.sum(), ring @ r**2 / ring.sum(), 0, 0.05**2, 0.25, 0.25, 0.25, 0.25]
    error = np.std(results, axis=0, ddof=1) / np.sqrt(len(results))
    assert np.all(error[4:] < 0.02)
    assert np.all(np.abs(np.mean(results, axis=0) - exact) < 4.5 * error)


# ------------------------------------------------------------------ the world

def same_posts(a, b):
    return {tuple(p) for p in np.round(a + 0.0, 9) + 0.0} == {tuple(p) for p in np.round(b + 0.0, 9) + 0.0}


def test_which_yards_look_the_same_after_half_a_turn():
    assert same_posts(posts(MIRRORED), -posts(MIRRORED))
    assert same_posts(posts(MIRRORED), posts(MIRRORED) * [-1, 1])
    assert not same_posts(posts(ORDINARY), -posts(ORDINARY))
    assert same_posts(posts(ONE_MIRROR), posts(ONE_MIRROR) * [-1, 1])
    assert not same_posts(posts(ONE_MIRROR), -posts(ONE_MIRROR))


def test_twin_places_give_the_same_scan():
    exact = noise(range=1e-12, bearing=1e-12)
    key = lambda z: z[np.argsort(z[:, 1])]
    here, there = scan([8, -4, 1.5], MIRRORED, exact, 1), scan([-8, 4, 1.5 - np.pi], MIRRORED, exact, 1)
    assert len(here) >= 3 and key(here) == pytest.approx(key(there), abs=1e-6)
    # A single mirror swaps left and right, so the bearings give it away.
    one, other = scan([8, -4, 1.5], ONE_MIRROR, exact, 1), scan([-8, -4, np.pi - 1.5], ONE_MIRROR, exact, 1)
    assert key(one) != pytest.approx(key(other), abs=0.05)


def test_sensors_are_as_noisy_as_they_say():
    sensors, out = noise(), np.empty((20000, 2))
    c.t_feel(3.0, -0.5, sensors.ctypes.data, 3, 20000, out.ctypes.data)
    assert stats.kstest((out[:, 0] - 3) / 0.2, "norm").pvalue > 0.001
    assert stats.kstest((out[:, 1] + 0.5) / 0.055, "norm").pvalue > 0.001
    pose = [8, -4, 1.5]
    exact = scan(pose, ORDINARY, noise(range=1e-12, bearing=1e-12), 1)
    off = np.concatenate([(scan(pose, ORDINARY, sensors, seed) - exact) / [0.25, 0.04] for seed in range(2000)])
    assert stats.kstest(off[:, 0], "norm").pvalue > 0.001
    assert stats.kstest(off[:, 1], "norm").pvalue > 0.001


def test_the_truck_keeps_to_the_floor():
    for seed in range(60):
        path = drive(seed=seed, size=5, warm=100, away=8, steps=500)
        assert np.abs(path[:, 0]).max() < 12.2 and np.abs(path[:, 1]).max() < 20.2        # clear of the outer racks
        assert np.all((np.abs(path[:, 0]) > 4) | (np.abs(path[:, 1]) > 13))               # and of the one in the middle
        assert np.linalg.norm(np.diff(path[110:, :2], axis=0), axis=1).mean() > 0.2       # and keeps moving


# ------------------------------------------------------------------ the point of it all

def far(run, who):
    return np.hypot(*(run[:, {"kalman": slice(3, 5), "cloud": slice(7, 9)}[who]] - run[:, :2]).T)


def test_both_track_well_when_nothing_goes_wrong():
    for seed in range(10):
        run = drive(seed=seed)
        assert far(run, "kalman").max() < 1 and far(run, "cloud").max() < 1


def test_the_cloud_finds_a_truck_that_was_moved():
    for seed in range(20):
        assert far(drive(seed=seed, away=8), "cloud")[-30:].max() < 1


def test_a_plain_kalman_filter_does_not():
    for seed in range(20):
        run = drive(seed=seed, away=8, restart=False)
        assert far(run, "kalman")[-30:].min() > 1
        assert far(run[:20], "kalman").max() < 1


def test_a_cloud_without_fresh_guesses_does_not_either():
    stuck = sum(far(drive(seed=seed, away=8, fresh=NO_FRESH), "cloud")[-30:].max() > 1 for seed in range(20))
    assert stuck >= 18


def test_the_mirrored_yard_splits_the_cloud_in_two():
    split = 0
    for seed in range(10):
        run = drive(MIRRORED, seed=seed, size=1000, away=8, steps=120)
        middle = np.hypot(*run[-1, 7:9])                         # the average of two twins is near the middle
        split += run[-1, 10] > 4 and middle < np.hypot(*run[-1, :2])
    assert split >= 7
