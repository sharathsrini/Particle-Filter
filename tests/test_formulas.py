"""Every formula against an answer that was worked out some other way."""
import numpy as np
import pytest
from scipy import integrate, stats

from library import (ANYWHERE, FROM_READINGS, MIRRORED, NO_FRESH, ORDINARY, Cloud, Single, advance, c, comb, dice, look, noise,
                     posts, scan, surprise)

RNG = np.random.default_rng(5)


def turned(a):
    return np.angle(np.exp(1j * np.asarray(a)))


# ------------------------------------------------------------------ geometry

@pytest.mark.parametrize("speed,turn", [(3, 0.8), (3, -0.8), (2, 0), (2, 1e-7), (-1, 0.4), (0, 0.9), (3, 40)])
def test_an_arc_solves_the_equations_of_motion(speed, turn):
    start = [1.0, -2.0, 2.9]
    flow = lambda t, s: [speed * np.cos(s[2]), speed * np.sin(s[2]), turn]
    end = integrate.solve_ivp(flow, (0, 0.5), start, rtol=1e-11, atol=1e-12).y[:, -1]
    got = advance(start, speed, turn, 0.5)
    assert got[:2] == pytest.approx(end[:2], abs=1e-8)
    assert turned(got[2] - end[2]) == pytest.approx(0, abs=1e-8)


def test_a_post_is_seen_where_complex_numbers_say():
    for x, y, heading, px, py in RNG.uniform(-9, 9, (200, 5)):
        arrow = complex(px - x, py - y) * np.exp(-1j * heading)
        assert look([x, y, heading], [px, py]) == pytest.approx([abs(arrow), np.angle(arrow)], abs=1e-9)


def test_wrap_keeps_the_direction_and_the_range():
    for a in RNG.uniform(-50, 50, 500):
        assert abs(c.t_wrap(a)) <= np.pi + 1e-12
        assert np.exp(1j * c.t_wrap(a)) == pytest.approx(np.exp(1j * a), abs=1e-9)


def test_slope_of_sinc_matches_an_integral():
    # d/da sin(a)/a is the integral of -u sin(a u) over u from 0 to 1.
    for a in [-2.5, -0.3, -1e-3, 1e-5, 0, 5e-5, 0.02, 1.0, 3.0]:
        assert c.t_sinc_slope(a) == pytest.approx(integrate.quad(lambda u: -u * np.sin(a * u), 0, 1, epsabs=1e-13)[0], abs=1e-9)


# ------------------------------------------------------------------ randomness

def test_dice_match_a_second_implementation():
    a, b, k, count, out = 0x9E3779B9, 0x243F6A88, 77, 1, []
    mask = 0xFFFFFFFF
    for _ in range(216):
        out.append((a + b + count) & mask)
        count += 1
        a, b, k = b ^ (b >> 9), (k * 9) & mask, ((((k << 21) | (k >> 11)) & mask) + out[-1]) & mask
    assert list(dice(77, "bits", 200)) == out[16:]


def test_dice_are_even_and_bell_shaped():
    assert stats.kstest(dice(3, "even", 40000), "uniform").pvalue > 0.001
    bell = dice(4, "bell", 40000)
    assert stats.kstest(bell, "norm").pvalue > 0.001
    assert abs(np.corrcoef(bell[::2], bell[1::2])[0, 1]) < 0.03


# ------------------------------------------------------------------ how likely a reading is

def test_density_is_a_bell_plus_an_even_layer():
    n = noise(range=0.3, bearing=0.1, junk=0.05, reach=9)
    bell = stats.multivariate_normal([5, 0.4], np.diag([0.3**2, 0.1**2]))
    for r, b in RNG.normal([5, 0.4], [0.5, 0.15], (100, 2)):
        square = surprise([r, b], [5, 0.4], n)
        assert c.t_density(square, n.ctypes.data) == pytest.approx(0.95 * bell.pdf([r, b]) + 0.05 / (9 * 2 * np.pi), rel=1e-9)


def test_density_adds_up_to_one():
    n = noise(range=0.3, bearing=0.1, junk=0.05, reach=9)
    r, b = np.linspace(0, 9, 1201), np.linspace(-np.pi, np.pi, 1201)
    grid = np.array([[c.t_density(((x - 4.5) / 0.3) ** 2 + (y / 0.1) ** 2, n.ctypes.data) for y in b[::4]] for x in r[::4]])
    assert integrate.trapezoid(integrate.trapezoid(grid, b[::4], axis=1), r[::4]) == pytest.approx(1, abs=1e-3)


def by_hand(pose, readings, where, sensors):
    """Agreement of one pose with a scan: try every post for every reading."""
    sr, sb, junk, reach = sensors[4:8]
    product = 1.0
    for r, b in readings:
        likely = []
        for post in where:
            arrow = complex(*(post - pose[:2])) * np.exp(-1j * pose[2])
            likely.append(stats.norm.pdf(r, abs(arrow), sr) * stats.norm.pdf(turned(b - np.angle(arrow)), 0, sb))
        layer = junk / (reach * 2 * np.pi)
        product *= ((1 - junk) * max(likely) + layer) / ((1 - junk) / (2 * np.pi * sr * sb) + layer)
    return product


@pytest.mark.parametrize("worth", [1.0, 3.0, 99.0])
def test_weights_match_a_search_over_every_post(worth):
    sensors, where = noise(scan_worth=worth), posts(ORDINARY)
    pose = np.array([8.0, -4.0, 1.5])
    readings = scan(pose, ORDINARY, sensors, 9)
    cloud = Cloud(60, sensors)
    cloud.gather(pose, 0.4, 0.1)
    before = cloud.rows
    before[:, 3] = RNG.dirichlet(np.ones(60))
    cloud.rows = before
    fit = cloud.fit()
    cloud.weigh(readings, where)
    agreed = np.array([by_hand(row[:3], readings, where, sensors) for row in before])
    want = before[:, 3] * agreed ** min(1, worth / len(readings))
    assert cloud.rows[:, 3] == pytest.approx(want / want.sum(), rel=1e-7)
    now = np.sum(before[:, 3] * agreed) ** (1 / len(readings))
    assert cloud.fit() == pytest.approx(0.7 * fit + 0.3 * now, rel=1e-9)


# ------------------------------------------------------------------ resampling

def test_worth_of_a_cloud():
    cloud = Cloud(4, noise())
    for weights, answer in [([0.25] * 4, 4), ([1, 0, 0, 0], 1), ([0.5, 0.5, 0, 0], 2), ([0.4, 0.3, 0.2, 0.1], 1 / 0.3)]:
        cloud.rows = np.column_stack([np.zeros((4, 3)), weights])
        assert cloud.worth() == pytest.approx(answer)


def test_comb_matches_a_search_in_the_running_total():
    for _ in range(50):
        weights, offset = RNG.dirichlet(np.full(37, 0.3)), RNG.uniform()
        teeth = (np.arange(37) + offset) / 37
        assert list(comb(weights, offset)) == list(np.minimum(np.searchsorted(np.cumsum(weights), teeth, side="right"), 36))


def test_comb_copies_each_guess_its_fair_number_of_times():
    weights = RNG.dirichlet(np.full(25, 0.4))
    totals, offsets = np.zeros(25), (np.arange(4000) + 0.5) / 4000
    for offset in offsets:
        copies = np.bincount(comb(weights, offset), minlength=25)
        assert np.all(copies >= np.floor(25 * weights - 1e-9)) and np.all(copies <= np.ceil(25 * weights + 1e-9))
        totals += copies
    assert totals / len(offsets) == pytest.approx(25 * weights, abs=1e-3)


def test_resampling_keeps_the_average_over_many_seeds():
    rows = np.column_stack([RNG.normal(2, 3, 50), RNG.normal(-1, 2, 50), RNG.uniform(-1, 1, 50), RNG.dirichlet(np.full(50, 0.2))])
    want = rows[:, 3] @ rows[:, :3]
    after = []
    for seed in range(4000):
        cloud = Cloud(50, noise(), seed=seed, fresh=NO_FRESH)
        cloud.rows = rows
        cloud.renew(np.empty((0, 2)), posts(ORDINARY))
        assert np.all(cloud.rows[:, 3] == 1 / 50)
        after.append(cloud.rows[:, :3].mean(axis=0))
    error = np.mean(after, axis=0) - want
    assert np.all(np.abs(error) < 4 * np.std(after, axis=0) / np.sqrt(len(after)))


def test_resampling_waits_until_it_is_needed():
    cloud = Cloud(10, noise(), fresh=NO_FRESH)
    rows = cloud.rows
    rows[:, 3] = [0.15] * 5 + [0.05] * 5                     # worth 8 of 10: leave it alone
    cloud.rows = rows
    cloud.renew(np.empty((0, 2)), posts(ORDINARY))
    assert np.array_equal(cloud.rows, rows)
    rows[:, 3] = [0.91] + [0.01] * 9                          # worth 1.2 of 10
    cloud.rows = rows
    cloud.renew(np.empty((0, 2)), posts(ORDINARY))
    assert np.all(cloud.rows[:, 3] == 0.1)


def test_resizing_keeps_the_average():
    after = []
    for seed in range(2000):
        cloud = Cloud(60, noise(), seed=seed)
        rows = np.column_stack([np.arange(60.0), np.zeros((60, 2)), np.arange(60.0) / 1770])
        cloud.rows = rows
        cloud.resize(23)
        assert len(cloud.rows) == 23
        after.append(cloud.rows[:, 0].mean())
    assert np.mean(after) == pytest.approx(rows[:, 0] @ rows[:, 3], abs=4 * np.std(after) / np.sqrt(2000))


# ------------------------------------------------------------------ recovery

def test_the_alarm_follows_its_formula():
    where, sensors = posts(ORDINARY), noise()
    readings = scan([8, -4, 1.5], ORDINARY, sensors, 2)
    lost = Cloud(300, sensors)
    lost.gather([-8, 6, -1.5], 0.2, 0.05)
    assert lost.fresh_share() == 0
    for _ in range(8):
        lost.weigh(readings, where)
        assert lost.fresh_share() == pytest.approx(np.clip(1 - lost.fit() / 0.08, 0, 0.25))
    assert lost.fresh_share() == 0.25


def test_fresh_guesses_explain_two_readings():
    where, sensors = posts(MIRRORED), noise(range=1e-6, bearing=1e-6)
    readings = scan([8, -4, 1.5], MIRRORED, sensors, 2)
    cloud = Cloud(400, sensors)
    cloud.rows = np.tile([-8.0, 6.0, -1.5, 1 / 400], (400, 1))
    for _ in range(5):
        cloud.weigh(readings, where)
    cloud.renew(readings, where)
    fresh = [row for row in cloud.rows if not np.allclose(row[:3], [-8, 6, -1.5])]
    assert 60 < len(fresh) < 140                              # a quarter of 400, give or take
    for x, y, heading, _ in fresh:
        spots = x + 1j * y + readings[:, 0] * np.exp(1j * (readings[:, 1] + heading))
        gaps = np.min(np.abs(spots[:, None] - (where[:, 0] + 1j * where[:, 1])), axis=1)
        assert np.sum(gaps < 1e-3) >= 2


def test_fresh_guesses_from_one_reading_lie_on_a_circle():
    sensors, where = noise(), np.array([[2.0, 3.0]])
    cloud = Cloud(400, sensors)
    cloud.rows = np.tile([-8.0, 6.0, -1.5, 1 / 400], (400, 1))
    for _ in range(5):
        cloud.weigh([[5.0, 0.7]], where)
    cloud.renew([[5.0, 0.7]], where)
    fresh = np.array([row for row in cloud.rows if not np.allclose(row[:3], [-8, 6, -1.5])])
    arrows = (2 + 3j - fresh[:, 0] - 1j * fresh[:, 1]) * np.exp(-1j * fresh[:, 2])
    assert np.abs(arrows) == pytest.approx(5.0) and np.angle(arrows) == pytest.approx(0.7)


def test_scattered_guesses_cover_the_yard_evenly():
    rows = Cloud(20000, noise(), fresh=ANYWHERE).rows
    for column, half in ((0, 16), (1, 23), (2, np.pi)):
        assert stats.kstest(rows[:, column], stats.uniform(-half, 2 * half).cdf).pvalue > 0.001


# ------------------------------------------------------------------ belief of the cloud

def test_cloud_belief_is_the_weighted_mean_and_covariance():
    cloud = Cloud(80, noise())
    rows = np.column_stack([RNG.normal(3, 2, 80), RNG.normal(1, 1, 80), RNG.normal(3.1, 0.2, 80), RNG.dirichlet(np.ones(80))])
    cloud.rows = rows
    x, y, heading, doubt, xx, xy, yy = cloud.belief()
    spread = np.cov(rows[:, :2].T, aweights=rows[:, 3], ddof=0)
    assert [x, y] == pytest.approx(np.average(rows[:, :2], axis=0, weights=rows[:, 3]))
    assert [xx, xy, yy] == pytest.approx([spread[0, 0], spread[0, 1], spread[1, 1]])
    assert doubt == pytest.approx(np.sqrt(np.trace(spread)))
    assert turned(heading - np.angle(np.sum(rows[:, 3] * np.exp(1j * rows[:, 2])))) == pytest.approx(0, abs=1e-12)


def test_moving_the_cloud_spreads_it_like_the_sensors():
    sensors, cloud = noise(speed_floor=0.2, speed_share=0.1, turn_floor=0.05, turn_share=0.2), Cloud(40000, noise())
    cloud = Cloud(40000, sensors)
    cloud.rows = np.tile([0.0, 0.0, 0.0, 1 / 40000], (40000, 1))
    cloud.move(3.0, 0.5, 1.0)
    turn = cloud.rows[:, 2]
    chord = np.hypot(*cloud.rows[:, :2].T)
    speed = chord / np.abs(np.sinc(turn / 2 / np.pi))
    assert stats.kstest((turn - 0.5) / 0.15, "norm").pvalue > 0.001
    assert stats.kstest((speed - 3) / 0.5, "norm").pvalue > 0.001


# ------------------------------------------------------------------ the Kalman filter

SPREAD = np.array([[0.20, 0.05, 0.01], [0.05, 0.10, -0.02], [0.01, -0.02, 0.03]])


def slope(f, at, step=1e-6):
    at = np.asarray(at, float)
    return np.column_stack([(f(at + step * e) - f(at - step * e)) / (2 * step) for e in np.eye(len(at))])


@pytest.mark.parametrize("speed,turn", [(3, 0.6), (3, 0.0), (-1, -0.9), (0, 0.5)])
def test_kalman_move_matches_numerical_slopes(speed, turn):
    sensors, pose, dt = noise(), np.array([2.0, 1.0, 0.7]), 0.4
    one = Single(sensors)
    one.set(pose, SPREAD)
    one.move(speed, turn, dt)
    by_pose = slope(lambda p: advance(p, speed, turn, dt), pose)
    by_motion = slope(lambda m: advance(pose, m[0], m[1], dt), [speed, turn])
    push = np.diag([(0.05 + 0.05 * abs(speed)) ** 2, (0.03 + 0.05 * abs(turn)) ** 2])
    got_pose, got_spread = one.get()
    assert got_pose == pytest.approx(advance(pose, speed, turn, dt))
    assert got_spread == pytest.approx(by_pose @ SPREAD @ by_pose.T + by_motion @ push @ by_motion.T, abs=1e-8)


def test_kalman_correction_matches_the_information_form():
    sensors, pose, post = noise(), np.array([2.0, 1.0, 0.7]), np.array([5.0, 4.0])
    one = Single(sensors)
    one.set(pose, SPREAD)
    seen = look(pose, post) + [0.3, -0.05]
    assert list(one.weigh([seen], [post])) == [0]
    H, R = slope(lambda p: look(p, post), pose), np.diag([0.25**2, 0.04**2])
    after = np.linalg.inv(np.linalg.inv(SPREAD) + H.T @ np.linalg.inv(R) @ H)
    got_pose, got_spread = one.get()
    assert got_spread == pytest.approx(after, abs=1e-7)
    assert got_pose == pytest.approx(pose + after @ H.T @ np.linalg.inv(R) @ [0.3, -0.05], abs=1e-7)


def test_kalman_tones_a_scan_down_like_the_cloud_does():
    pose, where = np.array([8.0, -4.0, 1.5]), posts(ORDINARY)
    readings = np.array([look(pose, p) for p in where if look(pose, p)[0] < 9])
    one = Single(noise())
    one.set(pose, SPREAD / 100)
    one.weigh(readings, where)
    R = np.diag([0.25**2, 0.04**2]) * len(readings)
    information = np.linalg.inv(SPREAD / 100)
    for p in where:
        if look(pose, p)[0] < 9:
            H = slope(lambda q: look(q, p), pose)
            information = information + H.T @ np.linalg.inv(R) @ H
    assert one.get()[1] == pytest.approx(np.linalg.inv(information), rel=1e-5, abs=1e-8)


def test_kalman_matches_the_most_likely_post():
    where, sensors = posts(ORDINARY), noise()
    agreed = 0
    for _ in range(200):
        pose, seen = RNG.uniform([-10, -18, -3], [10, 18, 3]), np.array([RNG.uniform(1, 9), RNG.uniform(-3, 3)])
        one = Single(sensors)
        one.set(pose, SPREAD)
        chosen = one.weigh([seen], where)[0]
        scores, squares = [], []
        for post in where:
            H, e = slope(lambda p: look(p, post), pose), look(pose, post)
            S = H @ SPREAD @ H.T + np.diag([0.25**2, 0.04**2])
            miss = np.array([seen[0] - e[0], turned(seen[1] - e[1])])
            squares.append(miss @ np.linalg.solve(S, miss))
            scores.append(stats.multivariate_normal([0, 0], S).logpdf(miss) if squares[-1] <= stats.chi2.ppf(0.999, 2) else -np.inf)
        assert chosen == (int(np.argmax(scores)) if np.max(scores) > -np.inf else -1)
        agreed += chosen >= 0
    assert 20 < agreed < 200                                  # both outcomes were exercised


def test_kalman_lost_and_restarted():
    where, sensors = posts(ORDINARY), noise()
    nonsense = np.array([[1.0, 0.3], [1.0, 2.0], [1.2, -2.0]])          # no posts this close
    for restart in (True, False):
        one = Single(sensors, restart=restart)
        one.set([8, -4, 1.5], np.eye(3) * 1e-4)
        assert list(one.weigh(nonsense, where)) == [-1, -1, -1]
        assert one.restarts() == int(restart)
        wide = np.diag([32**2 / 12, 46**2 / 12, (2 * np.pi) ** 2 / 12])    # variance of an even spread
        assert one.get()[1] == pytest.approx(wide if restart else np.eye(3) * 1e-4)
