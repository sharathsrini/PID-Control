"""The C++ controller and car against separate models, and against linear theory."""
import json
import math
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest
from scipy.integrate import solve_ivp

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "examples"))
import limits  # noqa: E402

DT, WHEELBASE, LIMIT, SMOOTH = 0.02, 2.7, 0.61, 0.05


def replay(road="country", p=0.25, i=0.1, d=0.17, speed=8, delay=0, crooked=0, wind=0, start=0.5, seed=1, noise=0.01, steer_speed=0.7):
    args = [road, p, i, d, speed, delay, crooked, wind, start, seed, noise, steer_speed]
    text = subprocess.run([ROOT / "build" / "replay", *map(str, args)], check=True, capture_output=True, text=True).stdout
    return np.array([[float(x) for x in line.split()] for line in text.splitlines()])


def heading_of_road(road, s):
    """How far the road has turned after s metres: the integral of its bend."""
    if road == "country":
        return 0.016 * 22 * (1 - math.cos(s / 22)) + 0.008 * 9.7 * (1 - math.cos(s / 9.7))
    if road == "slalom":
        return 0.045 * 8 * (1 - math.cos(s / 8))
    return 0.0


@pytest.mark.parametrize("road", ["straight", "country", "slalom"])
@pytest.mark.parametrize("trouble", [{}, {"crooked": 0.03, "wind": 0.6}])
def test_car_matches_one_driven_in_plain_x_and_y(road, trouble):
    """Drives the recorded wheel angles through x, y and heading, then measures the distance to the road."""
    rows = replay(road, **trouble)
    crooked, wind = trouble.get("crooked", 0), trouble.get("wind", 0)
    x = np.array([0, 0.5, 0.0])
    for row in rows[:400]:
        wheel, s = row[6], row[3]

        def rate(_, q, wheel=wheel, s=s):
            across = heading_of_road(road, s) + math.pi / 2  # the wind blows square to the road
            return [
                8 * math.cos(q[2]) + wind * math.cos(across), 8 * math.sin(q[2]) + wind * math.sin(across),
                8 * math.tan(wheel + crooked) / WHEELBASE,
            ]

        x = solve_ivp(rate, (0, DT), x, rtol=1e-9, atol=1e-11).y[:, -1]
    # The middle of the road in x and y, by adding up small steps.
    s = np.linspace(0, row[3], 40_001)
    turn = np.array([heading_of_road(road, v) for v in s])
    middle = np.trapezoid(np.cos(turn), s), np.trapezoid(np.sin(turn), s)
    left = -math.sin(turn[-1]), math.cos(turn[-1])
    off = (x[0] - middle[0]) * left[0] + (x[1] - middle[1]) * left[1]
    along = (x[0] - middle[0]) * math.cos(turn[-1]) + (x[1] - middle[1]) * math.sin(turn[-1])
    assert abs(off - row[4]) < 5e-3 and abs(along) < 2e-2
    assert abs(x[2] - turn[-1] - row[5]) < 2e-3


def test_controller_matches_its_definition():
    rows = replay(crooked=0.02, start=0.3)
    total = slope = 0.0
    last = rows[0, 1]
    for target, seen, command, *_, total_there in rows:
        slope = (slope * SMOOTH + (seen - last)) / (SMOOTH + DT)  # the same average, written the other way round
        last = seen
        raw = 0.25 * (target - seen) + total + 0.1 * (target - seen) * DT - 0.17 * slope
        assert command == pytest.approx(max(-LIMIT, min(LIMIT, raw)), abs=1e-9)
        total += 0.1 * (target - seen) * DT
        assert total_there == pytest.approx(total, abs=1e-9)  # the limit is never reached on this drive


def test_sum_waits_while_the_steering_is_at_its_limit():
    rows = replay("straight", p=0.9, i=0.3, d=0.33, start=1.5, noise=0)
    held = np.abs(rows[:, 2]) == LIMIT
    pushing = rows[:, 2] * (rows[:, 0] - rows[:, 1]) > 0
    still = (held & pushing)[1:]
    assert still.sum() > 5
    assert (np.diff(rows[:, 7])[still] == 0).all() and (np.diff(rows[:, 7])[~held[1:]] != 0).any()


def test_a_jump_in_the_target_does_not_kick():
    rows = replay("straight", start=0, noise=0)
    jump = np.flatnonzero(np.diff(rows[:, 0]) > 0)[0]
    assert rows[jump + 1, 2] - rows[jump, 2] == pytest.approx(0.25 * 1.5, abs=0.01)  # P alone, no D


def grows(p, i, d, speed, delay):
    """Linear theory. One step as a matrix acting on [e, h, sum, slope, last, commands on their way]."""
    wait = round(delay / DT)
    n = 5 + wait
    k = speed / WHEELBASE
    share = DT / (SMOOTH + DT)
    command = np.zeros(n)
    command[[0, 2, 3, 4]] = [-p - i * DT - d * share / DT, 1, -d * (1 - share), d * share / DT]
    wheel = command if wait == 0 else np.eye(n)[5]
    A = np.zeros((n, n))
    A[0] = np.eye(n)[0] + speed * DT * np.eye(n)[1] + speed * k * DT**2 / 2 * wheel
    A[1] = np.eye(n)[1] + k * DT * wheel
    A[2] = np.eye(n)[2] - i * DT * np.eye(n)[0]
    A[3] = (1 - share) * np.eye(n)[3] + share / DT * (np.eye(n)[0] - np.eye(n)[4])
    A[4] = np.eye(n)[0]
    for j in range(wait):
        A[5 + j] = np.eye(n)[6 + j] if j < wait - 1 else command
    return max(abs(np.linalg.eigvals(A))) > 1 + 1e-9


@pytest.mark.parametrize("p,i,d,speed", [(0.25, 0, 0.17, 8), (0.25, 0.1, 0.17, 8), (0.08, 0.02, 0.1, 8), (0.25, 0.1, 0.17, 4), (0.08, 0.02, 0.1, 16)])
def test_small_wobbles_die_out_exactly_when_theory_says(p, i, d, speed):
    waits = np.arange(0, 1.2, DT)
    edge = next(t for t in waits if grows(p, i, d, speed, t))
    assert edge > 0.1
    for delay, growing in ((edge - 2 * DT, False), (edge + 2 * DT, True)):
        e = np.abs(replay("straight", p, i, d, speed, round(delay, 2), start=1e-5, noise=0, steer_speed=1e3)[:400, 4])
        assert (e[300:].max() > e[100:200].max()) == growing, (edge, delay)


def test_readme_shows_exactly_what_the_script_prints():
    saved = json.loads(limits.SAVED.read_text())
    assert limits.block(limits.README.read_text(encoding="utf-8")) == limits.render(saved)
    assert {len(runs) for group in ("terms", "roads", "speeds", "windup") for runs in saved[group].values()} == {200}
