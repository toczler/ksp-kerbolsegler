"""Offline tests: they never connect to the game."""
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "kerbolsegler"))
import orbits as o

MU = o.SUN_MU


def close(a, b, rel=1e-6):
    return o.norm(o.sub(a, b)) <= rel * max(o.norm(a), o.norm(b))


class Kepler(unittest.TestCase):
    def test_circular_orbit_speed_and_radius(self):
        el = o.Elements(1e10, 0.0, 0.0, 0.0, 0.0, 0.0)
        r, v = o.state_at(el, MU, 12345.0)
        self.assertAlmostEqual(o.norm(r), 1e10, delta=1e-3)
        self.assertAlmostEqual(o.norm(v), math.sqrt(MU / 1e10), delta=1e-6)

    def test_one_period_returns_to_start(self):
        el = o.STOCK["Duna"].orbit
        r0, v0 = o.state_at(el, MU, 0.0)
        r1, v1 = o.state_at(el, MU, o.period(el, MU))
        self.assertTrue(close(r0, r1, 1e-9) and close(v0, v1, 1e-9))

    def test_energy_is_conserved(self):
        el = o.Elements(2e10, 0.3, 0.2, 1.0, 0.5, 0.1)
        def energy(t):
            r, v = o.state_at(el, MU, t)
            return o.dot(v, v) / 2 - MU / o.norm(r)
        for t in (0, 1e6, 7e6, 3e7):
            self.assertAlmostEqual(energy(t) / energy(0), 1.0, places=10)

    def test_kerbin_orbital_period_is_one_kerbin_year(self):
        # Sidereal year 9,203,545 s vs. 426 calendar days of 6 h.
        self.assertAlmostEqual(o.period(o.STOCK["Kerbin"].orbit, MU), 9_203_545, delta=5)


class Lambert(unittest.TestCase):
    def check(self, el, t1, t2):
        r1, v1 = o.state_at(el, MU, t1)
        r2, v2 = o.state_at(el, MU, t2)
        sol = o.lambert(r1, r2, t2 - t1, MU)
        self.assertIsNotNone(sol)
        self.assertTrue(close(sol[0], v1, 1e-6), (sol[0], v1))
        self.assertTrue(close(sol[1], v2, 1e-6), (sol[1], v2))

    def test_recovers_a_known_ellipse_short_way(self):
        el = o.Elements(1.7e10, 0.2, 0.0, 0.0, 0.3, 0.0)
        self.check(el, 0.0, 0.3 * o.period(el, MU))

    def test_recovers_a_known_ellipse_long_way(self):
        el = o.Elements(1.7e10, 0.2, 0.0, 0.0, 0.3, 0.0)
        self.check(el, 0.0, 0.7 * o.period(el, MU))

    def test_recovers_a_slightly_inclined_orbit(self):
        el = o.Elements(1.6e10, 0.1, math.radians(0.5), 2.0, 1.0, 0.4)
        self.check(el, 1e6, 1e6 + 0.42 * o.period(el, MU))

    def test_degenerate_and_impossible_cases(self):
        r = (1e10, 0.0, 0.0)
        self.assertIsNone(o.lambert(r, (2e10, 0.0, 0.0), 1e7, MU))   # 0°
        self.assertIsNone(o.lambert(r, (0.0, 1e10, 0.0), -5, MU))    # negative time

    def test_near_hohmann_matches_hohmann_dv(self):
        r1, r2 = 1.36e10, 2.07e10
        t_h, _ = o.hohmann(r1, r2, MU)
        ang = math.radians(179.0)
        sol = o.lambert((r1, 0, 0), (r2 * math.cos(ang), r2 * math.sin(ang), 0), t_h * 0.995, MU)
        hohmann_v1 = math.sqrt(MU / r1) * math.sqrt(2 * r2 / (r1 + r2))
        self.assertAlmostEqual(o.norm(sol[0]) / hohmann_v1, 1.0, delta=0.01)


class Burns(unittest.TestCase):
    def test_zero_excess_speed_is_escape_minus_orbit(self):
        mu, r = 3.5316e12, 680_000.0
        self.assertAlmostEqual(o.burn_from_circular(0, mu, r),
                               math.sqrt(2 * mu / r) - math.sqrt(mu / r))

    def test_ellipse_capture_is_cheaper_than_circular(self):
        duna = o.STOCK["Duna"]
        rp = duna.radius + 60_000
        self.assertLess(o.capture_to_ellipse(800, duna.mu, rp, duna.soi / 2),
                        o.burn_from_circular(800, duna.mu, rp))

    def test_calendar(self):
        self.assertEqual(o.calendar(0), "Year 1, Day 1 00:00")
        self.assertEqual(o.calendar(o.KERBIN_YEAR + 2 * o.KERBIN_DAY + 3600 * 5 + 60 * 7),
                         "Year 2, Day 3 05:07")

    def test_parse_date_is_the_inverse_of_calendar(self):
        for ut in (0, 4_985_220, o.KERBIN_YEAR + 5 * o.KERBIN_DAY + 3 * 3600 + 7 * 60):
            self.assertEqual(o.parse_date(o.calendar(ut)), ut)
        self.assertEqual(o.parse_date("y1 d231 04:47"), o.parse_date("Year 1, Day 231 04:47"))
        self.assertEqual(o.parse_date("1/231"), 230 * o.KERBIN_DAY)
        self.assertEqual(o.parse_date("12345.5"), 12345.5)
        for bad in ("Day 231", "Year 1, Day 500", "y1 d10 07:00", "tomorrow"):
            with self.assertRaises(ValueError, msg=bad):
                o.parse_date(bad)


if __name__ == "__main__":
    unittest.main()
