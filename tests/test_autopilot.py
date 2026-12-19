"""Offline tests of the autopilot's decisions: no game connection."""
from pathlib import Path
from types import SimpleNamespace as NS
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "kerbolsegler"))
import autopilot as ap
from autopilot import State

KERBIN_SMA, KERBIN_MU, KERBIN_R = 13_599_840_256.0, 3.5316e12, 600_000.0
TARGET = ap.TARGET_PERIHELION


class Phases(unittest.TestCase):
    def phase(self, *args, **kw):
        return ap.mission_phase(State(*args, **kw))

    def test_whole_mission_in_order(self):
        # Game stage numbers (KSP closes the gap in the craft's 5-2): pad 4,
        # boosters 3, fairing 2, core 1, orbiter 0. Read on the pad 06.12.2026.
        self.assertEqual(self.phase("Kerbin", "pre_launch", 4, -600_000, 1.0), "launch")
        self.assertEqual(self.phase("Kerbin", "orbiting", 1, 81_000, .01), "eject")
        self.assertEqual(self.phase("Kerbin", "orbiting", 0, 81_000, .01), "eject")
        self.assertEqual(self.phase("Kerbin", "escaping", 0, 80_000, 1.6, leaving=True), "depart")
        self.assertEqual(self.phase("Sun", "orbiting", 0, 5.6e9, .4, perihelion=5.6e9), "trim")
        self.assertEqual(self.phase("Sun", "orbiting", 0, 5.2e9, .4, perihelion=5.3e9), "perihelion")
        self.assertEqual(self.phase("Sun", "orbiting", 0, 5.2e9, .4, perihelion=5.3e9,
                                    before_perihelion=False), "done")

    def test_pad_as_read_in_the_game(self):
        """06.12.2026: the pad reported stage 4; the old rule wanted 6."""
        self.assertEqual(self.phase("Kerbin", "pre_launch", 4, -598_435, .9948), "launch")
        with self.assertRaises(ap.FlightError):
            self.phase("Kerbin", "pre_launch", 6, -598_435, .9948)

    def test_hyperbola_without_next_patch_is_departure(self):
        self.assertEqual(self.phase("Kerbin", "escaping", 0, 92_000, 1.06, leaving=False), "depart")

    def test_mun_flyby_on_the_way_out_is_departure(self):
        self.assertEqual(self.phase("Mun", "escaping", 0, 157_000, 6.6), "depart")

    def test_states_without_automatic_continuation(self):
        for args in (("Kerbin", "flying", 3, -500_000, .9),
                     ("Kerbin", "sub_orbital", 0, 30_000, .2),
                     ("Sun", "orbiting", 1, 5.3e9, .4),
                     ("Moho", "orbiting", 0, 100_000, .2)):
            with self.assertRaises(ap.FlightError, msg=args):
                self.phase(*args)

    def test_goals(self):
        self.assertTrue(ap.should_stop("orbit", "eject"))
        self.assertTrue(ap.should_stop("sun", "perihelion"))
        self.assertFalse(ap.should_stop("sun", "trim"))
        self.assertFalse(ap.should_stop("perihelion", "perihelion"))
        self.assertTrue(ap.should_stop("perihelion", "done"))


class Perihelion(unittest.TestCase):
    def test_ejection_matches_the_concept(self):
        # README: perihelion at Moho's distance needs ~1,710 m/s from 80 km.
        v_inf = ap.transfer_v_inf(KERBIN_SMA, TARGET)
        self.assertAlmostEqual(v_inf, 2351, delta=10)
        dv = ap.o.burn_from_circular(v_inf, KERBIN_MU, KERBIN_R + 80_000)
        self.assertAlmostEqual(dv, 1710, delta=10)

    def test_lower_perihelion_costs_more(self):
        self.assertGreater(ap.transfer_v_inf(KERBIN_SMA, 2e9), ap.transfer_v_inf(KERBIN_SMA, TARGET))

    def test_fix_cost(self):
        self.assertEqual(ap.perihelion_fix_cost(KERBIN_SMA, TARGET), 0)
        # 10 % too high: a few hundred m/s at aphelion; weighted x3 in the search.
        fix = ap.perihelion_fix_cost(KERBIN_SMA, 1.1 * TARGET)
        self.assertTrue(100 < fix < 400, fix)

    def test_band(self):
        self.assertTrue(ap.perihelion_in_band(1.02 * TARGET))
        self.assertFalse(ap.perihelion_in_band(1.05 * TARGET))

    def test_course_cost(self):
        good = ap.Course(perihelion=TARGET, aphelion=KERBIN_SMA)
        off = ap.Course(perihelion=1.1 * TARGET, aphelion=KERBIN_SMA)
        mun = ap.Course(perihelion=TARGET, aphelion=KERBIN_SMA, flyby="Mun")
        self.assertEqual(ap.course_cost(good, 1710), 1710)
        self.assertGreater(ap.course_cost(off, 1650), ap.course_cost(good, 1710))
        self.assertGreater(ap.course_cost(mun, 1710), ap.course_cost(good, 1710) + 50)
        self.assertEqual(ap.course_cost(None, 0), float("inf"))

    def test_hottest_part(self):
        parts = [("probe", 300, 1200, 400, 1200), ("panel", 900, 1200, 1000, 1200),
                 ("tank", 500, 2000, 0, 0)]
        fraction, part = ap.hottest(parts)
        self.assertEqual(part, "panel")
        self.assertAlmostEqual(fraction, 1000 / 1200)


class MoonOnTheWay(unittest.TestCase):
    @staticmethod
    def chain(*names):
        orbit = None
        for name in reversed(names):
            orbit = NS(body=NS(name=name), next_orbit=orbit)
        return orbit

    def test_flybys(self):
        moon = ap.Mission.moon_on_the_way
        self.assertIsNone(moon(self.chain("Kerbin", "Sun")))
        self.assertEqual(moon(self.chain("Kerbin", "Mun", "Kerbin", "Sun")), "Mun")
        self.assertEqual(moon(self.chain("Kerbin", "Sun", "Eve", "Sun")), "Eve")


class Warp(unittest.TestCase):
    def test_long_waits_use_the_highest_rate(self):
        self.assertEqual(ap.warp_factor_for(194 * 21600, .2), 7)
        self.assertEqual(ap.warp_factor_for(194 * 21600, .2, maximum=4), 4)

    def test_close_to_the_target_slows_down(self):
        self.assertEqual(ap.warp_factor_for(3, .2), 0)
        self.assertEqual(ap.warp_factor_for(40, .2), 1)
        self.assertEqual(ap.warp_factor_for(60_000, .2), 6)



class BurnPrecision(unittest.TestCase):
    def test_small_corrections_are_flown_almost_completely(self):
        self.assertLessEqual(ap.burn_tolerance(.8), .05)
        self.assertLess(ap.burn_tolerance(7.2), .2)
        self.assertEqual(ap.burn_tolerance(1100), .5)   # big burns: as before

    def test_direction_swing_at_the_end_is_not_a_fault(self):
        # 06.12.2026: 4.3 m/s correction, alignment 10.4° off near its end.
        self.assertTrue(ap.residual_is_noise(.4, 4.3))
        self.assertFalse(ap.residual_is_noise(3.0, 4.3))
        self.assertFalse(ap.residual_is_noise(200, 1030))   # real problem mid-burn
        self.assertTrue(ap.residual_is_noise(90, 1030))



class Search(unittest.TestCase):
    def test_compass_search_finds_a_shifted_minimum(self):
        target = (12.4, -37.0, 3.2)
        f = lambda x: sum((a - b) ** 2 for a, b in zip(x, target))
        x, score, evals = ap.compass_search(f, (0, 0, 0), (50, 20, 5, 1, .2), max_evals=600)
        self.assertLess(score, .1)
        self.assertLessEqual(evals, 600)

    def test_compass_search_with_per_axis_steps(self):
        f = lambda x: ((x[0] - 1234) / 100) ** 2 + (x[1] - 7.5) ** 2
        x, score, _ = ap.compass_search(f, (1000, 0), [(100, 5), (10, 1), (1, .1)])
        self.assertAlmostEqual(x[0], 1234, delta=1)
        self.assertAlmostEqual(x[1], 7.5, delta=.1)

    def test_compass_search_respects_the_budget(self):
        calls = []
        f = lambda x: calls.append(x) or -x[0]     # never converges
        ap.compass_search(f, (0,), (1,), max_evals=25)
        self.assertEqual(len(calls), 25)


class Ascent(unittest.TestCase):
    def test_staging_rules_of_the_ascent(self):
        self.assertFalse(ap.booster_separation_ready(.05, 12_000, 4000))
        self.assertTrue(ap.booster_separation_ready(.05, 16_000, 4000))
        self.assertFalse(ap.fairing_jettison_ready(45_000, 900))
        self.assertTrue(ap.fairing_jettison_ready(61_000, 10))


class SolarPower(unittest.TestCase):
    def test_flight_1_retracted_panels_are_refused(self):
        """06.12.2026: both OX-4L stayed retracted; EC ran out after perihelion."""
        self.assertEqual(ap.solar_power_problem("Sun", [(False, 0.0, 0.0), (False, 0.0, 0.0)]),
                         "solar panels not extended")

    def test_kerbin_shadow_is_fine_once_extended(self):
        self.assertIsNone(ap.solar_power_problem("Kerbin", [(True, 0.0, 0.0), (True, 0.0, 0.0)]))

    def test_sun_needs_power(self):
        self.assertIsNotNone(ap.solar_power_problem("Sun", [(True, 0.0, 0.0)]))
        self.assertIsNone(ap.solar_power_problem("Sun", [(True, 1.2, 1.0), (True, 0.0, 0.0)]))

    def test_no_panels(self):
        self.assertIsNotNone(ap.solar_power_problem("Kerbin", []))


class FaceSun(unittest.TestCase):
    """Same probe as Dunamilan; Dunamilan flight 1 (07.12.2026): fixed OX-4L panels, nose on the orbit normal."""
    def test_roll_from_the_game(self):
        # roll 0 -> Sun at (0.315, -0.008, 0.949); the game then confirmed -18.4.
        self.assertAlmostEqual(ap.roll_to_face_sun(0, (0.315, -0.008, 0.949)), -18.4, delta=.2)
        # wrong way (roll +18.4) leads back to the same roll
        self.assertAlmostEqual(ap.roll_to_face_sun(18.4, (0.598, -0.008, 0.801)), -18.4, delta=.4)

    def test_already_facing(self):
        self.assertAlmostEqual(ap.roll_to_face_sun(-18.4, (0.0, 0.0, 1.0)), -18.4)

    def test_sun_on_the_shaded_side_turns_half_round(self):
        self.assertAlmostEqual(abs(ap.roll_to_face_sun(0, (0.0, 0.0, -1.0))), 180)

    def test_result_stays_in_range(self):
        for roll in (-170, 0, 170):
            for sun in ((1, 0, 0), (-1, 0, 0), (.7, 0, -.7)):
                self.assertTrue(-180 <= ap.roll_to_face_sun(roll, sun) < 180)


class PanelTiming(unittest.TestCase):
    def test_panels_stay_folded_until_after_the_ejection(self):
        """18.12.2026, flight 2: the dropped core broke an extended panel."""
        self.assertFalse(ap.panels_may_extend("launch"))
        self.assertFalse(ap.panels_may_extend("eject"))
        for phase in ("depart", "trim", "perihelion"):
            self.assertTrue(ap.panels_may_extend(phase))


if __name__ == "__main__":
    unittest.main()
