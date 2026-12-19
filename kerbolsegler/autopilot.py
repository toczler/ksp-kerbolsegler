#!/usr/bin/env python3
"""Kerbolsegler autopilot: an unmanned solar orbiter (kRPC 0.6).

No planet to reach and no transfer window: the probe leaves Kerbin against its
orbital motion and falls towards Kerbol on an ellipse with the perihelion at
Moho's distance (5.3 Gm), like a real solar orbiter. Launch, ascent and burns
are the Dunabussard autopilot (github.com/toczler/ksp-dunabussard).

Default invocation is read-only: it prints the vessel state and the detected
phase. With --execute it flies:

  launch     launch to an 80 km Kerbin orbit (no window to wait for)
  eject      drop the core stage, search and fly the retrograde ejection
  depart     coast out of Kerbin's sphere of influence
  trim       near aphelion: correct the perihelion into its band (+-3 %)
  perihelion coast to the perihelion, log part temperatures, run the science
  done       past the perihelion

Every phase is detected from the real game state, so the autopilot can be
stopped and started again at any point. Checkpoints (KSP saves) are written
before and after each risky step. --goal stops earlier: orbit, eject, sun.
"""
from __future__ import annotations

import argparse
from contextlib import contextmanager
from dataclasses import dataclass
from datetime import datetime, timezone
import importlib.metadata
import json
import math
import os
from pathlib import Path
import signal
import socket
import time

if __package__ in (None, ""):
    import sys
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import orbits as o
else:
    from . import orbits as o

ROOT = Path(__file__).resolve().parent
VESSEL = "Kerbolsegler"
PART_COUNT = 31            # on the pad, with the two launch clamps
ENGINE_COUNT = 8            # Skipper, 2 Thumpers, 4 Sepratrons, Terrier
G0 = 9.80665

PARKING_PERIAPSIS = 80_000.0
SUN_MU = 1.1723328e18       # stock value, for the offline cost estimate
TARGET_PERIHELION = 5_263_138_304.0   # Moho's semi-major axis, from Kerbol's centre
PERIHELION_TOLERANCE = .03
LATE_FIX_FACTOR = 3.0       # a miss fixed later costs more than the same fix now
TRANSFER_STAGE_DV = 3900.0  # usable delta-v of the probe on its stage (4,284 ideal)
BURN_LEAD = 180.0           # real alignment time before ignition (small reaction wheel)
MOON_PENALTY = 100.0       # m/s added to a course through a moon's sphere of influence
HOT = .8                    # warn when a part reaches 80 % of its maximum temperature

# Order of the phases. A goal stops the autopilot when this phase is reached.
PHASES = ("launch", "eject", "depart", "trim", "perihelion", "done")
GOAL_STOP = {"orbit": "eject", "eject": "depart", "sun": "perihelion", "perihelion": "done"}

class FlightError(RuntimeError):
    pass


# --- pure functions (tested offline) -----------------------------------------

def warp_factor_for(remaining, cycle_seconds, maximum=7):
    """Leave at least five real seconds for RPC latency and rate transitions."""
    budget = max(5.0, 8.0 * cycle_seconds)
    for factor, rate in ((7, 100000), (6, 10000), (5, 1000), (4, 100),
                         (3, 50), (2, 10), (1, 5)):
        if factor <= maximum and remaining > rate * budget:
            return factor
    return 0


@dataclass(frozen=True)
class State:
    body: str
    situation: str
    stage: int
    periapsis: float
    eccentricity: float
    leaving: bool = False      # the trajectory leaves the current body's SOI into the Sun's
    perihelion: float = 0.0    # around the Sun: periapsis radius from Kerbol's centre
    before_perihelion: bool = True   # around the Sun: the perihelion is still ahead


def mission_phase(s: State) -> str:
    """Infer the phase from the actual vessel, never from a progress file.

    Stage numbers keep the legs apart: 4 = on the pad, 1-3 = ascent/parking
    orbit with the core attached, 0 = the orbiter on its transfer stage.
    06.12.2026 (first time on the pad): the craft file uses stages 5-2, but
    KSP closes the gap (no stage 1/0 like Dunabussard's lander and chute):
    in the game they are 3-0 and the pad reports 4. All numbers here are the
    game's; tests/test_craft.py ties them to the craft file (CRAFT_TO_GAME).
    """
    flying = s.situation not in ("landed", "splashed", "pre_launch")
    if s.body == "Kerbin":
        if s.situation == "pre_launch" and s.stage == 4:
            return "launch"
        if flying and s.stage in (0, 1, 2):
            # 06.12.2026 (flight 3): right after the PostBurn save kRPC briefly
            # had no next patch; a hyperbolic orbit around Kerbin leaves anyway.
            if s.leaving or s.eccentricity >= 1:
                return "depart"
            if s.periapsis > 70_000 and s.eccentricity < 1:
                return "eject"
    if s.body in ("Mun", "Minmus") and s.stage == 0 and s.situation == "escaping":
        return "depart"      # an unplanned flyby on the way out (flight 3)
    if s.body == "Sun" and s.stage == 0:
        if not perihelion_in_band(s.perihelion):
            return "trim"
        return "perihelion" if s.before_perihelion else "done"
    raise FlightError(f"No automatic continuation from {s}. "
                      "Check the vessel or load a checkpoint.")


def perihelion_in_band(perihelion, target=TARGET_PERIHELION, tolerance=PERIHELION_TOLERANCE):
    return abs(perihelion - target) <= tolerance * target


def transfer_v_inf(start_radius, perihelion, mu=SUN_MU):
    """Speed to shed against Kerbin's (circular) motion: the ellipse from
    start_radius (its aphelion) down to the perihelion."""
    aphelion_speed = math.sqrt(mu * 2 * perihelion / (start_radius * (start_radius + perihelion)))
    return math.sqrt(mu / start_radius) - aphelion_speed


def perihelion_fix_cost(aphelion, perihelion, target=TARGET_PERIHELION, mu=SUN_MU):
    """Delta-v at the aphelion that moves the perihelion to the target."""
    def speed(rp):
        rp = max(1.0, min(rp, aphelion))
        return math.sqrt(mu * 2 * rp / (aphelion * (aphelion + rp)))
    return abs(speed(target) - speed(perihelion))


def hottest(parts):
    """(fraction of the maximum, part title) of the hottest part; parts are
    (title, temperature, max_temperature, skin, max_skin) tuples."""
    best = (0.0, None)
    for title, temp, max_temp, skin, max_skin in parts:
        for value, limit in ((temp, max_temp), (skin, max_skin)):
            if limit and limit > 0 and value / limit > best[0]:
                best = (value / limit, title)
    return best


def should_stop(goal, phase):
    return PHASES.index(phase) >= PHASES.index(GOAL_STOP[goal])


def booster_separation_ready(solid_fuel, altitude, dynamic_pressure):
    # Munfalke 1: avoid the dense-air, high-load separation that destroyed the carrier.
    return solid_fuel < .1 and altitude >= 15000 and dynamic_pressure <= 8000


def fairing_jettison_ready(altitude, dynamic_pressure):
    return altitude >= 60_000 and dynamic_pressure < 50


def liquid_propellant_mass(liquid_fuel, oxidizer):
    return max(0.0, min(liquid_fuel / .9, oxidizer / 1.1) * 10.0)


def rocket_delta_v(mass, propellant, isp=345):
    if not (0 < propellant < mass) or isp <= 0:
        return 0.0
    return isp * G0 * math.log(mass / (mass - propellant))


def burn_duration(mass, thrust, isp, delta_v):
    if min(mass, thrust, isp) <= 0 or delta_v < 0:
        raise FlightError("Invalid engine data for the burn duration.")
    ve = isp * G0
    return mass * ve / thrust * (1 - math.exp(-delta_v / ve))


def burn_tolerance(delta_v):
    """Remaining delta-v at which a burn counts as done: 2 %, 0.05-0.5 m/s."""
    return min(.5, max(.05, .02 * delta_v))


def residual_is_noise(remaining, delta_v):
    """The rest of a burn whose direction no longer means much: < 10 %, >= 1 m/s."""
    return remaining < max(1.0, .1 * delta_v)


def solar_power_problem(body, panels):
    """None if the solar panels can charge, else the reason.

    panels: (deployed, energy_flow, sun_exposure) per panel.
    06.12.2026, flight 1: the panels were never extended; the batteries
    (1,015 EC) lasted the 128-day cruise and died right after the perihelion.
    In Kerbin orbit the planet may shade the panels, so only extension counts
    there; around the Sun they must also deliver power.
    """
    if not panels:
        return "no solar panels on the vessel"
    if not all(deployed for deployed, _, _ in panels):
        return "solar panels not extended"
    if body == "Sun" and sum(flow for _, flow, _ in panels) <= 0:
        return "solar panels deliver no power in sunlight"
    return None



def panels_may_extend(phase):
    """18.12.2026, flight 2: the panels came out in the parking orbit, the core
    stage was dropped 2 s later, drifted into the probe 12 s after that and
    broke one OX-4L (they cannot be retracted). Extend them only after the
    ejection burn; the battery (1,015 EC) easily lasts until then."""
    return phase not in ("launch", "eject")


def roll_to_face_sun(roll, sun_in_vessel):
    """Roll (degrees) that turns the panel faces (+z of the vessel frame) to the Sun.

    sun_in_vessel: direction to the Sun in the vessel's reference frame while
    the autopilot holds `roll` with the nose perpendicular to the Sun.
    Same probe as Dunamilan (ported 18.12.2026). 07.12.2026, Dunamilan flight 1: the OX-4L panels do not track; with the Sun
    along the rocket they gave 0 EC/s. Measured with the nose on the orbit
    normal: roll 0 -> Sun (0.315, -0.008, 0.949), 2 x 1.73 EC/s; roll -18.4 ->
    (0.016, -0.008, 1.0), 2 x 1.82 EC/s; with the Sun on -z one panel is shaded.
    """
    x, _, z = sun_in_vessel
    new = roll - math.degrees(math.atan2(x, z))
    return (new + 180) % 360 - 180

def check_burn_time(now, planned_start):
    if now > planned_start + 2:
        raise FlightError(f"Maneuver missed by {now - planned_start:.1f} game seconds; "
                          "no thrust on a stale maneuver plan. Check the orbit.")


@dataclass(frozen=True)
class Course:
    """Predicted solar orbit after leaving Kerbin (radii from Kerbol's centre).
    flyby: a body whose sphere of influence the trajectory enters on the way, or None."""
    perihelion: float
    aphelion: float
    flyby: str | None = None


def course_cost(course, delta_v, target=TARGET_PERIHELION, mu=SUN_MU):
    """Delta-v in m/s that this course costs from now on: the burn itself plus
    the later perihelion fix (weighted x3, LATE_FIX_FACTOR, as in Dunabussard:
    at x1 a fix now and one later look equally good and the search never moves).
    A moon flyby on the way out bends the trajectory unpredictably (Dunabussard
    flight 3) and costs MOON_PENALTY."""
    if course is None or not all(math.isfinite(x) for x in (course.perihelion, course.aphelion)):
        return math.inf
    fix = LATE_FIX_FACTOR * perihelion_fix_cost(course.aphelion, course.perihelion, target, mu)
    if course.flyby:
        fix += MOON_PENALTY
    return abs(delta_v) + fix


def compass_search(evaluate, start, steps, max_evals=500):
    """Derivative-free minimisation: try +-step on every axis, shrink when stuck.

    `steps` is a list of step sizes, each a number (all axes) or a tuple per axis.
    Returns (best point, best score, evaluations)."""
    best_x = tuple(float(x) for x in start)
    best = evaluate(best_x)
    evals = 1
    for step in steps:
        sizes = step if isinstance(step, (tuple, list)) else (step,) * len(best_x)
        improved = True
        while improved and evals < max_evals:
            improved = False
            for axis, size in enumerate(sizes):
                for sign in (1, -1):
                    if evals >= max_evals:
                        break
                    x = list(best_x)
                    x[axis] += sign * size
                    x = tuple(x)
                    score = evaluate(x)
                    evals += 1
                    if score < best:
                        best, best_x, improved = score, x, True
                        break
    return best_x, best, evals


@contextmanager
def flight_lock(path: Path):
    """Protect against two instances of THIS script; other autopilots must be off."""
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("a+") as file:
        if os.name == "nt":
            import msvcrt
            file.seek(0)
            try:
                msvcrt.locking(file.fileno(), msvcrt.LK_NBLCK, 1)
            except OSError as exc:
                raise FlightError("Another Kerbolsegler autopilot is already running.") from exc
            try:
                yield
            finally:
                file.seek(0)
                msvcrt.locking(file.fileno(), msvcrt.LK_UNLCK, 1)
            return
        import fcntl
        try:
            fcntl.flock(file, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise FlightError("Another Kerbolsegler autopilot is already running.") from exc
        try:
            yield
        finally:
            fcntl.flock(file, fcntl.LOCK_UN)


# --- the mission -----------------------------------------------------------------

class Mission:
    def __init__(self, conn, log_path: Path | None = None):
        self.conn = conn
        self.sc = conn.space_center
        self.v = self.sc.active_vessel
        self.log_path = log_path
        self.last_report = 0.0
        self.last_stage = -math.inf
        self.session = datetime.now().strftime("%Y%m%d-%H%M%S")
        self.checkpoint_number = 0
        if self.v.name != VESSEL:
            raise FlightError(f"Expected {VESSEL!r}, active vessel is {self.v.name!r}.")

    # -- logging ---------------------------------------------------------------
    def emit(self, event, **fields):
        row = {"time": datetime.now(timezone.utc).isoformat(), "event": event, **fields}
        print(json.dumps(row, ensure_ascii=False), flush=True)
        if self.log_path:
            with self.log_path.open("a", encoding="utf-8") as file:
                file.write(json.dumps(row, ensure_ascii=False) + "\n")

    def snapshot(self):
        v = self.v
        f = v.flight(v.orbit.body.reference_frame)
        return dict(body=v.orbit.body.name, situation=v.situation.name,
                    stage=v.control.current_stage, ut=self.sc.ut, date=o.calendar(self.sc.ut),
                    altitude=f.mean_altitude, altitude_agl=f.surface_altitude,
                    speed=f.speed, vertical_speed=f.vertical_speed,
                    apoapsis=v.orbit.apoapsis_altitude, periapsis=v.orbit.periapsis_altitude,
                    mass=v.mass, electricity=v.resources.amount("ElectricCharge"),
                    reserve_dv=self.reserve(), throttle=v.control.throttle)

    def report(self, force=False):
        if force or time.monotonic() - self.last_report >= 5:
            self.emit("telemetry", **self.snapshot())
            self.last_report = time.monotonic()

    def save(self, label):
        self.checkpoint_number += 1
        name = f"Kerbolsegler-auto-{self.session}-{self.checkpoint_number:02d}-{label}"
        self.sc.save(name)
        self.emit("checkpoint", name=name, **self.snapshot())

    # -- state -----------------------------------------------------------------
    @staticmethod
    def patch(orbit, body_name, limit=6):
        """First orbit patch around this body on the predicted trajectory."""
        for _ in range(limit):
            if orbit is None:
                return None
            if orbit.body.name == body_name:
                return orbit
            orbit = orbit.next_orbit
        return None

    def state(self):
        orbit = self.v.orbit
        leaving = False
        if orbit.body.name == "Kerbin":
            following = orbit.next_orbit
            leaving = following is not None and following.body.name == "Sun"
        perihelion, ahead = 0.0, True
        if orbit.body.name == "Sun":
            perihelion = orbit.periapsis
            ahead = orbit.time_to_periapsis < .6 * orbit.period
        return State(orbit.body.name, self.v.situation.name, self.v.control.current_stage,
                     orbit.periapsis_altitude, orbit.eccentricity, leaving,
                     perihelion, ahead)

    def guard(self, deadline=None, require_power=True):
        """06.12.2026: called everywhere but missing (copied from Dunabussard)."""
        if self.sc.active_vessel != self.v:
            raise FlightError("Active vessel changed; autopilot stopped.")
        if deadline is not None and time.monotonic() > deadline:
            raise FlightError("Flight phase time limit exceeded.")
        if require_power and self.v.resources.amount("ElectricCharge") < 3:
            raise FlightError("Electric charge below 3 units.")

    # -- staging and propellant ------------------------------------------------
    def _activate_stage(self, expected):
        """One command, then acknowledge the new stage. No policy on which stage."""
        self.guard()
        if self.v.control.current_stage != expected:
            raise FlightError(f"Staging refused: expected {expected}, "
                              f"current {self.v.control.current_stage}.")
        if time.monotonic() - self.last_stage < 2:
            raise FlightError("Staging events too close together.")
        self.v.control.activate_next_stage()
        self.last_stage = time.monotonic()
        deadline = time.monotonic() + 6
        while self.v.control.current_stage == expected:
            self.guard(deadline)
            time.sleep(.1)
        time.sleep(1)
        if self.v.control.current_stage != expected - 1:
            raise FlightError("Unexpected extra staging; check autostage.")
        self.emit("stage", old=expected, new=expected - 1)

    def stage(self, expected):
        """Launcher staging only; the orbiter never drops its transfer stage."""
        if expected <= 0:
            raise FlightError(f"Staging {expected} refused here.")
        self._activate_stage(expected)

    def can_stage(self):
        return time.monotonic() - self.last_stage > 2.5

    def stage_resource(self, decouple_stage, resource):
        return sum(p.resources.amount(resource) for p in self.v.parts.all
                   if p.decouple_stage == decouple_stage)

    def reserve(self):
        """Delta-v left in the stage that is burning now."""
        stage = self.v.control.current_stage
        group = {2: 0, 1: 0, 0: -1}.get(stage)     # the orbiter keeps its transfer stage
        if group is None:
            return 0.0
        prop = liquid_propellant_mass(self.stage_resource(group, "LiquidFuel"),
                                      self.stage_resource(group, "Oxidizer"))
        return rocket_delta_v(self.v.mass, prop, 320 if group == 2 else 345)

    # -- attitude and time warp --------------------------------------------------
    def align(self, reference_frame, direction, timeout=150, roll=math.nan):
        a = self.v.auto_pilot
        self.v.control.sas = False
        a.reference_frame = reference_frame
        a.target_direction = direction
        a.target_roll = roll          # nan = roll free (always set: kRPC keeps it)
        a.engaged = True  # kRPC 0.6: not the old engage() method
        deadline = time.monotonic() + timeout
        while a.error > 3:
            self.guard(deadline)
            time.sleep(.1)

    def stop_warp(self, timeout=15):
        """A requested factor of zero is not an acknowledgement of actual 1x."""
        self.v.control.throttle = 0
        self.sc.rails_warp_factor = 0
        if self.sc.physics_warp_factor != 0:
            self.sc.physics_warp_factor = 0
        deadline = time.monotonic() + timeout
        stable_since = None
        while True:
            now = time.monotonic()
            rate = self.sc.warp_rate
            if math.isfinite(rate) and abs(rate - 1) < .01:
                if stable_since is None:
                    stable_since = now
                if now - stable_since >= .3:
                    return
            else:
                stable_since = None
            if now > deadline:
                raise FlightError("Time warp did not confirm 1x; maneuver not started.")
            time.sleep(.05)

    def warp(self, target_ut, expected_body, timeout=900, stop_altitude=None):
        """Rails warp until target_ut, a change of sphere of influence, or (when
        stop_altitude is given) a descent below that altitude."""
        v = self.v
        v.control.throttle = 0
        v.auto_pilot.engaged = False
        self.stop_warp()
        deadline = time.monotonic() + timeout
        cycle = .2
        next_report = time.monotonic()
        self.emit("warp_start", target_ut=target_ut, ut=self.sc.ut,
                  expected_body=expected_body, until=o.calendar(target_ut))
        try:
            while True:
                tick = time.monotonic()
                self.guard(deadline)
                body = v.orbit.body
                if body.name != expected_body:
                    break
                ut = self.sc.ut
                remaining = target_ut - ut
                on_ground = v.situation.name in ("landed", "splashed", "pre_launch")
                if not on_ground:
                    f = v.flight(body.reference_frame)
                    altitude = f.mean_altitude
                    if body.has_atmosphere and altitude < body.atmosphere_depth + 1000:
                        raise FlightError("No rails warp inside the atmosphere.")
                    if stop_altitude is not None:
                        if altitude < stop_altitude:
                            break
                        sinking = -f.vertical_speed
                        if sinking > 1:
                            remaining = min(remaining, (altitude - stop_altitude) / sinking)
                if remaining <= .5:
                    break
                factor = warp_factor_for(remaining, cycle, self.sc.maximum_rails_warp_factor)
                if self.sc.rails_warp_factor != factor:
                    self.sc.rails_warp_factor = factor
                if tick >= next_report:
                    self.emit("warp_progress", ut=ut, remaining=remaining, factor=factor,
                              actual_rate=self.sc.warp_rate, cycle_seconds=cycle)
                    next_report = tick + 5
                time.sleep(.05)
                cycle = max(cycle, time.monotonic() - tick)
        finally:
            self.stop_warp()
            ut = self.sc.ut
            self.emit("warp_end", target_ut=target_ut, ut=ut, date=o.calendar(ut),
                      overshoot=max(0.0, ut - target_ut), body=v.orbit.body.name)

    # -- maneuvers -----------------------------------------------------------------
    def burn(self, node, target_reached=None, guard_periapsis=True):
        """Run _burn; on any error remove the node, so a restart does not find it.
        06.12.2026 (flight 2): an alignment timeout before ignition left the
        capture node behind; it had to be removed by hand."""
        try:
            return self._burn(node, target_reached, guard_periapsis)
        except BaseException:
            self.v.control.throttle = 0
            try:
                node.remove()
            except Exception:
                pass
            raise

    def _burn(self, node, target_reached, guard_periapsis):
        """Execute a maneuver node with the active engine. Returns False when the
        burn had to be cut short because the periapsis dropped towards the air."""
        v = self.v
        v.control.throttle = 0
        dv = node.delta_v
        available = self.reserve()
        if dv + 5 > available:
            raise FlightError(f"Maneuver {dv:.1f} m/s exceeds the stage reserve "
                              f"({available:.0f} m/s).")
        duration = burn_duration(v.mass, v.available_thrust, v.specific_impulse, dv)
        start = node.ut - duration / 2
        if start < self.sc.ut + 20:
            raise FlightError("Maneuver time too close or past; replan.")
        self.emit("burn_start", delta_v=dv, duration=duration, at=o.calendar(start))
        if start - BURN_LEAD > self.sc.ut + 1:
            self.warp(start - BURN_LEAD, v.orbit.body.name)
        self.align(node.reference_frame, (0, 1, 0))
        # Aligned early (the reaction wheel is small); the rest of the wait in
        # warp, which freezes the attitude, then a quick check. Saves ~2.5 real
        # minutes per burn.
        if start - self.sc.ut > 45:
            self.warp(start - 30, v.orbit.body.name)
            self.align(node.reference_frame, (0, 1, 0), timeout=25)
        now = self.sc.ut
        check_burn_time(now, start)
        deadline = time.monotonic() + duration * 3 + BURN_LEAD + 60
        while self.sc.ut < start:
            self.guard(deadline)
            time.sleep(.1)
        self.stop_warp()
        check_burn_time(self.sc.ut, start)
        self.emit("ignition", ut=self.sc.ut, alignment_error=v.auto_pilot.error)
        body = v.orbit.body
        safe_periapsis = None
        if guard_periapsis and body.has_atmosphere:
            safe_periapsis = body.atmosphere_depth + 5000
            if v.orbit.periapsis_altitude < safe_periapsis:
                safe_periapsis = None
        minimum = node.remaining_delta_v
        # 06.12.2026: a fixed 0.5 m/s stop left most of a 0.8 m/s correction
        # unburned (planned Duna pass 48 km, flown 480 km). Scale with the burn.
        tolerance = burn_tolerance(dv)
        cut_short = False
        try:
            while node.remaining_delta_v > tolerance:
                self.guard(deadline)
                remaining = node.remaining_delta_v
                if target_reached is not None and target_reached():
                    self.emit("burn_target_reached", remaining_delta_v=remaining,
                              periapsis=v.orbit.periapsis_altitude)
                    break
                if remaining > minimum + 3 and minimum < 10:
                    raise FlightError("Remaining delta-v rising again; thrust stopped, check the orbit.")
                minimum = min(minimum, remaining)
                if v.available_thrust < 1 or not any(e.active and e.has_fuel for e in v.parts.engines):
                    raise FlightError("Engine out of fuel; no automatic staging.")
                error = v.auto_pilot.error
                if not math.isfinite(error) or error > 10:
                    v.control.throttle = 0
                    if residual_is_noise(remaining, dv):
                        # 06.12.2026: the last tenths of a 4.3 m/s correction swing
                        # in all directions; that is the end of the burn, not a fault.
                        self.emit("burn_residual_left", remaining_delta_v=remaining,
                                  alignment_error=error)
                        break
                    raise FlightError(f"Alignment lost during the burn ({error:.1f}°).")
                if safe_periapsis is not None and v.orbit.periapsis_altitude < safe_periapsis:
                    self.emit("burn_cut_short", periapsis=v.orbit.periapsis_altitude,
                              remaining_delta_v=remaining)
                    cut_short = True
                    break
                acceleration = v.available_thrust / v.mass
                v.control.throttle = min(1, max(.015, remaining / (acceleration * 2)))
                self.report()
                time.sleep(.08)
        finally:
            v.control.throttle = 0
        node.remove()
        if cut_short:
            return False
        self.save("PostBurn")
        return True

    @staticmethod
    def moon_on_the_way(orbit):
        """First other body whose sphere of influence the patches enter after
        leaving Kerbin (Mun or Minmus on the way out, a planet later), or None."""
        start = orbit.body.name
        patch = orbit
        for _ in range(8):
            patch = patch.next_orbit
            if patch is None:
                return None
            name = patch.body.name
            if name not in (start, "Kerbin", "Sun"):
                return name
        return None

    def trajectory(self, orbit):
        """Predicted solar orbit (Course), or None if Kerbin is never left."""
        sun = self.patch(orbit, "Sun")
        if sun is None:
            return None
        return Course(perihelion=sun.periapsis, aphelion=sun.apoapsis,
                      flyby=self.moon_on_the_way(orbit))

    @staticmethod
    def describe(course):
        if course is None:
            return {"course": "stays at Kerbin"}
        return {"perihelion": course.perihelion, "aphelion": course.aphelion,
                "flyby": course.flyby, "fix_cost": course_cost(course, 0)}

    # -- phases ---------------------------------------------------------------------
    def launch(self):
        v = self.v
        if v.situation.name != "pre_launch" or v.control.current_stage != 4:
            raise FlightError("Launch only from the unchanged launch pad, stage 4.")
        if len(v.parts.all) != PART_COUNT or len(v.parts.engines) != ENGINE_COUNT:
            raise FlightError(f"Kerbolsegler build: {len(v.parts.all)} parts / "
                              f"{len(v.parts.engines)} engines, expected {PART_COUNT} / {ENGINE_COUNT}.")
        if not any(a.name == "RelayAntenna50" for a in v.parts.all):
            raise FlightError("Expected the RA-15 relay antenna.")
        sepratrons = [p for p in v.parts.all if p.name == "sepMotor1"]
        if (len(sepratrons) != 4
                or any(p.stage != 2 or p.decouple_stage != 2
                       or p.resources.amount("SolidFuel") < 7.9 for p in sepratrons)):
            raise FlightError("Expected four full Sepratrons on the boosters in stage 2.")
        if (v.resources.amount("LiquidFuel") < 3230 or v.resources.amount("Oxidizer") < 3950
                or v.resources.amount("SolidFuel") < 1670):
            raise FlightError("Launch tanks are not full.")
        self.save("PreLaunch")
        self.ascend()

    def verify_parts(self, expected):
        if set(self.v.parts.all) != expected:
            self.v.control.throttle = 0
            raise FlightError("Unexpected part loss during the ascent; flight stopped.")

    def ascend(self):
        """Munfalke 1 ascent profile, plus the payload fairing above 60 km."""
        v = self.v
        self.align(v.surface_reference_frame, (1, 0, 0), timeout=35)
        v.control.rcs = False
        v.control.throttle = 1
        self.stage(4)
        carrier_parts = set(p for p in v.parts.all if p.decouple_stage != 2)
        f = v.flight(v.orbit.body.reference_frame)
        deadline = time.monotonic() + 1100
        expected = 3
        while v.orbit.periapsis_altitude < PARKING_PERIAPSIS:
            self.guard(deadline)
            stage = v.control.current_stage
            if stage != expected:
                raise FlightError("External staging detected; flight stopped.")
            alt, q = f.mean_altitude, f.dynamic_pressure
            core_dry = self.stage_resource(0, "LiquidFuel") < .2
            if stage == 3 and self.can_stage() and booster_separation_ready(
                    sum(p.resources.amount("SolidFuel") for p in v.parts.all
                        if p.name == "solidBooster1-1"), alt, q):
                expected = 2   # set BEFORE the RPC; no duplicate commands
                self.stage(3)
                self.verify_parts(carrier_parts)
            elif stage == 2 and self.can_stage() and (fairing_jettison_ready(alt, q) or core_dry):
                expected = 1
                self.stage(2)
            elif stage == 1 and self.can_stage() and core_dry:
                expected = 0
                v.control.throttle = 0
                self.stage(1)       # core off, transfer Terrier takes over
                v.control.throttle = 1
            if expected in (2, 1):
                self.verify_parts(carrier_parts)
            vs = f.vertical_speed
            apo, tta = v.orbit.apoapsis_altitude, v.orbit.time_to_apoapsis
            if alt < 1000:
                pitch = 90
            elif alt < 10000:
                pitch = 90 - 45 * (alt - 1000) / 9000
            elif alt < 40000:
                pitch = 45 - 35 * (alt - 10000) / 30000
            else:
                pitch = max(-5, min(20, (45 - tta) * .7))
            # Munfalke 26.09.2026: time_to_apoapsis jumps to the next lap after
            # passing the apoapsis; only coast while really still climbing.
            coasting = apo > 100000 and vs > 0 and tta > 45
            throttle = 0 if coasting else 1
            if apo > 100000 and not coasting:
                pitch = max(-10, min(15, (20 - min(tta, 45)) * .6))
            v.auto_pilot.target_pitch_and_heading(pitch, 90)
            v.control.throttle = throttle
            if alt > 5000 and vs < -150:
                raise FlightError("Ascent failed: descending too fast.")
            self.report()
            time.sleep(.15)
        v.control.throttle = 0
        if v.control.current_stage == 2:
            time.sleep(2.5)
            self.stage(2)
        self.deploy_antennas(True)
        self.save("KerbinOrbit")

    def deploy_antennas(self, deployed):
        for antenna in self.v.parts.antennas:
            if antenna.deployable and antenna.deployed != deployed:
                antenna.deployed = deployed
                self.emit("antenna", part=antenna.part.title, deployed=deployed)

    def face_sun(self, until_ut=None):
        """Around the Sun: nose on the orbit normal (always perpendicular to the
        Sun), rolled so the fixed panels face the Sun at the middle of the coming
        warp (the attitude stays frozen on rails). See roll_to_face_sun."""
        v = self.v
        if v.orbit.body.name != "Sun":
            return
        sun = v.orbit.body
        rf = sun.non_rotating_reference_frame
        now = self.sc.ut
        mid = now if until_ut is None else now + max(0.0, until_ut - now) / 2
        pos, vel = v.position(rf), v.velocity(rf)
        normal = (pos[1] * vel[2] - pos[2] * vel[1], pos[2] * vel[0] - pos[0] * vel[2],
                  pos[0] * vel[1] - pos[1] * vel[0])
        size = math.sqrt(sum(c * c for c in normal))
        normal = tuple(c / size for c in normal)
        to_sun = tuple(-c for c in v.orbit.position_at(mid, rf))
        roll = 0.0
        for _ in range(4):
            self.align(rf, normal, timeout=120, roll=roll)
            deadline = time.monotonic() + 60
            while v.auto_pilot.roll_error > 1:
                self.guard(deadline)
                time.sleep(.1)
            new = roll_to_face_sun(roll, self.sc.transform_direction(to_sun, rf, v.reference_frame))
            if abs((new - roll + 180) % 360 - 180) < 1:
                break
            roll = new
        self.emit("sun_facing", roll=roll, until=o.calendar(mid if until_ut is None else until_ut),
                  sun_in_vessel=self.sc.transform_direction(to_sun, rf, v.reference_frame))

    def extend_solar_panels(self):
        """Extend every panel and confirm it charges (see solar_power_problem)."""
        panels = self.v.parts.solar_panels
        for panel in panels:
            if panel.deployable and not panel.deployed:
                panel.deployed = True
                self.emit("solar_panel", part=panel.part.title, deployed=True)
        self.face_sun()
        deadline = time.monotonic() + 15
        while True:
            readings = [(p.deployed, p.energy_flow, p.sun_exposure) for p in panels]
            problem = solar_power_problem(self.v.orbit.body.name, readings)
            if problem is None or time.monotonic() > deadline:
                break
            time.sleep(.5)
        self.emit("solar_power", flow=sum(r[1] for r in readings),
                  exposure=[r[2] for r in readings],
                  electricity=self.v.resources.amount("ElectricCharge"))
        if problem:
            raise FlightError(f"Power: {problem}.")

    def eject(self):
        v = self.v
        if v.orbit.periapsis_altitude <= 70_000:
            raise FlightError("The ejection needs a safe Kerbin orbit.")
        if v.control.current_stage == 2:
            self.stage(2)
            time.sleep(2.5)
        if v.control.current_stage == 1:
            v.control.throttle = 0
            self.save("PreCoreSeparation")
            self.stage(1)          # core off in orbit, transfer Terrier ready
        if v.control.current_stage != 0:
            raise FlightError("Expected the transfer stage (stage 0) for the ejection.")
        kerbin = self.sc.bodies["Kerbin"]
        v_inf = transfer_v_inf(kerbin.orbit.radius, TARGET_PERIHELION,
                               self.sc.bodies["Sun"].gravitational_parameter)
        seed = o.burn_from_circular(v_inf, kerbin.gravitational_parameter, v.orbit.semi_major_axis)
        if self.reserve() < seed + 150:
            raise FlightError(f"Transfer stage reserve {self.reserve():.0f} m/s, "
                              f"needed about {seed + 150:.0f} m/s.")
        self.save("PreEjection")
        for attempt in range(3):
            node = self.plan_ejection(seed)
            if self.burn(node):
                break
            self.emit("ejection_retry", attempt=attempt + 1)
        else:
            raise FlightError("Ejection not completed after several partial burns.")
        course = self.trajectory(v.orbit)
        self.emit("ejection_done", **self.describe(course))
        if course is None:
            raise FlightError("The trajectory does not leave Kerbin; check the orbit.")
        self.save("KerbinEjection")

    def plan_ejection(self, seed):
        """Scan 1.2 parking orbits for the ignition time (only the right one
        sends the probe out against Kerbin's motion), then refine."""
        v = self.v
        orbit = v.orbit
        period = orbit.period
        earliest = self.sc.ut + BURN_LEAD + 240
        node = v.control.add_node(earliest, prograde=seed)
        deadline = time.monotonic() + 300

        def evaluate(x):
            ut, prograde = x
            if ut < earliest or prograde <= 0:
                return math.inf
            self.guard(deadline)
            node.ut, node.prograde = ut, prograde
            time.sleep(.02)
            return course_cost(self.trajectory(node.orbit), prograde)

        try:
            best = None
            for i in range(73):
                for factor in (.94, .98, 1.0, 1.02, 1.06, 1.1):
                    x = (earliest + 1.2 * period * i / 72, seed * factor)
                    score = evaluate(x)
                    if best is None or score < best[1]:
                        best = (x, score)
            if not math.isfinite(best[1]):
                raise FlightError("No ejection towards the Sun found; no thrust applied.")
            x, score, evals = compass_search(
                evaluate, best[0],
                [(period / 72, 20), (period / 300, 5), (period / 1200, 1), (period / 4800, .2)],
                max_evals=400)
            node.ut, node.prograde = x
            time.sleep(.05)
            self.emit("ejection_plan", delta_v=node.delta_v, at=o.calendar(node.ut),
                      evaluations=evals, **self.describe(self.trajectory(node.orbit)))
        except BaseException:
            node.remove()
            raise
        return node

    def depart(self):
        """Warp out to the Sun, through a moon's sphere of influence if need be."""
        for _ in range(3):
            body = self.v.orbit.body.name
            if body == "Sun":
                break
            transition = self.v.orbit.time_to_soi_change
            if not math.isfinite(transition) or transition <= 0:
                raise FlightError(f"No valid exit from {body}'s sphere of influence.")
            self.warp(self.sc.ut + transition + 5, body)
        if self.v.orbit.body.name != "Sun":
            raise FlightError("Kerbin's sphere of influence was not left.")
        self.save("SunCruise")

    def trim(self):
        """Move the perihelion into its band. Best done now, near the aphelion,
        where a change of the perihelion is cheapest."""
        v = self.v
        if v.control.current_stage != 0 or v.orbit.body.name != "Sun":
            raise FlightError("The trim needs the probe on its stage around the Sun.")
        before = self.trajectory(v.orbit)
        node = v.control.add_node(self.sc.ut + BURN_LEAD + 240)
        deadline = time.monotonic() + 300

        def evaluate(x):
            self.guard(deadline)
            node.prograde, node.radial = x
            time.sleep(.02)
            return course_cost(self.trajectory(node.orbit), math.hypot(*x))

        try:
            x, score, evals = compass_search(evaluate, (0, 0), (50, 20, 5, 1, .2), max_evals=400)
            node.prograde, node.radial = x
            time.sleep(.05)
            after = self.trajectory(node.orbit)
            self.emit("trim_plan", delta_v=node.delta_v, evaluations=evals,
                      before=self.describe(before), **self.describe(after))
            if after is None or not perihelion_in_band(after.perihelion):
                raise FlightError("No trim puts the perihelion into its band.")
        except BaseException:
            node.remove()
            raise
        self.save("PreTrim")
        self.burn(node, guard_periapsis=False)
        after = self.trajectory(v.orbit)
        self.emit("trim_done", **self.describe(after))
        if after is None or not perihelion_in_band(after.perihelion):
            raise FlightError("The perihelion is still outside its band after the trim.")
        self.save("Trimmed")

    def temperatures(self):
        return hottest((p.title, p.temperature, p.max_temperature,
                        p.skin_temperature, p.max_skin_temperature) for p in self.v.parts.all)

    def run_science(self, label):
        """Run every experiment that has no data yet and transmit the result."""
        for experiment in self.v.parts.experiments:
            try:
                if experiment.inoperable or experiment.has_data or not experiment.available:
                    continue
                experiment.run()
                time.sleep(1)
                self.emit("science", label=label, part=experiment.part.title,
                          biome=experiment.biome)
                experiment.transmit()
            except Exception as exc:
                self.emit("science_failed", label=label, part=experiment.part.title,
                          reason=str(exc).splitlines()[0])

    def perihelion(self):
        """Coast to the perihelion (time warp), stop shortly before it, watch the
        temperatures at 1x for a minute, run the science, then coast past it."""
        v = self.v
        orbit = v.orbit
        if orbit.body.name != "Sun":
            raise FlightError("The perihelion pass needs a solar orbit.")
        self.run_science("high over Kerbol (start)")
        self.save("SolarOrbit")
        arrival = self.sc.ut + orbit.time_to_periapsis
        self.face_sun(arrival - 300)
        self.warp(arrival - 300, "Sun")
        start = time.monotonic()
        while time.monotonic() - start < 60:
            fraction, part = self.temperatures()
            if fraction > HOT:
                self.emit("too_hot", fraction=fraction, part=part)
                break
            time.sleep(1)
        fraction, part = self.temperatures()
        self.emit("perihelion", distance=v.orbit.periapsis, hottest_fraction=fraction,
                  hottest_part=part, remaining_delta_v=self.reserve(),
                  electricity=v.resources.amount("ElectricCharge"))
        self.run_science("high over Kerbol (perihelion)")
        self.save("Perihelion")
        self.face_sun(arrival + 3600)
        self.warp(arrival + 3600, "Sun")
        self.emit("past_perihelion", ut=self.sc.ut)

    # -- control loop -------------------------------------------------------------
    def module_fields(self, module_name, field_name):
        """(part, PartField) for every module of that name with that field.
        06.12.2026: hibernate_in_warp() came over from Dunabussard without this
        helper; the first launch stopped on the pad (AttributeError)."""
        for part in self.v.parts.all:
            for module in part.modules:
                if module.name == module_name:
                    for field in module.field_list:
                        if field.name == field_name:
                            yield part, field

    def hibernate_in_warp(self):
        """The probe core uses 0.05 EC/s, about what one OX-STAT panel delivers at
        Duna's distance (Dunabussard: the battery ran flat on the 270-day cruise).
        'Hibernate in Warp' cuts the core to 0.0002 EC/s while time warp runs."""
        for part, field in self.module_fields("ModuleCommand", "hibernateOnWarp"):
            if not field.bool_value:
                field.bool_value = True
                self.emit("hibernate_in_warp", part=part.title)

    def run(self, goal):
        self.hibernate_in_warp()
        if self.v.control.nodes:
            raise FlightError("Check/remove existing maneuver nodes first. "
                              "They are never silently overwritten.")
        self.sc.rails_warp_factor = self.sc.physics_warp_factor = 0
        self.v.control.throttle = 0
        for _ in range(16):
            phase = mission_phase(self.state())
            self.emit("phase", phase=phase, goal=goal)
            if should_stop(goal, phase):
                self.report(force=True)
                return
            if panels_may_extend(phase):
                self.extend_solar_panels()      # every later phase, also after a restart
            {"launch": self.launch, "eject": self.eject, "depart": self.depart,
             "trim": self.trim, "perihelion": self.perihelion}[phase]()
        raise FlightError("Too many phase changes; mission stopped.")

    def stop_sas(self, mode):
        self.v.control.sas = True
        if not self.v.control.sas:
            self.emit("sas_unavailable", reason="SAS unavailable; throttle and time warp are off.")
            return
        try:
            self.v.control.sas_mode = mode
        except Exception as exc:
            self.emit("sas_mode_unavailable", reason=str(exc).splitlines()[0])
            self.v.control.sas_mode = self.sc.SASMode.stability_assist

    def surface_speed_mode(self):
        b = self.v.orbit.body
        if b.has_atmosphere and self.v.flight(b.reference_frame).mean_altitude < b.atmosphere_depth:
            self.v.control.speed_mode = self.sc.SpeedMode.surface

    def stop(self):
        """Best effort: throttle and warp off, attitude hold."""
        try:
            ground = self.v.situation.name in ("landed", "splashed", "pre_launch")
        except Exception:
            ground = False
        mode = self.sc.SASMode.stability_assist if ground else self.sc.SASMode.retrograde
        for action in (lambda: setattr(self.v.control, "throttle", 0),
                       lambda: setattr(self.sc, "rails_warp_factor", 0),
                       lambda: setattr(self.sc, "physics_warp_factor", 0),
                       lambda: setattr(self.v.auto_pilot, "engaged", False),
                       self.surface_speed_mode,
                       lambda: self.stop_sas(mode)):
            try:
                action()
            except Exception as exc:
                print(f"Shutdown not confirmed: {exc}", flush=True)


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--execute", action="store_true", help="actually fly the vessel")
    parser.add_argument("--goal", choices=tuple(GOAL_STOP), default="perihelion",
                        help="orbit: Kerbin parking orbit; eject: after the ejection burn; "
                             "sun: solar orbit with the perihelion in its band; "
                             "perihelion: past the first perihelion (default)")
    parser.add_argument("--load-checkpoint", help="explicitly load this KSP save first")
    parser.add_argument("--address", default="127.0.0.1")
    parser.add_argument("--rpc-port", type=int, default=50000)
    parser.add_argument("--stream-port", type=int, default=50001)
    args = parser.parse_args(argv)
    if args.load_checkpoint and not args.execute:
        parser.error("--load-checkpoint needs --execute; the default mode is read-only.")
    return args


def main(argv=None):
    args = parse_args(argv)
    try:
        client_version = importlib.metadata.version("krpc")
    except importlib.metadata.PackageNotFoundError as exc:
        raise FlightError("kRPC is missing: python -m pip install -r requirements.txt") from exc
    if client_version != "0.6.0":
        raise FlightError("Python client 0.6.0 required: python -m pip install -r requirements.txt")
    with socket.create_connection((args.address, args.rpc_port), timeout=3):
        pass
    import krpc
    conn = krpc.connect(name="Kerbolsegler autopilot" if args.execute else "Kerbolsegler status",
                        address=args.address, rpc_port=args.rpc_port, stream_port=args.stream_port)
    try:
        if conn.krpc.get_status().version != "0.6.0":
            raise FlightError("This script needs kRPC server 0.6.0.")
        if not args.execute:
            mission = Mission(conn)
            mission.report(force=True)
            try:
                mission.emit("detected_phase", phase=mission_phase(mission.state()))
            except FlightError as exc:
                mission.emit("unsupported_state", reason=str(exc))
            return 0
        with flight_lock(ROOT / "logs/kerbolsegler-autopilot.lock"):
            if args.load_checkpoint:
                conn.space_center.load(args.load_checkpoint)
                time.sleep(3)
            stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
            (ROOT / "logs").mkdir(exist_ok=True)
            mission = Mission(conn, ROOT / f"logs/kerbolsegler-autopilot-{stamp}.jsonl")
            try:
                mission.run(args.goal)
            finally:
                mission.stop()
    finally:
        conn.close()
    return 0


if __name__ == "__main__":
    def interrupt(signum, frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, interrupt)
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        print("Autopilot interrupted; shutdown was attempted.")
        raise SystemExit(130)
    except (FlightError, OSError) as exc:
        print(f"Not started / stopped: {exc}")
        raise SystemExit(1)
