"""Orbital mechanics for interplanetary transfer planning.

Pure Python, no game connection: Kepler propagation, a Lambert solver
(universal variables) and the burns needed to leave and enter planets.
Units: metres, seconds, radians. Frame: the parent body's inertial frame,
z along the orbit normal of an equatorial, prograde orbit.
"""
from __future__ import annotations

from dataclasses import dataclass
import math

TAU = 2 * math.pi
KERBIN_DAY = 6 * 3600.0          # KSP calendar: 6-hour days ...
KERBIN_YEAR = 426 * KERBIN_DAY   # ... and 426-day years


@dataclass(frozen=True)
class Elements:
    sma: float
    ecc: float
    inc: float
    lan: float
    argp: float
    mean_anomaly_at_epoch: float
    epoch: float = 0.0


@dataclass(frozen=True)
class Body:
    name: str
    mu: float
    radius: float
    soi: float
    atmosphere: float
    orbit: Elements | None = None


# Stock KSP 1.12 values. Used only without a running game; with kRPC the
# planner reads the live values instead (so modded systems work too).
SUN_MU = 1.1723328e18
STOCK = {
    "Kerbin": Body("Kerbin", 3.5316e12, 600_000.0, 84_159_286.0, 70_000.0,
                   Elements(13_599_840_256.0, 0.0, 0.0, 0.0, 0.0, 3.14)),
    "Duna": Body("Duna", 3.0136321e11, 320_000.0, 47_921_949.0, 50_000.0,
                 Elements(20_726_155_264.0, 0.051, math.radians(0.06),
                          math.radians(135.5), 0.0, 3.14)),
}


# --- small vector helpers -------------------------------------------------

def add(a, b):
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def scale(a, k):
    return (a[0] * k, a[1] * k, a[2] * k)


def dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0])


def norm(a):
    return math.sqrt(dot(a, a))


# --- Kepler propagation ----------------------------------------------------

def solve_kepler(mean_anomaly, ecc):
    m = math.fmod(mean_anomaly, TAU)
    e_anom = m if ecc < 0.8 else math.pi
    for _ in range(60):
        step = (e_anom - ecc * math.sin(e_anom) - m) / (1 - ecc * math.cos(e_anom))
        e_anom -= step
        if abs(step) < 1e-14:
            break
    return e_anom


def state_at(el: Elements, mu: float, t: float):
    """Position and velocity of an elliptic orbit at time t."""
    a, e = el.sma, el.ecc
    n = math.sqrt(mu / a ** 3)
    e_anom = solve_kepler(el.mean_anomaly_at_epoch + n * (t - el.epoch), e)
    cos_e, sin_e = math.cos(e_anom), math.sin(e_anom)
    root = math.sqrt(1 - e * e)
    r = a * (1 - e * cos_e)
    x, y = a * (cos_e - e), a * root * sin_e
    k = math.sqrt(mu * a) / r
    vx, vy = -k * sin_e, k * root * cos_e
    co, so = math.cos(el.lan), math.sin(el.lan)
    cw, sw = math.cos(el.argp), math.sin(el.argp)
    ci, si = math.cos(el.inc), math.sin(el.inc)
    r11, r12 = co * cw - so * sw * ci, -co * sw - so * cw * ci
    r21, r22 = so * cw + co * sw * ci, -so * sw + co * cw * ci
    r31, r32 = sw * si, cw * si

    def rotate(px, py):
        return (r11 * px + r12 * py, r21 * px + r22 * py, r31 * px + r32 * py)

    return rotate(x, y), rotate(vx, vy)


def period(el: Elements, mu: float):
    return TAU * math.sqrt(el.sma ** 3 / mu)


# --- Lambert problem -------------------------------------------------------

def _stumpff_c(z):
    if z > 1e-6:
        return (1 - math.cos(math.sqrt(z))) / z
    if z < -1e-6:
        return (math.cosh(math.sqrt(-z)) - 1) / -z
    return 1 / 2 - z / 24 + z * z / 720


def _stumpff_s(z):
    if z > 1e-6:
        s = math.sqrt(z)
        return (s - math.sin(s)) / s ** 3
    if z < -1e-6:
        s = math.sqrt(-z)
        return (math.sinh(s) - s) / s ** 3
    return 1 / 6 - z / 120 + z * z / 5040


def lambert(r1, r2, dt, mu, prograde=True):
    """Velocities (v1, v2) of the zero-revolution orbit from r1 to r2 in dt.

    Universal-variable formulation (Curtis, Algorithm 5.2) with a bisection on
    z, which is slower than Newton but cannot diverge. Returns None when there
    is no single-revolution solution or the geometry is degenerate (0°/180°).
    """
    if dt <= 0:
        return None
    n1, n2 = norm(r1), norm(r2)
    cos_dth = max(-1.0, min(1.0, dot(r1, r2) / (n1 * n2)))
    dth = math.acos(cos_dth)
    normal_z = cross(r1, r2)[2]
    if (normal_z < 0) if prograde else (normal_z >= 0):
        dth = TAU - dth
    if 1 - math.cos(dth) < 1e-12:
        return None
    a_par = math.sin(dth) * math.sqrt(n1 * n2 / (1 - math.cos(dth)))
    if abs(a_par) < 1e-9 * math.sqrt(n1 * n2):
        return None
    sqrt_mu = math.sqrt(mu)

    def y_of(z):
        return n1 + n2 + a_par * (z * _stumpff_s(z) - 1) / math.sqrt(_stumpff_c(z))

    def time_error(z):
        y = y_of(z)
        return (y / _stumpff_c(z)) ** 1.5 * _stumpff_s(z) + a_par * math.sqrt(y) - sqrt_mu * dt

    lo, hi = -50.0, TAU * TAU * (1 - 1e-6)
    if y_of(lo) > 0 and time_error(lo) > 0:
        return None        # faster than any sensible hyperbola
    if y_of(hi) < 0 or time_error(hi) < 0:
        return None        # would need more than one revolution
    for _ in range(200):
        mid = (lo + hi) / 2
        if y_of(mid) < 0 or time_error(mid) < 0:
            lo = mid
        else:
            hi = mid
        if hi - lo < 1e-12:
            break
    z = hi
    y = y_of(z)
    f = 1 - y / n1
    g = a_par * math.sqrt(y / mu)
    g_dot = 1 - y / n2
    v1 = scale(sub(r2, scale(r1, f)), 1 / g)
    v2 = scale(sub(scale(r2, g_dot), r1), 1 / g)
    return v1, v2


# --- burns at the planets --------------------------------------------------

def burn_from_circular(v_inf, mu, radius):
    """Leave (or enter) a circular orbit of this radius with excess speed v_inf."""
    return math.sqrt(v_inf * v_inf + 2 * mu / radius) - math.sqrt(mu / radius)


def capture_to_ellipse(v_inf, mu, periapsis, apoapsis):
    """Brake at periapsis just enough to stay in an elliptic orbit."""
    return (math.sqrt(v_inf * v_inf + 2 * mu / periapsis)
            - math.sqrt(2 * mu / periapsis - 2 * mu / (periapsis + apoapsis)))


def hohmann(r1, r2, mu):
    """Transfer time and required phase angle (target ahead, radians)."""
    transfer_time = math.pi * math.sqrt((r1 + r2) ** 3 / (8 * mu))
    return transfer_time, math.pi - math.sqrt(mu / r2 ** 3) * transfer_time


def phase_angle(origin_position, target_position):
    """Angle from origin to target in the direction of motion, -pi..pi."""
    return math.atan2(cross(origin_position, target_position)[2],
                      dot(origin_position, target_position))


def calendar(ut):
    """KSP date string: Year 1, Day 1 starts at UT 0."""
    ut = max(0.0, ut)
    year, rest = divmod(ut, KERBIN_YEAR)
    day, rest = divmod(rest, KERBIN_DAY)
    hours, rest = divmod(rest, 3600)
    return f"Year {int(year) + 1}, Day {int(day) + 1} {int(hours):02d}:{int(rest // 60):02d}"


def parse_date(text):
    """Inverse of calendar(): 'Year 1, Day 231 04:47', 'y1 d231 04:47',
    '1/231 4:47' or plain UT seconds. The time of day is optional."""
    import re
    text = text.strip()
    try:
        return float(text)
    except ValueError:
        pass
    m = re.fullmatch(r"(?:y(?:ear)?\s*)?(\d+)\s*[,/ ]\s*(?:d(?:ay)?\s*)?(\d+)"
                     r"(?:\s*,?\s*(\d{1,2}):(\d{2}))?", text, re.IGNORECASE)
    if not m:
        raise ValueError(f"Unknown date {text!r}; use e.g. 'Year 1, Day 231 04:47' or UT seconds.")
    year, day = int(m[1]), int(m[2])
    hours, minutes = int(m[3] or 0), int(m[4] or 0)
    if year < 1 or not 1 <= day <= 426 or hours > 5 or minutes > 59:
        raise ValueError(f"Impossible date {text!r} (426 days of 6 hours per year).")
    return (year - 1) * KERBIN_YEAR + (day - 1) * KERBIN_DAY + hours * 3600 + minutes * 60
