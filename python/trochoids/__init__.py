"""Time-optimal paths in steady wind for vehicles with a minimum turn radius.

    path, info = trochoids.get_trochoid_path(
        start=(0, 0, 110, 0), goal=(500, 0, 110, 0), wind=(0.3, 0.5), v=15, max_kappa=0.02)

    path[:, 0]           # x of every waypoint
    info.arrival_time    # 32.7 seconds
    info.type            # "RSL"

Everything is in SI units, with headings in radians.
"""
import math
from typing import NamedTuple

from . import _trochoids

__all__ = ["get_trochoid_path", "get_trochoid_path_3d", "get_length"]


class PathInfo(NamedTuple):
    arrival_time: float
    type: str


class VerticalPlanInfo(NamedTuple):
    valid: bool
    vertical_feasible: bool
    case_used: str
    xy_time_sec: float
    required_vertical_time_sec: float
    added_extension_time_sec: float
    loops_added_start: int
    loops_added_end: int
    estimated_full_loops_needed: int


def get_trochoid_path(start, goal, wind, v, max_kappa, waypoint_distance=0):
    """The fastest path from start to goal, as (path, info).

    start, goal: (x, y, z, psi) in meters and radians. z points up, and psi is the heading
        through the air, measured from x towards y.
    wind: (x, y) in m/s, the velocity of the air
    v: airspeed in m/s
    max_kappa: 1 / the minimum turn radius, in 1/m
    waypoint_distance: about how far apart the waypoints are, in meters. 0 to 0.01 gives the
        default.

    path is an array with a row (x, y, z, psi) for each waypoint. From row to row, z changes
    evenly, with no limit on the climb, and psi can jump by 2 pi.
    info.arrival_time is in seconds, and info.type is the path type, such as "LSR".

    If the wind is as fast as v, or faster, no path is returned. Then path is empty, info.type is
    "NONE" and info.arrival_time is infinity.
    """
    start, goal, wind = _check_problem(start, goal, wind, v, max_kappa, waypoint_distance)
    path, *info = _trochoids.get_trochoid_path(start, goal, wind, v, max_kappa, waypoint_distance)
    return path, PathInfo(*info)


def get_trochoid_path_3d(start, goal, wind, v, max_kappa, waypoint_distance=0, *, max_climb_rate=math.inf,
                         max_descent_rate=math.inf, max_flight_path_angle_rad=None, max_full_loops=0):
    """A path from start to goal that climbs at a steady rate within limits, as (path, info).
    It is the fastest path if that is long enough for the climb. If not, full turns can be added
    at the end.

    max_climb_rate, max_descent_rate: in m/s
    max_flight_path_angle_rad: limits both rates to v * tan(angle)
    max_full_loops: how many full turns can be added

    The other arguments are those of get_trochoid_path. path has the same columns. info has:

    valid, vertical_feasible: False if the limits can't be met. Then path is empty.
    case_used: "DIRECT_PROFILE", "FULL_LOOP_EXTENSION" if turns were added, or "NONE"
    xy_time_sec: the arrival time, added turns included. Without a path, that of the fastest path
        without limits, or infinity.
    required_vertical_time_sec: the least time that the climb needs, infinity if it isn't allowed
    added_extension_time_sec, loops_added_start, loops_added_end: the added turns
    estimated_full_loops_needed: about how many turns the climb needs. With wind it can take fewer,
        or up to about twice as many.
    """
    start, goal, wind = _check_problem(start, goal, wind, v, max_kappa, waypoint_distance)
    _check(max_climb_rate >= 0, "max_climb_rate must be 0 or more")
    _check(max_descent_rate >= 0, "max_descent_rate must be 0 or more")
    if max_flight_path_angle_rad is None:
        max_flight_path_angle_rad = 0
    else:
        _check(0 < max_flight_path_angle_rad < math.pi / 2, "max_flight_path_angle_rad must be between 0 and pi/2")
    _check(0 <= max_full_loops < 2**31, "max_full_loops must be 0 or more, and less than 2**31")
    path, *info = _trochoids.get_trochoid_path_3d(start, goal, wind, v, max_kappa, waypoint_distance, max_climb_rate,
                                                  max_descent_rate, max_flight_path_angle_rad, int(max_full_loops))
    return path, VerticalPlanInfo(*info)


def get_length(start, goal, wind, v, max_kappa):
    """The length over the ground, in meters, of the fastest path from start to goal, or infinity
    if there is none. The arguments are those of get_trochoid_path.

    To compare goals, use the arrival time: in wind, the shortest path is not always the fastest.
    """
    start, goal, wind = _check_problem(start, goal, wind, v, max_kappa)
    return _trochoids.get_length(start, goal, wind, v, max_kappa)


# Wrong input is an error here. The library itself only returns no path for it.
def _check(ok, message):
    if not ok:
        raise ValueError(message)


def _check_problem(start, goal, wind, v, max_kappa, waypoint_distance=0):
    start = _numbers(start, 4, "start must be four finite numbers: (x, y, z, psi)")
    goal = _numbers(goal, 4, "goal must be four finite numbers: (x, y, z, psi)")
    wind = _numbers(wind, 2, "wind must be two finite numbers: (x, y)")
    _check(0 < v < math.inf, "v must be positive")
    _check(0 < max_kappa < math.inf, "max_kappa must be positive")
    _check(0 <= waypoint_distance < math.inf, "waypoint_distance must be 0 or more")
    return start, goal, wind


# Takes a tuple, a list, an array, or a row of an earlier path
def _numbers(values, count, message):
    try:
        numbers = [float(value) for value in values]
    except (TypeError, ValueError):
        raise ValueError(message) from None
    _check(len(numbers) == count and all(math.isfinite(number) for number in numbers), message)
    return numbers
