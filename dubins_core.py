import math
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Waypoint:
    x: float
    y: float
    heading: float  # grade, conventie NED: 0 = nord, 90 = est


@dataclass(frozen=True)
class DubinsSegment:
    start: Waypoint
    end: Waypoint
    path_type: str
    length: float
    turn_radius: float
    segment_params: tuple[float, float, float]
    segment_lengths: tuple[float, float, float]
    points: np.ndarray


_PATH_TYPES = ("LSL", "LSR", "RSL", "RSR", "RLR", "LRL")
_DIRDATA = {
    "LSL": ("L", "S", "L"),
    "LSR": ("L", "S", "R"),
    "RSL": ("R", "S", "L"),
    "RSR": ("R", "S", "R"),
    "RLR": ("R", "L", "R"),
    "LRL": ("L", "R", "L"),
}


def _wrap_to_360(angle: float) -> float:
    positive = angle > 0
    angle = angle % 360
    if angle == 0 and positive:
        angle = 360
    return angle


def _wrap_to_180(angle: float) -> float:
    if angle < -180 or 180 < angle:
        angle = _wrap_to_360(angle + 180) - 180
    return angle


def _heading_to_standard(heading: float) -> float:
    # Conversie din NED in cerc trigonometric standard.
    return _wrap_to_360(90 - _wrap_to_180(heading))


def _mod2pi(angle: float) -> float:
    return angle % (2 * math.pi)


def _dubins_lsl(alpha: float, beta: float, d: float) -> tuple[float, float, float] | None:
    tmp0 = d + math.sin(alpha) - math.sin(beta)
    tmp1 = math.atan2(math.cos(beta) - math.cos(alpha), tmp0)
    p_squared = 2 + d * d - 2 * math.cos(alpha - beta) + 2 * d * (math.sin(alpha) - math.sin(beta))
    if p_squared < 0:
        return None
    t = _mod2pi(tmp1 - alpha)
    p = math.sqrt(p_squared)
    q = _mod2pi(beta - tmp1)
    return t, p, q


def _dubins_rsr(alpha: float, beta: float, d: float) -> tuple[float, float, float] | None:
    tmp0 = d - math.sin(alpha) + math.sin(beta)
    tmp1 = math.atan2(math.cos(alpha) - math.cos(beta), tmp0)
    p_squared = 2 + d * d - 2 * math.cos(alpha - beta) + 2 * d * (math.sin(beta) - math.sin(alpha))
    if p_squared < 0:
        return None
    t = _mod2pi(alpha - tmp1)
    p = math.sqrt(p_squared)
    q = _mod2pi(-beta + tmp1)
    return t, p, q


def _dubins_rsl(alpha: float, beta: float, d: float) -> tuple[float, float, float] | None:
    tmp0 = d - math.sin(alpha) - math.sin(beta)
    p_squared = -2 + d * d + 2 * math.cos(alpha - beta) - 2 * d * (math.sin(alpha) + math.sin(beta))
    if p_squared < 0:
        return None
    p = math.sqrt(p_squared)
    tmp2 = math.atan2(math.cos(alpha) + math.cos(beta), tmp0) - math.atan2(2, p)
    t = _mod2pi(alpha - tmp2)
    q = _mod2pi(beta - tmp2)
    return t, p, q


def _dubins_lsr(alpha: float, beta: float, d: float) -> tuple[float, float, float] | None:
    tmp0 = d + math.sin(alpha) + math.sin(beta)
    p_squared = -2 + d * d + 2 * math.cos(alpha - beta) + 2 * d * (math.sin(alpha) + math.sin(beta))
    if p_squared < 0:
        return None
    p = math.sqrt(p_squared)
    tmp2 = math.atan2(-math.cos(alpha) - math.cos(beta), tmp0) - math.atan2(-2, p)
    t = _mod2pi(tmp2 - alpha)
    q = _mod2pi(tmp2 - beta)
    return t, p, q


def _dubins_rlr(alpha: float, beta: float, d: float) -> tuple[float, float, float] | None:
    tmp = (6 - d * d + 2 * math.cos(alpha - beta) + 2 * d * (math.sin(alpha) - math.sin(beta))) / 8
    if abs(tmp) > 1:
        return None
    p = _mod2pi(2 * math.pi - math.acos(tmp))
    t = _mod2pi(alpha - math.atan2(math.cos(alpha) - math.cos(beta), d - math.sin(alpha) + math.sin(beta)) + p / 2)
    q = _mod2pi(alpha - beta - t + p)
    return t, p, q


def _dubins_lrl(alpha: float, beta: float, d: float) -> tuple[float, float, float] | None:
    tmp = (6 - d * d + 2 * math.cos(alpha - beta) + 2 * d * (-math.sin(alpha) + math.sin(beta))) / 8
    if abs(tmp) > 1:
        return None
    p = _mod2pi(2 * math.pi - math.acos(tmp))
    t = _mod2pi(-alpha - math.atan2(math.cos(alpha) - math.cos(beta), d + math.sin(alpha) - math.sin(beta)) + p / 2)
    q = _mod2pi(beta - alpha - t + p)
    return t, p, q


_SOLVERS = {
    "LSL": _dubins_lsl,
    "LSR": _dubins_lsr,
    "RSL": _dubins_rsl,
    "RSR": _dubins_rsr,
    "RLR": _dubins_rlr,
    "LRL": _dubins_lrl,
}


def _dubins_segment(seg_param: float, seg_init: np.ndarray, seg_type: str) -> np.ndarray:
    seg_end = np.array([0.0, 0.0, 0.0])
    if seg_type == "L":
        seg_end[0] = seg_init[0] + math.sin(seg_init[2] + seg_param) - math.sin(seg_init[2])
        seg_end[1] = seg_init[1] - math.cos(seg_init[2] + seg_param) + math.cos(seg_init[2])
        seg_end[2] = seg_init[2] + seg_param
    elif seg_type == "R":
        seg_end[0] = seg_init[0] - math.sin(seg_init[2] - seg_param) + math.sin(seg_init[2])
        seg_end[1] = seg_init[1] + math.cos(seg_init[2] - seg_param) - math.cos(seg_init[2])
        seg_end[2] = seg_init[2] - seg_param
    elif seg_type == "S":
        seg_end[0] = seg_init[0] + math.cos(seg_init[2]) * seg_param
        seg_end[1] = seg_init[1] + math.sin(seg_init[2]) * seg_param
        seg_end[2] = seg_init[2]
    return seg_end


def _sample_path(
    start: Waypoint,
    path_type: str,
    segment_params: tuple[float, float, float],
    turn_radius: float,
    step_size: float,
) -> np.ndarray:
    total_length = sum(segment_params) * turn_radius
    distances = np.arange(0.0, total_length, step_size)
    distances = np.append(distances, total_length)
    points = np.zeros((len(distances), 3))

    initial = np.array([0.0, 0.0, math.radians(_heading_to_standard(start.heading))])
    types = _DIRDATA[path_type]
    mid_1 = _dubins_segment(segment_params[0], initial, types[0])
    mid_2 = _dubins_segment(segment_params[1], mid_1, types[1])

    for index, distance in enumerate(distances):
        tprime = distance / turn_radius
        if tprime < segment_params[0]:
            point = _dubins_segment(tprime, initial, types[0])
        elif tprime < segment_params[0] + segment_params[1]:
            point = _dubins_segment(tprime - segment_params[0], mid_1, types[1])
        else:
            point = _dubins_segment(tprime - segment_params[0] - segment_params[1], mid_2, types[2])

        points[index, 0] = point[0] * turn_radius + start.x
        points[index, 1] = point[1] * turn_radius + start.y
        points[index, 2] = _mod2pi(point[2])

    return points


def shortest_dubins_path(
    start: Waypoint,
    end: Waypoint,
    turn_radius: float,
    step_size: float = 0.1,
) -> DubinsSegment:
    if turn_radius <= 0:
        raise ValueError("turn_radius trebuie sa fie pozitiv.")
    if step_size <= 0:
        raise ValueError("step_size trebuie sa fie pozitiv.")

    psi1 = math.radians(_heading_to_standard(start.heading))
    psi2 = math.radians(_heading_to_standard(end.heading))
    dx = end.x - start.x
    dy = end.y - start.y
    distance = math.hypot(dx, dy)
    d = distance / turn_radius
    theta = _mod2pi(math.atan2(dy, dx))
    alpha = _mod2pi(psi1 - theta)
    beta = _mod2pi(psi2 - theta)

    best_type = None
    best_params = None
    best_cost = math.inf

    for path_type in _PATH_TYPES:
        params = _SOLVERS[path_type](alpha, beta, d)
        if params is None:
            continue
        cost = sum(params)
        if cost < best_cost:
            best_type = path_type
            best_params = params
            best_cost = cost

    if best_type is None or best_params is None:
        raise ValueError("Nu exista o traiectorie Dubins valida pentru aceste puncte.")

    length = best_cost * turn_radius
    points = _sample_path(start, best_type, best_params, turn_radius, step_size)
    return DubinsSegment(
        start=start,
        end=end,
        path_type=best_type,
        length=length,
        turn_radius=turn_radius,
        segment_params=best_params,
        segment_lengths=tuple(value * turn_radius for value in best_params),
        points=points,
    )
