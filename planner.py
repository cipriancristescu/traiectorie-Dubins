from dataclasses import dataclass

import numpy as np

from dubins_core import DubinsSegment, Waypoint, shortest_dubins_path
from tsp_solver import solve_tsp


@dataclass(frozen=True)
class PlanResult:
    ordered_waypoints: list[Waypoint]
    order: list[int]
    trajectory_points: np.ndarray
    segments: list[DubinsSegment]
    total_length: float
    estimated_tsp_length: float
    tsp_method: str


def plan_route(
    waypoints: list[Waypoint],
    turn_radius: float,
    step_size: float = 0.1,
) -> PlanResult:
    if len(waypoints) < 2:
        raise ValueError("Sunt necesare cel putin doua waypoint-uri.")

    order, estimated_length, _, method = solve_tsp(waypoints, turn_radius)
    ordered_waypoints = [waypoints[index] for index in order]

    segments: list[DubinsSegment] = []
    all_points: list[np.ndarray] = []
    for index in range(len(ordered_waypoints) - 1):
        segment = shortest_dubins_path(
            ordered_waypoints[index],
            ordered_waypoints[index + 1],
            turn_radius,
            step_size=step_size,
        )
        segments.append(segment)
        # Evitam duplicarea punctului de legatura dintre doua segmente.
        all_points.append(segment.points if index == 0 else segment.points[1:])

    trajectory_points = np.vstack(all_points)
    total_length = sum(segment.length for segment in segments)

    return PlanResult(
        ordered_waypoints=ordered_waypoints,
        order=order,
        trajectory_points=trajectory_points,
        segments=segments,
        total_length=total_length,
        estimated_tsp_length=estimated_length,
        tsp_method=method,
    )
