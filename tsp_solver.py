import itertools
import math

import numpy as np

from dubins_core import Waypoint, shortest_dubins_path


def build_distance_matrix(waypoints: list[Waypoint], turn_radius: float) -> np.ndarray:
    count = len(waypoints)
    distances = np.zeros((count, count))

    for i, start in enumerate(waypoints):
        for j, end in enumerate(waypoints):
            if i == j:
                continue
            distances[i, j] = shortest_dubins_path(start, end, turn_radius).length

    return distances


def _path_length(order: list[int], distances: np.ndarray) -> float:
    return sum(distances[order[i], order[i + 1]] for i in range(len(order) - 1))


def brute_force_tsp(distances: np.ndarray, start_index: int = 0) -> tuple[list[int], float]:
    indices = [index for index in range(len(distances)) if index != start_index]
    best_order: list[int] | None = None
    best_length = math.inf

    for permutation in itertools.permutations(indices):
        order = [start_index, *permutation]
        length = _path_length(order, distances)
        if length < best_length:
            best_order = order
            best_length = length

    if best_order is None:
        return [start_index], 0.0
    return best_order, best_length


def nearest_neighbor_tsp(distances: np.ndarray, start_index: int = 0) -> tuple[list[int], float]:
    unvisited = set(range(len(distances)))
    unvisited.remove(start_index)
    order = [start_index]
    total_length = 0.0
    current = start_index

    while unvisited:
        next_index = min(unvisited, key=lambda index: distances[current, index])
        total_length += distances[current, next_index]
        order.append(next_index)
        unvisited.remove(next_index)
        current = next_index

    return order, total_length


def solve_tsp(
    waypoints: list[Waypoint],
    turn_radius: float,
    brute_force_limit: int = 8,
) -> tuple[list[int], float, np.ndarray, str]:
    distances = build_distance_matrix(waypoints, turn_radius)

    if len(waypoints) <= brute_force_limit:
        order, total_length = brute_force_tsp(distances)
        method = "brute force"
    else:
        order, total_length = nearest_neighbor_tsp(distances)
        method = "nearest neighbor"

    return order, total_length, distances, method
