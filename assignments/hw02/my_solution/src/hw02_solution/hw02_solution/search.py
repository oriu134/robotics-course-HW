"""A* on the collision-checked, Euclidean-weighted PRM."""

from dataclasses import dataclass
import heapq
import math

from .cspace import Point
from .roadmap import Roadmap


@dataclass(frozen=True)
class Route:
    """Store ordered start-to-goal positions and total length in metres."""

    points: tuple[Point, ...]
    length: float


def a_star(graph: Roadmap) -> tuple[int, ...] | None:
    """Search our validated Euclidean PRM; return None for a disconnected goal."""
    start, goal = 0, 1
    heuristic = tuple(math.dist(point, graph.points[goal]) for point in graph.points)
    if not all(math.isfinite(value) for value in heuristic):
        raise ValueError('Roadmap distances must be finite')
    best = {start: 0.0}
    previous: dict[int, int] = {}
    frontier = [(heuristic[start], 0.0, start)]
    while frontier:
        _, travelled, current = heapq.heappop(frontier)
        if travelled != best[current]:
            continue
        if current == goal:
            route = [goal]
            while route[-1] != start:
                route.append(previous[route[-1]])
            return tuple(reversed(route))
        for other, cost in graph.adjacency[current]:
            candidate = travelled + cost
            if candidate < best.get(other, math.inf):
                best[other] = candidate
                previous[other] = current
                heapq.heappush(frontier, (candidate + heuristic[other], candidate, other))
    return None


def plan_route(graph: Roadmap) -> Route | None:
    """Return the complete start-to-goal route; PRM already checked every edge."""
    indices = a_star(graph)
    if indices is None:
        return None
    points = tuple(graph.points[index] for index in indices)
    length = math.fsum(math.dist(first, last) for first, last in zip(points, points[1:]))
    if not math.isfinite(length):
        raise ValueError('Route length must be finite')
    return Route(points, length)
