"""Check shortest paths and bounded no-path results on Euclidean graphs."""

import math

from hw02_solution import search
from hw02_solution.roadmap import Roadmap


def make_graph(points, pairs):
    adjacency = [[] for _ in points]
    for first, last in pairs:
        cost = math.dist(points[first], points[last])
        adjacency[first].append((last, cost))
        adjacency[last].append((first, cost))
    return Roadmap(tuple(points), tuple(tuple(edges) for edges in adjacency), 0, len(pairs))


def test_astar_returns_the_shortest_complete_chain():
    points = ((1.5, 1.5), (5.5, 1.5), (3.5, 3.5), (2.5, 1.5), (4.5, 1.5))
    graph = make_graph(points, ((0, 2), (2, 1), (0, 3), (3, 4), (4, 1)))
    assert search.a_star(graph) == (0, 3, 4, 1)
    result = search.plan_route(graph)
    assert result is not None
    assert result.points == tuple(points[index] for index in (0, 3, 4, 1))
    assert result.length == 4.0
    for first, last in zip(result.points, result.points[1:]):
        a, b = points.index(first), points.index(last)
        assert any(other == b for other, _ in graph.adjacency[a])


def test_disconnected_graph_does_not_return_a_partial_route():
    graph = make_graph(((1.5, 1.5), (5.5, 1.5)), ())
    assert search.a_star(graph) is None
    assert search.plan_route(graph) is None


def test_coincident_endpoints_have_zero_length():
    point = (1.5, 1.5)
    graph = make_graph((point, point), ((0, 1),))
    result = search.plan_route(graph)
    assert result is not None and result.points == (point, point)
    assert result.length == 0.0
