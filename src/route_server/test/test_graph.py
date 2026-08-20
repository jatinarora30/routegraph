import math

import pytest

from route_server.graph import RouteGraph


@pytest.fixture
def graph(tmp_path):
    filename = tmp_path / 'graph.yaml'
    filename.write_text('''
frame_id: map
nodes:
  A: {x: 0, y: 0}
  B: {x: 1, y: 0}
  C: {x: 2, y: 0}
  D: {x: 0, y: 2}
edges:
  - {from: A, to: B, cost: 1}
  - {from: B, to: C, cost: 1}
  - {from: A, to: C, cost: 3}
''')
    return RouteGraph.from_yaml(str(filename))


def test_dijkstra_selects_lowest_cost_route(graph):
    names, cost = graph.shortest_path('A', 'C')
    assert names == ['A', 'B', 'C']
    assert cost == pytest.approx(2.0)


def test_arbitrary_points_are_snapped(graph):
    names, cost = graph.plan_between_points(0.1, 0.1, 1.9, -0.1)
    assert names == ['A', 'B', 'C']
    assert cost == pytest.approx(2.0)


def test_cost_cannot_be_less_than_euclidean_length(tmp_path):
    filename = tmp_path / 'bad.yaml'
    filename.write_text('''
nodes: {A: {x: 0, y: 0}, B: {x: 2, y: 0}}
edges: [{from: A, to: B, cost: 1}]
''')
    with pytest.raises(ValueError, match='cost must be'):
        RouteGraph.from_yaml(str(filename))
