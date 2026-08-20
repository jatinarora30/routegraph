"""Graph loading, validation, snapping, and Dijkstra search."""

from __future__ import annotations

import heapq
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import yaml


@dataclass(frozen=True)
class RouteNode:
    name: str
    x: float
    y: float
    yaw: float = 0.0


class RouteGraph:
    def __init__(self, frame_id: str, nodes: Dict[str, RouteNode],
                 adjacency: Dict[str, List[Tuple[str, float]]]):
        self.frame_id = frame_id
        self.nodes = nodes
        self.adjacency = adjacency

    @classmethod
    def from_yaml(cls, filename: str) -> 'RouteGraph':
        with Path(filename).open(encoding='utf-8') as stream:
            data = yaml.safe_load(stream)
        if not isinstance(data, dict) or not data.get('nodes'):
            raise ValueError('graph must contain a non-empty nodes mapping')

        nodes: Dict[str, RouteNode] = {}
        for name, pose in data['nodes'].items():
            try:
                nodes[name] = RouteNode(name, float(pose['x']), float(pose['y']),
                                        float(pose.get('yaw', 0.0)))
            except (KeyError, TypeError, ValueError) as error:
                raise ValueError(f'invalid pose for node {name!r}') from error

        adjacency = {name: [] for name in nodes}
        for edge in data.get('edges', []):
            source, target = edge.get('from'), edge.get('to')
            if source not in nodes or target not in nodes:
                raise ValueError(f'edge references unknown node: {source!r} -> {target!r}')
            length = math.hypot(nodes[source].x - nodes[target].x,
                                nodes[source].y - nodes[target].y)
            cost = float(edge.get('cost', length))
            if not math.isfinite(cost) or cost < length - 1e-9:
                raise ValueError(f'edge {source!r} -> {target!r} cost must be >= {length}')
            adjacency[source].append((target, cost))
            if edge.get('bidirectional', True):
                adjacency[target].append((source, cost))
        return cls(str(data.get('frame_id', 'map')), nodes, adjacency)

    def shortest_path(self, start: str, goal: str) -> Optional[Tuple[List[str], float]]:
        queue = [(0.0, start)]
        distance = {start: 0.0}
        previous: Dict[str, str] = {}
        while queue:
            cost, current = heapq.heappop(queue)
            if cost != distance[current]:
                continue
            if current == goal:
                path = [goal]
                while path[-1] != start:
                    path.append(previous[path[-1]])
                path.reverse()
                return path, cost
            for neighbor, edge_cost in self.adjacency[current]:
                candidate = cost + edge_cost
                if candidate < distance.get(neighbor, math.inf):
                    distance[neighbor] = candidate
                    previous[neighbor] = current
                    heapq.heappush(queue, (candidate, neighbor))
        return None

    def plan_between_points(self, start_x: float, start_y: float,
                            goal_x: float, goal_y: float) -> Optional[Tuple[List[str], float]]:
        """Choose the closest mutually reachable node pair, then return its route."""
        starts = sorted(self.nodes, key=lambda n: math.hypot(
            start_x - self.nodes[n].x, start_y - self.nodes[n].y))
        goals = sorted(self.nodes, key=lambda n: math.hypot(
            goal_x - self.nodes[n].x, goal_y - self.nodes[n].y))
        best = None
        for start in starts:
            start_snap = math.hypot(start_x - self.nodes[start].x,
                                    start_y - self.nodes[start].y)
            for goal in goals:
                found = self.shortest_path(start, goal)
                if found is None:
                    continue
                goal_snap = math.hypot(goal_x - self.nodes[goal].x,
                                       goal_y - self.nodes[goal].y)
                score = start_snap + goal_snap
                candidate = (score, found[1], found[0])
                if best is None or candidate < best:
                    best = candidate
        return None if best is None else (best[2], best[1])
