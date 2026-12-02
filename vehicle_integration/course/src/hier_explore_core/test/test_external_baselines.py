"""Unit tests for faithful external baselines: CURE (T-ASE 2024) and SMMR-MMPF (RA-L 2021)."""

from __future__ import annotations

import math
from types import SimpleNamespace

import numpy as np

from hier_explore_core.external_baselines import (
    CUREBaselinePlanner,
    CUREParams,
    MMPFBaselinePlanner,
    MMPFParams,
)
from hier_explore_core.frontier import FrontierParams, extract_frontiers
from hier_explore_core.occupancy_view import OccupancyView
from hier_explore_core.scheduler import AgentState


def _make_occ(grid: np.ndarray, res: float = 0.05, ox: float = 0.0, oy: float = 0.0) -> OccupancyView:
    msg = SimpleNamespace(
        info=SimpleNamespace(
            width=grid.shape[1],
            height=grid.shape[0],
            resolution=res,
            origin=SimpleNamespace(position=SimpleNamespace(x=ox, y=oy)),
        ),
        data=grid.ravel(),
    )
    return OccupancyView.from_grid(msg)


def _two_wing_grid() -> np.ndarray:
    """20m x 12m grid (0.05m res -> 240 x 400): center explored corridor, left & right unknown wings."""
    g = np.full((240, 400), -1, dtype=np.int8)
    # Outer walls on top & bottom
    g[10:20, 20:380] = 100
    g[220:230, 20:380] = 100
    # Explored middle hall (x in [5m, 15m], y in [2m, 10m])
    g[40:200, 100:300] = 0
    return g


def test_cure_extracts_voronoi_unknown_centroids_and_splits_two_robots():
    g = _two_wing_grid()
    occ = _make_occ(g, res=0.05)
    r1 = AgentState("robot1", x=7.0, y=6.0, yaw=math.pi, idle=True, component_label=occ.component_at_world(7.0, 6.0))
    r2 = AgentState("robot2", x=13.0, y=6.0, yaw=0.0, idle=True, component_label=occ.component_at_world(13.0, 6.0))
    clusters = extract_frontiers(occ, FrontierParams(min_frontier_size=5, min_clearance=0.45))

    planner = CUREBaselinePlanner(CUREParams())
    assignments, viz = planner.select_goals(
        occ,
        [r1, r2],
        {"robot1", "robot2"},
        clusters,
        lambda _x, _y: False,
        [],
        exclusion_radius=1.5,
    )
    assert "robot1" in assignments and "robot2" in assignments
    assert len(viz) >= 2
    g1, g2 = assignments["robot1"], assignments["robot2"]
    # Voronoi partitioning sends robot1 toward the west unknown wing and robot2 toward the east unknown wing
    assert g1.world_x < 7.5
    assert g2.world_x > 12.5
    assert math.hypot(g1.world_x - g2.world_x, g1.world_y - g2.world_y) > 4.0


def test_mmpf_wavefront_potential_separates_two_robots_into_opposite_wings():
    g = _two_wing_grid()
    occ = _make_occ(g, res=0.05)
    r1 = AgentState("robot1", x=9.5, y=6.0, yaw=0.0, idle=True, component_label=occ.component_at_world(9.5, 6.0))
    r2 = AgentState("robot2", x=10.5, y=6.0, yaw=0.0, idle=True, component_label=occ.component_at_world(10.5, 6.0))
    clusters = extract_frontiers(occ, FrontierParams(min_frontier_size=5, min_clearance=0.45))
    assert len(clusters) >= 2

    planner = MMPFBaselinePlanner(MMPFParams())
    assignments = planner.select_goals(
        occ,
        [r1, r2],
        {"robot1", "robot2"},
        clusters,
        [],
        exclusion_radius=1.5,
    )
    assert "robot1" in assignments and "robot2" in assignments
    g1, g2 = assignments["robot1"], assignments["robot2"]
    assert math.hypot(g1.world_x - g2.world_x, g1.world_y - g2.world_y) >= 1.5
    # Verify robot1 (slightly west) and robot2 (slightly east) split across the corridor
    assert g1.world_x < g2.world_x
