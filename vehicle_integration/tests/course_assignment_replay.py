"""Feed synthetic laser observations to the actual course ownership/tour routines."""
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'course/scripts'))
from exploration_3d import AgentState, OccupancyView, TourParams, assign_ownership, build_local_tour
from test_hybrid_exchange import HYBRID, scan_to_local_grid
from sim_core import Lidar, Scene, Simulator, Vehicle
from world_core import ROBOTS, fuse


def main():
    agents, observations = [], []
    for robot in ROBOTS:
        scene = Scene.read(HYBRID/'example_scene.json', robot)
        model = Simulator(scene, Vehicle(), 100.)
        observations.append(scan_to_local_grid(model, Lidar(scene, .35, 6.)))
        agents.append(AgentState(robot, *model.world_pose(), idle=True))
    grid = fuse(observations)
    view = OccupancyView.from_numpy(grid.data, *grid.origin[:2], grid.resolution)
    # Test fixture picks boundary cells from actual rays. The full ROS node also
    # clusters and scores these boundaries before calling the routines below.
    unknown = np.pad(view.is_unknown, 1, constant_values=True)
    edge = (unknown[:-2,1:-1] | unknown[2:,1:-1] | unknown[1:-1,:-2] | unknown[1:-1,2:])
    candidates = []
    for r,c in zip(*np.nonzero(edge & view.is_free)):
        x,y = view.cell_to_world(r,c)
        if view.clearance_at_world(x,y) < .7:
            continue
        candidates.append(SimpleNamespace(x=x,y=y,total_gain=1.,component_label=view.component_at_world(x,y)))
    for a in agents:
        a.component_label = view.component_at_world(a.x, a.y)
    owners = assign_ownership(agents, candidates, 6.)
    goals = {}
    for a in agents:
        own = [c for c,o in zip(candidates,owners) if o.owner == a.namespace and o.pool == 'local']
        tour = build_local_tour(own, (a.x,a.y), TourParams())
        assert tour, f'No reachable local candidate for {a.namespace}'
        goals[a.namespace] = (round(float(tour[0].x),2), round(float(tour[0].y),2))
    assert goals['robot1'] != goals['robot2']
    print(f'{len(candidates)} observed boundary cells; first goals from course allocation: {goals}')


if __name__ == '__main__':
    main()
