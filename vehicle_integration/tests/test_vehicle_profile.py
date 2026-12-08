import math
from pathlib import Path
import sys

KIT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(KIT / 'hybrid'))
from noetic_team import vehicle_profile


def test_vehicle_footprint_and_keepout_constrain_ackermann_navigation():
    dimensions = dict(wheelbase=1., max_angle=.4, max_speed=.4, front=1.25,
                      rear=.35, half_width=.4, stop_margin=.30)
    cfg = vehicle_profile(dimensions, True)
    assert cfg['global_costmap']['footprint'][0] == [1.25, .4]
    assert cfg['global_costmap']['footprint_padding'] == .30
    assert cfg['local_costmap']['site']['map_topic'] == 'navigation_map'
    assert cfg['TebLocalPlannerROS']['min_turning_radius'] == 1. / math.tan(.4)
    assert cfg['TebLocalPlannerROS']['allow_init_with_backwards_motion'] is False
