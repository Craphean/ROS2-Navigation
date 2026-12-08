"""Check the actual Noetic launch XML in both CAV modes."""
import argparse
from pathlib import Path
import sys

import yaml

KIT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(KIT / 'hybrid'))
from noetic_team import graph


def args(mode, cloud=False):
    return argparse.Namespace(mode=mode, cloud=cloud, scene=KIT / 'hybrid/example_scene.json',
                              site_reference=None, scan_range=12., manual=False)


def test_all_virtual_graph_uses_single_master_and_native_cloud(tmp_path):
    launch = graph(args('simulation', True), tmp_path)
    assert len(launch.findall('group/node[@type="virtual_robot.py"]')) == 2
    assert len(launch.findall('group/node[@type="slam_gmapping"]')) == 2
    assert launch.find('node[@type="team_world.py"]') is not None
    assert launch.find('node[@type="octomap_server_node"]/remap').attrib['to'] == '/team/points'
    params = yaml.safe_load(launch.find('node[@type="team_gate.py"]/rosparam').text)
    assert params['require_cav'] is False


def test_hybrid_uses_only_one_virtual_robot_and_gated_command(tmp_path, monkeypatch):
    for key, value in dict(WHEELBASE=1, MAX_ANGLE=.4, SPEED=.4, FRONT=1.25,
                           REAR=.35, HALF_WIDTH=.4, STOP_MARGIN=.2).items():
        monkeypatch.setenv(key, str(value))
    launch = graph(args('hybrid'), tmp_path)
    virtual = launch.findall('group/node[@type="virtual_robot.py"]')
    assert len(virtual) == 1
    assert launch.find('group[@ns="robot2"]/node[@type="virtual_robot.py"]') is not None
    for group in launch.findall('group'):
        assert group.find('include/arg[@name="cmd_topic"]').attrib['value'] == 'cav/nav_cmd_vel'
        assert group.find('include/arg[@name="recovery"]').attrib['value'] == 'false'
    assert yaml.safe_load(launch.find('node[@type="team_gate.py"]/rosparam').text)['require_cav']
