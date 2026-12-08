"""Noetic move_base and multi-robot exploration graph."""
from pathlib import Path
from xml.etree.ElementTree import parse

import yaml

from hier_explore_bringup import simulation

ROOT = Path(__file__).resolve().parents[1]


def make_graph(tmp_path, monkeypatch, *argv):
    monkeypatch.setattr(simulation, "render_xacro", lambda source, target, **kwargs: target.touch())
    cli = simulation.parser()
    return simulation.simulation(cli.parse_args(["--world", "mine", *argv]), tmp_path)


def test_full_graph_uses_namespaced_slam_shared_maps_and_octomap(tmp_path, monkeypatch):
    graph = make_graph(tmp_path, monkeypatch, "--robots", "4")
    assert [el.attrib["ns"] for el in graph.findall("group")] == ["robot1", "robot2", "robot3", "robot4"]
    for group in graph.findall("group"):
        params = yaml.safe_load(group.find('node[@pkg="gmapping"]/rosparam').text)
        assert params["map_frame"] == group.attrib["ns"] + "/map"
        assert group.find('include/arg[@name="map_topic"]').attrib["value"] == "shared_map"
        assert group.find('include/arg[@name="teammates"]').attrib["value"] == "true"
    params = yaml.safe_load(graph.find('node[@type="se2_map_merge_node"]/rosparam').text)
    assert params["publish_per_robot_shared_map"] is True
    assert params["relay_namespaced_tf"] is False
    assert params["shared_frames_prefixed"] is True
    assert graph.find('node[@type="octomap_server_node"]/remap').attrib["to"] == "/octomap_cloud_input"


def test_legacy_keeps_local_maps_and_stock_explorers(tmp_path, monkeypatch):
    graph = make_graph(tmp_path, monkeypatch, "--profile", "legacy", "--cloud", "false")
    assert graph.find('node[@pkg="multirobot_map_merge"]') is not None
    assert graph.find('node[@type="coordinator_node"]') is None
    for group in graph.findall("group"):
        assert group.find('node[@pkg="explore_lite"]') is not None
        assert group.find('include/arg[@name="map_topic"]').attrib["value"] == "map"


def test_move_base_layers_read_namespaced_navigation_inputs():
    launch = parse(ROOT / "src/hier_explore_bringup/launch/move_base.launch")
    cfg = yaml.safe_load(launch.find('node/rosparam[@subst_value="true"]').text)
    assert cfg["global_costmap"]["static"]["map_topic"] == "$(arg map_topic)"
    obstacle = cfg["local_costmap"]["obstacles"]
    assert obstacle["scan"]["data_type"] == "LaserScan"
    assert obstacle["points"]["data_type"] == "PointCloud2"
    assert obstacle["teammates"]["topic"] == "teammates_cloud"
    assert obstacle["teammates"]["raytrace_range"] > obstacle["teammates"]["obstacle_range"]
