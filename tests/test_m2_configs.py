"""Noetic simulation model and odometry configuration."""
from pathlib import Path
import subprocess
from xml.etree.ElementTree import fromstring

import pytest
import yaml

REPO = Path(__file__).resolve().parents[1]
MODEL = REPO / "src/hier_explore_bringup/launch/mobile_base.sdf.xacro"


@pytest.mark.parametrize("ekf, source, topic", [(True, "encoder", "wheel_odom"), (False, "world", "world_odom")])
def test_robot_has_noetic_odometry_and_reusable_frame_names(ekf, source, topic):
    xacro = pytest.importorskip("xacro")
    if "roslaunch" in xacro.eval_extension.__code__.co_names:
        pytest.importorskip("roslaunch")
    model = fromstring(xacro.process_file(str(MODEL), mappings={
        "robot": "robot3", "ekf": str(ekf).lower(), "cloud": "true",
    }).toxml())
    drive = model.find('.//plugin[@name="drive"]')
    assert drive.attrib["filename"] == "libgazebo_ros_diff_drive.so"
    assert drive.findtext("odometrySource") == source
    assert drive.findtext("odometryTopic") == topic
    assert drive.findtext("publishOdomTF") == "false"
    assert drive.findtext("odometryFrame") == "robot3/odom"
    assert bool(model.findall('.//plugin[@name="imu"]')) is ekf


def test_ekf_odom_yaml_is_noetic_flat_config():
    cfg = yaml.safe_load((REPO / "config/ekf_odom.yaml").read_text())
    assert cfg["two_d_mode"] is True
    assert cfg["odom0"] == "wheel_odom"
    assert cfg["imu0"] == "imu"
    assert len(cfg["odom0_config"]) == 15
    assert len(cfg["imu0_config"]) == 15
    assert len(cfg["process_noise_covariance"]) == 225


def test_se2_map_merge_config():
    cfg = yaml.safe_load((REPO / "config/se2_map_merge_params.yaml").read_text())
    assert cfg["enable_online_alignment"]
    assert cfg["enable_phase_corr"]
    assert cfg["enable_degeneracy_gate"]
    assert cfg["tf_broadcast_rate"] >= 10
    assert cfg["output_resolution"] > 0


def test_shell_entrypoints_parse():
    for script in [*REPO.glob("scripts/*.sh"), *REPO.glob("vehicle_integration/**/*.sh"), REPO / "console/run.sh"]:
        subprocess.run(["bash", "-n", str(script)], check=True)
