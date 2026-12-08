#!/usr/bin/env python3
"""Run CMU M-TARE with two native Noetic masters and a scoped FKIE exchange."""

from __future__ import annotations

import argparse
import concurrent.futures
import csv
import json
import math
import os
import signal
import tempfile
import xml.etree.ElementTree as ET

import yaml
import subprocess
import sys
import time
from pathlib import Path
from typing import Dict, List, Tuple

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "src" / "hier_explore_bringup"))
sys.path.insert(0, str(REPO_ROOT / "src" / "hier_explore_bench"))

from hier_explore_bringup.worlds import sample_spawn_poses

WORLD_TO_MTARE_SCENARIO = {
    "cmu_indoor": ("indoor", "03021000"),
    "cmu_tunnel": ("tunnel", "00021000"),
}


def robot_launch(system_launch, target, scenario, test_id, robot_id, spawn, discovery_port, speed,
                 sync_topics):
    launch = ET.Element("launch")
    included = ET.SubElement(launch, "include", file=str(system_launch))
    args = dict(world_name=scenario, robot_id=robot_id, rviz="false", gazebo_gui="false",
                vis_tools="false", vehicleX=spawn[0], vehicleY=spawn[1], vehicleYaw=spawn[2])
    for name, value in args.items():
        ET.SubElement(included, "arg", name=name, value=str(value))
    planner = ET.SubElement(launch, "include",
                           file=f"$(find tare_planner)/launch/explore_{scenario}.launch")
    for name, value in dict(robot_id=robot_id, robot_num=2, test_id=test_id, rviz="false").items():
        ET.SubElement(planner, "arg", name=name, value=str(value))
    ET.SubElement(launch, "param", name="/sensor_coverage_planner/tare_planner_node/kRobotSpeed",
                  value=str(speed))
    sync = ET.SubElement(launch, "node", pkg="fkie_master_sync", type="master_sync", name="master_sync")
    ET.SubElement(sync, "rosparam").text = yaml.safe_dump({
        "sync_topics": sync_topics, "ignore_services": ["*"],
    })
    discovery = ET.SubElement(launch, "node", pkg="fkie_master_discovery", type="master_discovery",
                              name="master_discovery")
    ET.SubElement(discovery, "rosparam").text = yaml.safe_dump({
        "mcast_port": discovery_port, "heartbeat_hz": 1.0,
    })
    ET.ElementTree(launch).write(str(target), encoding="utf-8")


def stop_group(process):
    if process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=15)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()


def run_native(slot, scenario, test_id, spawns, run_dir, gt, max_sim_sec, max_speed, base_cpu):
    simulator = Path(subprocess.check_output(["rospack", "find", "vehicle_simulator"], text=True).strip())
    planner = Path(subprocess.check_output(["rospack", "find", "tare_planner"], text=True).strip())
    upstream = (simulator / "launch/system.launch").read_text()
    # The upstream launch loads local-planner settings through the include
    # containing goalY. Keep the speed arguments adjacent to that setting.
    anchor = '<arg name="goalY" value="$(arg vehicleY)"/>'
    if anchor not in upstream:
        raise ValueError("The installed AEDE system.launch lacks the expected vehicle waypoint include")
    matched = upstream.replace(anchor, anchor + f'\n    <arg name="maxSpeed" value="{max_speed}"/>'
                               + f'\n    <arg name="autonomySpeed" value="{max_speed}"/>', 1)
    bridge = yaml.safe_load((planner / "config/bridge.yaml").read_text())
    sync = [row["topic"] for row in bridge["topics"]
            if row["topic"].split("/")[1] in {"wheeled0", "wheeled1"}]
    if not sync:
        raise ValueError("The installed planner config lacks team communication topics")
    prefix = []
    if base_cpu is not None:
        cpus = sorted(os.sched_getaffinity(0))[base_cpu + slot * 4:base_cpu + (slot + 1) * 4]
        if len(cpus) < 4:
            raise ValueError("Four allowed CPUs per concurrent M-TARE run are required")
        prefix = ["taskset", "-c", ",".join(map(str, cpus))]
    children = []
    recorders = []
    from contextlib import ExitStack
    with tempfile.TemporaryDirectory(prefix="mtare-noetic-") as directory, ExitStack() as logs:
        runtime = Path(directory)
        launch_base = runtime / "system_matched.launch"
        launch_base.write_text(matched)
        try:
            for robot_id, spawn in enumerate(spawns):
                ros_port = 12611 + slot * 2 + robot_id
                gz_port = 13645 + slot * 2 + robot_id
                env = dict(os.environ, ROS_MASTER_URI=f"http://127.0.0.1:{ros_port}",
                           ROS_IP="127.0.0.1", GAZEBO_MASTER_URI=f"http://127.0.0.1:{gz_port}",
                           ROS_LOG_DIR=str(runtime / f"ros_{robot_id}"))
                env.pop("ROS_HOSTNAME", None)
                target = runtime / f"robot_{robot_id}.launch"
                robot_launch(launch_base, target, scenario, test_id, robot_id, spawn,
                             14511 + slot, max_speed, sync)
                simulation_log = logs.enter_context((run_dir / f"robot_{robot_id}_sim.log").open("w"))
                children.append(subprocess.Popen(prefix + ["roslaunch", str(target)], env=env,
                                                 stdout=simulation_log, stderr=subprocess.STDOUT,
                                                 start_new_session=True))
                recorder_log = logs.enter_context((run_dir / f"robot_{robot_id}_rec.log").open("w"))
                recorder = [sys.executable, str(REPO_ROOT / "scripts/mtare_recorder_node.py"),
                            "--robot-id", str(robot_id), "--out-dir", str(run_dir), "--gt-2d",
                            str(gt), "--max-sim-sec", str(max_sim_sec)]
                recorders.append(subprocess.Popen(recorder, env=env, stdout=recorder_log,
                                                  stderr=subprocess.STDOUT, start_new_session=True))
            deadline = time.monotonic() + max_sim_sec * 4 + 240
            while any(proc.poll() is None for proc in recorders):
                if any(proc.poll() is not None for proc in children):
                    raise RuntimeError("M-TARE ROS launch exited. See the per-robot simulation logs.")
                if time.monotonic() >= deadline:
                    raise TimeoutError("M-TARE recorder exceeded the trial wall-clock timeout")
                time.sleep(.2)
            if any(proc.returncode != 0 for proc in recorders):
                raise RuntimeError("M-TARE recorder failed. See the per-robot recorder logs.")
        finally:
            for process in [*recorders, *children]:
                stop_group(process)


def _merge_mtare_run(run_dir: Path, max_sim_sec: int) -> bool:
    import numpy as np
    from hier_explore_bench.pcd_io import voxel_downsample, write_pcd

    m0_path = run_dir / "robot_0_meta.json"
    m1_path = run_dir / "robot_1_meta.json"
    g0_path = run_dir / "robot_0_maps.npz"
    g1_path = run_dir / "robot_1_maps.npz"
    if not (m0_path.is_file() and m1_path.is_file() and g0_path.is_file() and g1_path.is_file()):
        return False

    m0 = json.loads(m0_path.read_text(encoding="utf-8"))
    m1 = json.loads(m1_path.read_text(encoding="utf-8"))
    g0 = np.load(g0_path)
    g1 = np.load(g1_path)

    res = float(g0["resolution"])
    origin_x = float(g0["origin_x"])
    origin_y = float(g0["origin_y"])

    free_u = (g0["free_map"] > 0) | (g1["free_map"] > 0)
    occ_u = (g0["occ_map"] > 0) | (g1["occ_map"] > 0)
    grid = np.full(free_u.shape, -1, dtype=np.int8)
    grid[free_u] = 0
    grid[occ_u] = 100
    np.savez_compressed(
        run_dir / "map_final.npz",
        grid=grid,
        origin_x=origin_x,
        origin_y=origin_y,
        resolution=res,
    )

    # Exact multi-robot union explored area time series from per-cell first_seen timestamps
    first_seen_u = np.minimum(g0["first_seen"], g1["first_seen"])
    valid_free = free_u & (~occ_u)
    fs_vals = first_seen_u[valid_free]
    dur = max(float(m0.get("duration_sim_s", 0.0)), float(m1.get("duration_sim_s", 0.0)), 1.0)
    max_t = int(min(max_sim_sec, max(1, round(dur))))

    proc_res_path = run_dir / "proc_resources.json"
    proc_res = json.loads(proc_res_path.read_text(encoding="utf-8")) if proc_res_path.is_file() else {}
    cpu_samples = np.asarray(proc_res.get("cpu_samples", []), dtype=np.float64)
    ram_samples = np.asarray(proc_res.get("ram_samples", []), dtype=np.float64)
    rt_all = np.asarray(list(m0.get("runtime_ms", [])) + list(m1.get("runtime_ms", [])), dtype=np.float64)
    total_comms_bytes = int(m0.get("comms_bytes", 0)) + int(m1.get("comms_bytes", 0))
    avg_kbps = float(total_comms_bytes / 1024.0 / dur)

    with (run_dir / "timeseries.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(
            [
                "sim_time_s",
                "explored_area_m2",
                "occupied_voxels_3d",
                "cycle_time_ms",
                "cpu_percent",
                "ram_mb",
                "comms_kbps",
                "converged",
            ]
        )
        cyc_med = float(np.median(rt_all)) if len(rt_all) else 0.0
        cpu_m = float(np.mean(cpu_samples)) if len(cpu_samples) else 0.0
        ram_m = float(np.mean(ram_samples)) if len(ram_samples) else 0.0
        for sec in range(0, max_t + 1):
            area_t = float(np.sum(fs_vals <= float(sec))) * (res ** 2)
            w.writerow([sec, round(area_t, 3), 0, round(cyc_med, 2), round(cpu_m, 2), round(ram_m, 2), round(avg_kbps, 2), 0])

    # Union 3D cloud
    pts_list = []
    for arr in (g0["points"], g1["points"]):
        if arr.size:
            pts_list.append(arr.reshape(-1, 3))
    if pts_list:
        pts_u = voxel_downsample(np.vstack(pts_list).astype(np.float32), 0.05)
        write_pcd(run_dir / "cloud_final.pcd", pts_u, binary=True)

    # Trajectories + inter-robot distance/collisions
    t0 = m0.get("traj", [])
    t1 = m1.get("traj", [])
    (run_dir / "trajectories.json").write_text(
        json.dumps(
            {
                "estimated": {"robot1": t0, "robot2": t1},
                "ground_truth": {"robot1": t0, "robot2": t1},  # M-TARE uses exact Gazebo state_estimation
            }
        ),
        encoding="utf-8",
    )

    min_d = float("inf")
    collisions = 0
    in_coll = False
    n_pair = min(len(t0), len(t1))
    for i in range(n_pair):
        d = math.hypot(t0[i][0] - t1[i][0], t0[i][1] - t1[i][1])
        min_d = min(min_d, d)
        if d < 0.34:
            if not in_coll:
                collisions += 1
                in_coll = True
        else:
            in_coll = False

    resources = {
        "converged": False,
        "duration_sim_s": round(dur, 2),
        "cpu_mean_pct": float(np.mean(cpu_samples)) if len(cpu_samples) else 0.0,
        "cpu_peak_pct": float(np.max(cpu_samples)) if len(cpu_samples) else 0.0,
        "ram_peak_mb": float(np.max(ram_samples)) if len(ram_samples) else 0.0,
        "cycle_ms_p50": float(np.percentile(rt_all, 50)) if len(rt_all) else float("nan"),
        "cycle_ms_p95": float(np.percentile(rt_all, 95)) if len(rt_all) else float("nan"),
        "cycle_ms_max": float(np.max(rt_all)) if len(rt_all) else float("nan"),
        "comms_avg_kbps": avg_kbps,
        "min_inter_robot_dist_m": min_d if math.isfinite(min_d) else float("nan"),
        "inter_robot_collisions": int(collisions),
    }
    (run_dir / "resources.json").write_text(json.dumps(resources, indent=2), encoding="utf-8")
    return True


def run_one(
    slot: int, world: str, seed: int, max_sim_sec: int, out_root: Path, base_cpu: int, max_speed: float = 0.5
) -> Tuple[str, bool, str]:
    scenario, test_id = WORLD_TO_MTARE_SCENARIO[world]
    run_dir = out_root / world / f"seed_{seed}"
    mp = run_dir / "metrics.json"
    if mp.is_file():
        try:
            d = json.loads(mp.read_text(encoding="utf-8"))
            if float(d.get("final_area_m2", 0.0)) > 10.0:
                return f"{world}/seed_{seed}", True, f"SKIP area={d['final_area_m2']:.1f}m2"
        except Exception:
            pass

    run_dir.mkdir(parents=True, exist_ok=True)
    spawns = [(p.x, p.y, p.yaw) for p in sample_spawn_poses(world, num_robots=2, spawn_seed=seed)]
    t0 = time.monotonic()
    gt = REPO_ROOT / "maps" / "gt" / world
    if not (gt / "gt_2d.npz").is_file():
        raise FileNotFoundError(gt / "gt_2d.npz")
    run_native(slot, scenario, test_id, spawns, run_dir, gt / "gt_2d.npz",
               max_sim_sec, max_speed, base_cpu)
    if not _merge_mtare_run(run_dir, max_sim_sec):
        return f"{world}/seed_{seed}", False, "Recorder outputs missing"
    from hier_explore_bench.eval_metrics import evaluate_run_directory
    report = evaluate_run_directory(run_dir, gt, max_time_s=max_sim_sec)
    mp.write_text(json.dumps(report, indent=2), encoding="utf-8")

    if mp.is_file():
        d = json.loads(mp.read_text(encoding="utf-8"))
        return (
            f"{world}/seed_{seed}",
            float(d.get("final_area_m2", 0.0)) > 10.0,
            f"area={d.get('final_area_m2',0):.1f}m2 comp15={d.get('completeness_15cm',0)*100:.1f}% "
            f"cd={d.get('chamfer_l1_m',0):.3f}m cpu={d.get('cpu_mean_pct',0):.1f}% p95={d.get('cycle_ms_p95',0):.1f}ms ({time.monotonic()-t0:.0f}s)",
        )
    return f"{world}/seed_{seed}", False, f"EVAL_FAIL ({time.monotonic()-t0:.0f}s)"


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--worlds", nargs="+", default=["cmu_indoor", "cmu_tunnel"])
    ap.add_argument("--seeds", nargs="+", type=int, default=[0, 1, 2, 3, 4])
    ap.add_argument("--max-sim-sec", type=int, default=180)
    ap.add_argument("--max-speed", type=float, default=0.5, help="Max linear speed (m/s) matched to TB3 (0.5 m/s).")
    ap.add_argument("--base-cpu", type=int, help="Starting index in the permitted CPU list")
    ap.add_argument("--jobs", type=int, default=1)
    ap.add_argument("--out-dir", default=str(REPO_ROOT / "benchmark_results" / "m5_paper" / "mtare"))
    ap.add_argument("--merge-only", default="", help="Internal: merge robot_0/robot_1 artifacts in one run dir.")
    args = ap.parse_args()

    if args.merge_only:
        ok = _merge_mtare_run(Path(args.merge_only), args.max_sim_sec)
        sys.exit(0 if ok else 1)

    out_root = Path(args.out_dir)
    jobs = [(w, s) for w in args.worlds for s in args.seeds]
    print(
        f"[mtare_bench] Launching {len(jobs)} 4-core M-TARE runs (max_speed={args.max_speed:.2f} m/s) starting at CPU {args.base_cpu}...",
        flush=True,
    )

    ok_cnt = 0
    with concurrent.futures.ThreadPoolExecutor(max_workers=args.jobs) as ex:
        futs = [
            ex.submit(run_one, idx, w, s, args.max_sim_sec, out_root, args.base_cpu, args.max_speed)
            for idx, (w, s) in enumerate(jobs)
        ]
        for f in concurrent.futures.as_completed(futs):
            name, ok, msg = f.result()
            if ok:
                ok_cnt += 1
            print(f"[mtare_bench] {'OK' if ok else 'FAIL'} {name}: {msg}", flush=True)
    print(f"[mtare_bench] FINISHED! {ok_cnt}/{len(jobs)} succeeded.", flush=True)
    if ok_cnt != len(jobs):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
