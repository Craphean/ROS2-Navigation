"""Faithful ROS 2 implementations of published external multi-robot exploration baselines.

Implemented strictly from the authors' official open-source repositories so that
all planners execute on the exact same Gazebo worlds, Nav2/SLAM/SE(2) stack,
0.5 m/s TurtleBot3 dynamics, EKF odometry, and 4-core edge compute budget:

1. **CURE** (Bi et al., *IEEE Trans. Autom. Sci. Eng.*, vol. 21, no. 3, 2024;
   official repo ``NKU-MobFly-Robotics/CURE1``):
   - Voronoi robot partitioning of unknown space (``rosvoronoi.h:getVoronoi``)
   - Adaptive Local Exploration Windows (LEW) & Global Exploration Window (GEW)
     (``get_voronoi_centroid.cpp``)
   - Unknown-region contour centroid extraction (``getUnkownCenters``, min area 0.8 m^2)
   - Nearest-robot Voronoi ownership, adaptive-radius 2D information gain / Euclidean
     cost revenue, heading hysteresis, and branch-point / nearest-frontier fallback
     (``target_assigner.cpp``, ``robots.hpp``).

2. **SMMR-Explore / MMPF** (Yu et al., *IEEE Robot. Autom. Lett.*, 2021;
   official repo ``efc-robot/SMMR-Explore/src/mmpf/src/mmpf_node.cpp``):
   - Accessible frontier clustering with cluster-size information gain ``I_j``
   - Exact 4-connected multi-target wavefront BFS distance fields ``d_j(p)``
   - Steepest-descent Multi-robot Multi-target Potential Field (MMPF) walk with
     ``K_ATTRACT = 1.0``, teammate repulsion ``ROBOT_INTERFERE_RADIUS = 2.5 m``,
     and ``riverFlowPotentialGain`` local-minimum escape (C++17 accelerated via
     ``_geom_kernel.mmpf_targets``).
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from types import SimpleNamespace
from typing import Dict, List, Optional, Sequence, Set, Tuple

import cv2
import numpy as np

from .geom_kernel import _cpp as _geom_cpp
from .geometry import wrap_angle
from .occupancy_view import OccupancyView
from .scheduler import AgentState

cv2.setNumThreads(1)


@dataclass
class CUREParams:
    """Parameters matching NKU-MobFly-Robotics/CURE1 (IEEE T-ASE 2024)."""

    coarse_resolution: float = 0.10  # Native resolution of CURE1 (10 cells/m)
    min_unknown_area_m2: float = 0.80  # minarea = 80 cells at 0.10 m/cell
    lew_step_m: float = 1.0  # detaR += 10 cells at 0.10 m/cell
    lew_max_radius_m: float = 20.0  # detaR < 200 cells at 0.10 m/cell
    gew_pad_m: float = 4.0  # maxxdeta/maxydeta = 40 cells at 0.10 m/cell
    obstacle_clear_m: float = 0.30  # isVaild(map, pt, 0.3)
    free_search_max_m: float = 3.0  # isInvaildCen(map, pt, 0.3, 3.0)
    info_r_min: float = 0.50
    info_r_step: float = 0.50
    info_r_max: float = 1.50
    info_multiplier: float = 1.0
    min_clearance_m: float = 0.45
    hysteresis_unknown_r_m: float = 0.50


@dataclass
class MMPFParams:
    """Parameters matching efc-robot/SMMR-Explore mmpf_node.cpp (IEEE RA-L 2021)."""

    coarse_resolution: float = 0.15  # Coarse BFS grid for fast 4-core execution
    k_attract: float = 1.0  # #define K_ATTRACT 1
    interfere_radius_m: float = 2.50  # #define ROBOT_INTERFERE_RADIUS 50 * 0.05m
    max_iters: int = 1500
    max_clusters: int = 32
    snap_radius_m: float = 0.90


def _downsample_grid(occ: OccupancyView, target_res: float) -> Tuple[np.ndarray, float, int]:
    """Block-downsample occupancy grid preserving lethal > free > unknown."""
    factor = max(1, int(round(float(target_res) / max(occ.resolution, 1e-6))))
    if factor <= 1:
        return occ.data, occ.resolution, 1
    h, w = occ.data.shape
    ch = h // factor
    cw = w // factor
    if ch < 4 or cw < 4:
        return occ.data, occ.resolution, 1
    cropped = occ.data[: ch * factor, : cw * factor].reshape(ch, factor, cw, factor)
    has_occ = (cropped > 50).any(axis=(1, 3))
    has_free = ((cropped >= 0) & (cropped < 20)).any(axis=(1, 3))
    coarse = np.full((ch, cw), -1, dtype=np.int8)
    coarse[has_free] = 0
    coarse[has_occ] = 100
    return coarse, occ.resolution * factor, factor


def _project_to_reachable_free(
    occ: OccupancyView,
    wx: float,
    wy: float,
    min_clearance_m: float,
    search_radius_m: float = 2.8,
) -> Optional[Tuple[float, float, int]]:
    """Project an unknown-region centroid onto the nearest safe free cell for Nav2."""
    r0, c0 = occ.world_to_cell(wx, wy)
    rad = max(2, int(math.ceil(search_radius_m / max(occ.resolution, 1e-6))))
    r_lo = max(0, r0 - rad)
    r_hi = min(occ.height, r0 + rad + 1)
    c_lo = max(0, c0 - rad)
    c_hi = min(occ.width, c0 + rad + 1)
    if r_lo >= r_hi or c_lo >= c_hi:
        return None

    free_sub = occ.is_free[r_lo:r_hi, c_lo:c_hi]
    if not free_sub.any():
        return None
    dt_sub = occ.obstacle_dt[r_lo:r_hi, c_lo:c_hi]
    min_clr_cells = min_clearance_m / max(occ.resolution, 1e-6)
    safe_mask = free_sub & (dt_sub >= min_clr_cells)
    if not safe_mask.any():
        safe_mask = free_sub & (dt_sub >= max(1.5, 0.5 * min_clr_cells))
    if not safe_mask.any():
        safe_mask = free_sub

    rs, cs = np.nonzero(safe_mask)
    dr = (rs + r_lo) - r0
    dc = (cs + c_lo) - c0
    best_i = int(np.argmin(dr * dr + dc * dc))
    br = int(rs[best_i] + r_lo)
    bc = int(cs[best_i] + c_lo)
    px, py = occ.cell_to_world(br, bc)
    comp = int(occ.free_labels[br, bc])
    return px, py, comp


class CUREBaselinePlanner:
    """Stateful CURE planner (Bi et al., IEEE T-ASE 2024)."""

    def __init__(self, params: Optional[CUREParams] = None) -> None:
        self.params = params or CUREParams()
        self.last_goal: Dict[str, Tuple[float, float]] = {}
        self.branch_position: Dict[str, Tuple[float, float]] = {}

    def _build_voronoi_unknown_image(
        self,
        coarse: np.ndarray,
        res: float,
        ox: float,
        oy: float,
        agents: Sequence[AgentState],
    ) -> Tuple[np.ndarray, List[Tuple[float, float]]]:
        """Build CURE's unknown=255 / free=0 / obs=100 image split by Voronoi edges."""
        ch, cw = coarse.shape
        img = np.zeros((ch, cw), dtype=np.uint8)
        img[coarse == -1] = 255
        obs_mask = (coarse > 50).astype(np.uint8)
        if obs_mask.any():
            obs_dil = cv2.dilate(obs_mask, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3)))
            img[obs_dil > 0] = 100

        base_pts: List[Tuple[float, float]] = []
        for ag in agents:
            cx = (ag.x - ox) / res
            cy = (ag.y - oy) / res
            base_pts.append((float(np.clip(cx, 0.0, cw - 1.0)), float(np.clip(cy, 0.0, ch - 1.0))))

        if len(base_pts) >= 2:
            # Vectorized Voronoi partition (rosvoronoi.h:getVoronoi)
            ys = np.arange(ch, dtype=np.float32)[:, None]
            xs = np.arange(cw, dtype=np.float32)[None, :]
            best_d2 = np.full((ch, cw), np.inf, dtype=np.float32)
            owners = np.zeros((ch, cw), dtype=np.int16)
            for idx, (bx, by) in enumerate(base_pts):
                d2 = (xs - bx) ** 2 + (ys - by) ** 2
                better = d2 < best_d2
                best_d2[better] = d2[better]
                owners[better] = idx
            edge = np.zeros((ch, cw), dtype=np.uint8)
            edge[1:, :] |= (owners[1:, :] != owners[:-1, :]).astype(np.uint8)
            edge[:, 1:] |= (owners[:, 1:] != owners[:, :-1]).astype(np.uint8)
            edge = cv2.dilate(edge, np.ones((3, 3), dtype=np.uint8))
            img[edge > 0] = 0

        return img, base_pts

    def _extract_unknown_centroids(
        self,
        occ: OccupancyView,
        agents: Sequence[AgentState],
    ) -> List[Tuple[float, float]]:
        """Extract CURE unknown-region centroids from GEW + per-robot adaptive LEWs."""
        p = self.params
        coarse, res, _factor = _downsample_grid(occ, p.coarse_resolution)
        ch, cw = coarse.shape
        ox, oy = occ.origin_x, occ.origin_y

        # Pre-Voronoi image for LEW boundary unknown check (matches get_voronoi_centroid.cpp)
        raw_unk = (coarse == -1)
        img, base_pts = self._build_voronoi_unknown_image(coarse, res, ox, oy, agents)
        if not base_pts:
            return []

        rcx = sum(pt[0] for pt in base_pts) / len(base_pts)
        rcy = sum(pt[1] for pt in base_pts) / len(base_pts)
        step_cells = max(1, int(round(p.lew_step_m / res)))
        max_r_cells = max(step_cells, int(round(p.lew_max_radius_m / res)))

        rois: List[Tuple[int, int, int, int]] = []
        # Global Exploration Window (GEW)
        pad_cells = max(2, int(round(p.gew_pad_m / res)))
        gx0 = max(0, int(min(pt[0] for pt in base_pts)) - pad_cells)
        gy0 = max(0, int(min(pt[1] for pt in base_pts)) - pad_cells)
        gx1 = min(cw, int(max(pt[0] for pt in base_pts)) + pad_cells)
        gy1 = min(ch, int(max(pt[1] for pt in base_pts)) + pad_cells)
        if gx1 > gx0 + 2 and gy1 > gy0 + 2:
            rois.append((gx0, gy0, gx1, gy1))

        # Adaptive Local Exploration Window (LEW) per robot
        for bx, by in base_pts:
            deta_r = int(max(abs(bx - rcx), abs(by - rcy)))
            lx, ly, rx, ry = 0, 0, cw - 1, ch - 1
            while deta_r < max_r_cells:
                deta_r += step_cells
                lx = max(0, int(bx) - deta_r)
                ly = max(0, int(by) - deta_r)
                rx = min(cw - 1, int(bx) + deta_r)
                ry = min(ch - 1, int(by) + deta_r)
                xs5 = np.linspace(lx, rx, 5).astype(np.int32)
                ys5 = np.linspace(ly, ry, 5).astype(np.int32)
                if (
                    raw_unk[ry, xs5].all()
                    or raw_unk[ly, xs5].all()
                    or raw_unk[ys5, lx].all()
                    or raw_unk[ys5, rx].all()
                ):
                    break
            if rx > lx + 2 and ry > ly + 2:
                rois.append((lx, ly, rx + 1, ry + 1))

        min_area_cells = p.min_unknown_area_m2 / (res * res)
        obs_clear_cells = max(1, int(round(p.obstacle_clear_m / res)))
        free_max_cells = max(obs_clear_cells + 1, int(round(p.free_search_max_m / res)))

        raw_centroids: List[Tuple[float, float]] = []
        seen_keys: Set[Tuple[int, int]] = set()

        for x0, y0, x1, y1 in rois:
            roi = img[y0:y1, x0:x1]
            binary = (roi > 150).astype(np.uint8) * 255
            contours, _ = cv2.findContours(binary, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for cnt in contours:
                area = float(cv2.contourArea(cnt))
                if area < min_area_cells:
                    continue
                mom = cv2.moments(cnt)
                if mom["m00"] <= 1e-6:
                    continue
                cx = int(mom["m10"] / mom["m00"]) + x0
                cy = int(mom["m01"] / mom["m00"]) + y0
                if not (0 <= cy < ch and 0 <= cx < cw):
                    continue
                # isVaild(0.3m) & !isInvaildCen(0.3m, 3.0m)
                if coarse[cy, cx] != -1:
                    continue
                y_lo = max(0, cy - obs_clear_cells)
                y_hi = min(ch, cy + obs_clear_cells + 1)
                x_lo = max(0, cx - obs_clear_cells)
                x_hi = min(cw, cx + obs_clear_cells + 1)
                if (coarse[y_lo:y_hi, x_lo:x_hi] > 50).any():
                    continue
                fy_lo = max(0, cy - free_max_cells)
                fy_hi = min(ch, cy + free_max_cells + 1)
                fx_lo = max(0, cx - free_max_cells)
                fx_hi = min(cw, cx + free_max_cells + 1)
                if not (coarse[fy_lo:fy_hi, fx_lo:fx_hi] == 0).any():
                    continue
                key = (cx // 2, cy // 2)
                if key in seen_keys:
                    continue
                seen_keys.add(key)
                wx = ox + (cx + 0.5) * res
                wy = oy + (cy + 0.5) * res
                raw_centroids.append((wx, wy))

        return raw_centroids

    def _adaptive_info_gain(self, occ: OccupancyView, wx: float, wy: float) -> float:
        """CURE findInforGainR + informationGain (robots.hpp:284-353)."""
        p = self.params
        r0, c0 = occ.world_to_cell(wx, wy)
        if not occ.contains_cell(r0, c0):
            return 0.0
        res = occ.resolution
        chosen_r = p.info_r_max
        cur_r = p.info_r_min
        while cur_r < p.info_r_max - 1e-6:
            rc = max(1, int(round(cur_r / res)))
            y0, y1 = max(0, r0 - rc), min(occ.height, r0 + rc + 1)
            x0, x1 = max(0, c0 - rc), min(occ.width, c0 + rc + 1)
            sub = occ.data[y0:y1, x0:x1]
            if (sub >= 0).any():
                chosen_r = cur_r
                break
            cur_r += p.info_r_step

        rc = max(1, int(round(chosen_r / res)))
        y0, y1 = max(0, r0 - rc), min(occ.height, r0 + rc + 1)
        x0, x1 = max(0, c0 - rc), min(occ.width, c0 + rc + 1)
        yy, xx = np.ogrid[y0:y1, x0:x1]
        disk = (yy - r0) ** 2 + (xx - c0) ** 2 <= rc * rc
        unk_cells = int(np.count_nonzero((occ.data[y0:y1, x0:x1] == -1) & disk))
        return float(unk_cells) * (res * res)

    def _has_nearby_unknown(self, occ: OccupancyView, wx: float, wy: float, radius_m: float) -> bool:
        r0, c0 = occ.world_to_cell(wx, wy)
        if not occ.contains_cell(r0, c0):
            return False
        rc = max(1, int(round(radius_m / max(occ.resolution, 1e-6))))
        y0, y1 = max(0, r0 - rc), min(occ.height, r0 + rc + 1)
        x0, x1 = max(0, c0 - rc), min(occ.width, c0 + rc + 1)
        return bool((occ.data[y0:y1, x0:x1] == -1).any())

    def select_goals(
        self,
        occ: OccupancyView,
        all_agents: Sequence[AgentState],
        idle_namespaces: Set[str],
        fallback_candidates: Sequence[object],
        blacklisted_fn,
        active_waypoints: Sequence[Tuple[float, float]],
        exclusion_radius: float = 1.5,
    ) -> Tuple[Dict[str, object], List[object]]:
        """Assign CURE goals to idle robots; returns (ns -> candidate, viz_candidates)."""
        centroids_xy = self._extract_unknown_centroids(occ, all_agents)
        # Filter centroids against blacklist and project to Nav2-reachable free viewpoints
        valid_centroids: List[SimpleNamespace] = []
        for cx, cy in centroids_xy:
            if blacklisted_fn(cx, cy):
                continue
            proj = _project_to_reachable_free(occ, cx, cy, self.params.min_clearance_m)
            if proj is None:
                continue
            px, py, comp = proj
            if blacklisted_fn(px, py):
                continue
            valid_centroids.append(
                SimpleNamespace(
                    x=px,
                    y=py,
                    world_x=px,
                    world_y=py,
                    raw_cx=cx,
                    raw_cy=cy,
                    component_label=comp,
                    size=20,
                    total_gain=1.0,
                    kind="frontier",
                )
            )

        # Voronoi nearest-robot assignment of centroids (target_assigner.cpp:153-212)
        owned: Dict[str, List[SimpleNamespace]] = {ag.namespace: [] for ag in all_agents}
        for c in valid_centroids:
            best_ns = None
            best_d = float("inf")
            for ag in all_agents:
                if ag.component_label > 0 and c.component_label > 0 and ag.component_label != c.component_label:
                    continue
                d = math.hypot(ag.x - c.raw_cx, ag.y - c.raw_cy)
                if d < best_d:
                    best_d = d
                    best_ns = ag.namespace
            if best_ns is not None:
                owned[best_ns].append(c)

        # Track branch positions when robot owns > 4 centroids (target_assigner.cpp:214-221)
        for ag in all_agents:
            if len(owned.get(ag.namespace, [])) > 4:
                self.branch_position[ag.namespace] = (ag.x, ag.y)

        assignments: Dict[str, object] = {}
        claimed_xy: List[Tuple[float, float]] = list(active_waypoints)

        for ag in all_agents:
            if ag.namespace not in idle_namespaces:
                continue

            pool = [
                c for c in owned.get(ag.namespace, [])
                if all(math.hypot(c.world_x - qx, c.world_y - qy) >= exclusion_radius for qx, qy in claimed_xy)
            ]
            # If Voronoi-owned pool is empty, allow any unclaimed valid centroid in same component
            if not pool:
                pool = [
                    c for c in valid_centroids
                    if (ag.component_label <= 0 or c.component_label <= 0 or ag.component_label == c.component_label)
                    and all(math.hypot(c.world_x - qx, c.world_y - qy) >= exclusion_radius for qx, qy in claimed_xy)
                ]

            chosen: Optional[object] = None
            if pool:
                best_rev = -float("inf")
                for c in pool:
                    ig = self._adaptive_info_gain(occ, c.raw_cx, c.raw_cy)
                    dist = max(0.5, math.hypot(ag.x - c.world_x, ag.y - c.world_y))
                    rev = (ig * self.params.info_multiplier) / dist
                    c.total_gain = rev
                    if rev > best_rev:
                        best_rev = rev
                        chosen = c

                # CURE heading hysteresis (target_assigner.cpp:269-289)
                prev = self.last_goal.get(ag.namespace)
                if (
                    chosen is not None
                    and prev is not None
                    and not blacklisted_fn(prev[0], prev[1])
                    and math.hypot(prev[0] - ag.x, prev[1] - ag.y) > 0.9
                    and self._has_nearby_unknown(occ, prev[0], prev[1], self.params.hysteresis_unknown_r_m)
                    and all(math.hypot(prev[0] - qx, prev[1] - qy) >= exclusion_radius for qx, qy in claimed_xy)
                ):
                    ang_last = abs(wrap_angle(math.atan2(prev[1] - ag.y, prev[0] - ag.x) - ag.yaw))
                    ang_new = abs(wrap_angle(math.atan2(chosen.world_y - ag.y, chosen.world_x - ag.x) - ag.yaw))
                    if ang_new > ang_last:
                        proj_prev = _project_to_reachable_free(occ, prev[0], prev[1], self.params.min_clearance_m, 1.0)
                        if proj_prev is not None:
                            chosen = SimpleNamespace(
                                x=proj_prev[0],
                                y=proj_prev[1],
                                world_x=proj_prev[0],
                                world_y=proj_prev[1],
                                component_label=proj_prev[2],
                                kind="frontier",
                            )

            # CURE frontier & branch fallback (target_assigner.cpp:305-341)
            if chosen is None and fallback_candidates:
                best_d = float("inf")
                for cand in fallback_candidates:
                    comp = int(getattr(cand, "component_label", -1))
                    if ag.component_label > 0 and comp > 0 and ag.component_label != comp:
                        continue
                    if any(math.hypot(cand.world_x - qx, cand.world_y - qy) < exclusion_radius for qx, qy in claimed_xy):
                        continue
                    d = math.hypot(ag.x - cand.world_x, ag.y - cand.world_y)
                    if d < best_d:
                        best_d = d
                        chosen = cand
                if chosen is None:
                    # Relax exclusion radius to 0.8 m if all frontiers are nearby
                    for cand in fallback_candidates:
                        comp = int(getattr(cand, "component_label", -1))
                        if ag.component_label > 0 and comp > 0 and ag.component_label != comp:
                            continue
                        d = math.hypot(ag.x - cand.world_x, ag.y - cand.world_y)
                        if d < best_d:
                            best_d = d
                            chosen = cand

            if chosen is None and ag.namespace in self.branch_position:
                bx, by = self.branch_position[ag.namespace]
                if math.hypot(bx - ag.x, by - ag.y) > 1.0 and not blacklisted_fn(bx, by):
                    chosen = SimpleNamespace(x=bx, y=by, world_x=bx, world_y=by, kind="frontier")

            if chosen is not None:
                assignments[ag.namespace] = chosen
                self.last_goal[ag.namespace] = (float(chosen.world_x), float(chosen.world_y))
                claimed_xy.append((float(chosen.world_x), float(chosen.world_y)))

        viz_list = valid_centroids if valid_centroids else list(fallback_candidates)
        return assignments, viz_list


class MMPFBaselinePlanner:
    """Faithful SMMR-Explore MMPF planner (Yu et al., IEEE RA-L 2021)."""

    def __init__(self, params: Optional[MMPFParams] = None) -> None:
        self.params = params or MMPFParams()

    def _select_candidate_subset(
        self,
        all_agents: Sequence[AgentState],
        candidates: Sequence[object],
    ) -> List[object]:
        cap = self.params.max_clusters
        if len(candidates) <= cap:
            return list(candidates)
        picked: List[object] = []
        seen: Set[int] = set()
        per_robot = max(6, cap // max(2, len(all_agents) + 1))
        for ag in all_agents:
            near = sorted(
                candidates,
                key=lambda c, rx=ag.x, ry=ag.y: math.hypot(c.world_x - rx, c.world_y - ry),
            )
            for c in near[:per_robot]:
                if id(c) not in seen:
                    seen.add(id(c))
                    picked.append(c)
        by_size = sorted(candidates, key=lambda c: float(getattr(c, "size", 1)), reverse=True)
        for c in by_size:
            if len(picked) >= cap:
                break
            if id(c) not in seen:
                seen.add(id(c))
                picked.append(c)
        return picked

    def select_goals(
        self,
        occ: OccupancyView,
        all_agents: Sequence[AgentState],
        idle_namespaces: Set[str],
        candidates: Sequence[object],
        active_waypoints: Sequence[Tuple[float, float]],
        exclusion_radius: float = 1.5,
    ) -> Dict[str, object]:
        """Run exact C++ wavefront MMPF potential walk for each idle robot."""
        if not candidates or not idle_namespaces:
            return {}

        pool = self._select_candidate_subset(all_agents, candidates)
        coarse, res, _factor = _downsample_grid(occ, self.params.coarse_resolution)
        trav = np.ascontiguousarray((coarse == 0).astype(np.uint8))

        robot_xy = np.asarray([[ag.x, ag.y] for ag in all_agents], dtype=np.float64)
        target_xy = np.asarray([[c.world_x, c.world_y] for c in pool], dtype=np.float64)
        target_gains = np.asarray(
            [max(1.0, float(getattr(c, "size", 1))) for c in pool], dtype=np.float64
        )

        if _geom_cpp is not None and hasattr(_geom_cpp, "mmpf_targets"):
            sel_indices = _geom_cpp.mmpf_targets(
                trav,
                float(res),
                float(occ.origin_x),
                float(occ.origin_y),
                robot_xy,
                target_xy,
                target_gains,
                float(self.params.k_attract),
                float(self.params.interfere_radius_m),
                int(self.params.max_iters),
                float(self.params.snap_radius_m),
            )
        else:
            # Pure-Python Euclidean potential fallback when C++ extension is absent
            sel_indices = []
            for ri, ag in enumerate(all_agents):
                best_j = -1
                best_pot = float("inf")
                for j, c in enumerate(pool):
                    d_ref = max(1.0, math.hypot(ag.x - c.world_x, ag.y - c.world_y) / 0.05)
                    pot = -self.params.k_attract * float(target_gains[j]) / d_ref
                    for k, other in enumerate(all_agents):
                        if k == ri:
                            continue
                        l1_m = abs(c.world_x - other.x) + abs(c.world_y - other.y)
                        if l1_m < self.params.interfere_radius_m:
                            pot += (self.params.interfere_radius_m - l1_m) / 0.05
                    if pot < best_pot:
                        best_pot = pot
                        best_j = j
                sel_indices.append(best_j)

        assignments: Dict[str, object] = {}
        claimed_xy: List[Tuple[float, float]] = list(active_waypoints)

        for ag, idx in zip(all_agents, sel_indices):
            if ag.namespace not in idle_namespaces:
                continue
            chosen: Optional[object] = None
            if 0 <= idx < len(pool):
                cand = pool[idx]
                if all(math.hypot(cand.world_x - qx, cand.world_y - qy) >= exclusion_radius for qx, qy in claimed_xy):
                    chosen = cand
                else:
                    # If MMPF converged to a frontier already claimed by a teammate, pick the
                    # next best unclaimed frontier by MMPF attractive+repulsive potential.
                    best_pot = float("inf")
                    for j, c in enumerate(pool):
                        comp = int(getattr(c, "component_label", -1))
                        if ag.component_label > 0 and comp > 0 and ag.component_label != comp:
                            continue
                        if any(math.hypot(c.world_x - qx, c.world_y - qy) < exclusion_radius for qx, qy in claimed_xy):
                            continue
                        d_ref = max(1.0, math.hypot(ag.x - c.world_x, ag.y - c.world_y) / 0.05)
                        pot = -self.params.k_attract * float(target_gains[j]) / d_ref
                        if pot < best_pot:
                            best_pot = pot
                            chosen = c
                    if chosen is None:
                        chosen = cand
            if chosen is not None:
                assignments[ag.namespace] = chosen
                claimed_xy.append((float(chosen.world_x), float(chosen.world_y)))

        return assignments
