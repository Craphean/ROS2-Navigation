#!/usr/bin/env python3
"""Register a robot's local metric XY frame to a levelled PCD/world XY frame.

CSV: id,pcd_x,pcd_y,local_x,local_y,role. Pick the same static physical
feature in both frames. Rows marked 'check' are never used to fit the transform.
Both frames must be horizontal, right-handed and use metres. Mark sensor/axle
offsets before this step. Z, roll and pitch are outside this planar calibration.

--map-origin is the local map origin expressed in the input local frame.
If that frame is the SLAM map itself, its origin pose is [0,0,0]. If the
local XY are in a survey/odometry frame, use the measured initial rear-axle
pose only when SLAM/odometry was actually initialized at that rear axle.
"""
import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np


FIELDS = ('id', 'pcd_x', 'pcd_y', 'local_x', 'local_y', 'role')


def read_landmarks(path):
    with Path(path).open(encoding='utf-8-sig', newline='') as f:
        reader = csv.DictReader(f)
        if reader.fieldnames is None or len(reader.fieldnames) != len(set(reader.fieldnames)) or not set(FIELDS).issubset(reader.fieldnames):
            raise ValueError('Expected CSV columns: ' + ','.join(FIELDS))
        rows = []
        for line, row in enumerate(reader, 2):
            try:
                name = row['id'].strip()
                role = row['role'].strip().lower()
                local = tuple(float(row[k]) for k in ('local_x', 'local_y'))
                pcd = tuple(float(row[k]) for k in ('pcd_x', 'pcd_y'))
                if not name or role not in ('fit', 'check') or not all(map(math.isfinite, local + pcd)):
                    raise ValueError
            except (AttributeError, TypeError, ValueError):
                raise ValueError(f'Invalid landmark on CSV line {line}') from None
            rows.append((name, role, local, pcd))
    for i, label in [(0, 'ID'), (2, 'local XY'), (3, 'PCD XY')]:
        if len({r[i] for r in rows}) != len(rows):
            raise ValueError('Repeated landmark ' + label + '; use distinct physical locations')
    return rows


def transform_pose(pose, yaw, shift):
    x, y, heading = map(float, pose)
    if not all(map(math.isfinite, (x, y, heading))):
        raise ValueError('Pose must contain finite x, y and yaw in radians')
    c, s = math.cos(yaw), math.sin(yaw)
    return [float(c*x - s*y + shift[0]), float(s*x + c*y + shift[1]),
            math.atan2(math.sin(heading + yaw), math.cos(heading + yaw))]


def residual_summary(errors):
    if not errors:
        return {'count': 0, 'rmse_m': None, 'max_m': None}
    return {'count': len(errors), 'rmse_m': float(np.sqrt(np.mean(np.square(errors)))),
            'max_m': max(errors)}


def register(rows, map_origin=(0., 0., 0.), local_pose=None):
    fit = [r for r in rows if r[1] == 'fit']
    if len(fit) < 2:
        raise ValueError('At least two distinct fit landmarks are needed to resolve yaw')
    source = np.asarray([r[2] for r in fit], dtype=float)
    target = np.asarray([r[3] for r in fit], dtype=float)
    u, v = source - source.mean(axis=0), target - target.mean(axis=0)
    # Maximize sum(v dot R*u) over proper planar rotations, without fitting scale.
    dots = float(np.sum(u*v))
    cross = float(np.sum(u[:, 0]*v[:, 1] - u[:, 1]*v[:, 0]))
    length_product = float(np.linalg.norm(u) * np.linalg.norm(v))
    if length_product == 0 or math.hypot(dots, cross) <= 1e-12 * length_product:
        raise ValueError('Landmark geometry cannot resolve a rigid rotation; check correspondences and axes')
    yaw = math.atan2(cross, dots)
    c, s = math.cos(yaw), math.sin(yaw)
    rotation = np.array([[c, -s], [s, c]])
    shift = target.mean(axis=0) - rotation @ source.mean(axis=0)
    singular = np.linalg.svd(u, compute_uv=False)
    spread_ratio = float(singular[1]/singular[0])
    rms_span = float(np.linalg.norm(u)/math.sqrt(len(fit)))
    scale_diagnostic = math.hypot(dots, cross)/float(np.sum(u*u))
    diagnostics = []
    if len(fit) == 2:
        diagnostics.append('Two-point fit: confirm yaw and scale with off-line check landmarks.')
    elif spread_ratio < .05:
        diagnostics.append('Fit landmarks are nearly collinear; verify off the landmark line.')
    if float(np.linalg.det(u.T @ v)) < -1e-12 * length_product**2:
        diagnostics.append('Reflected geometry fits better; check axes, labels and handedness.')
    residuals = []
    errors = {'fit': [], 'check': []}
    for name, role, xy, goal in rows:
        predicted = rotation @ xy + shift
        offset = predicted - goal
        distance = float(np.linalg.norm(offset))
        residuals.append({'id': name, 'role': role, 'dx_m': float(offset[0]),
                          'dy_m': float(offset[1]), 'error_m': distance})
        errors[role].append(distance)
    if not errors['check']:
        diagnostics.append('No independent check landmarks; field alignment remains unverified.')
    report = {'direction': 'local_to_pcd_horizontal', 'units': 'metres, radians',
              'scale': 1.0, 'translation_m': shift.tolist(), 'yaw_rad': yaw,
              'fit': residual_summary(errors['fit']), 'check': residual_summary(errors['check']),
              'fit_rms_distance_from_centroid_m': rms_span,
              'fit_minor_to_major_spread_ratio': spread_ratio,
              'diagnostic_best_similarity_scale': scale_diagnostic,
              'residual_definition': 'transformed local XY minus supplied PCD XY',
              'residuals': residuals, 'diagnostics': diagnostics,
              'map_origin_in_local': list(map_origin),
              'scene_robot_start': transform_pose(map_origin, yaw, shift)}
    if local_pose is not None:
        report['pose_in_pcd_world'] = transform_pose(local_pose, yaw, shift)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('landmarks', type=Path)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--map-origin', type=float, nargs=3, metavar=('X','Y','YAW_RAD'), default=(0.,0.,0.))
    parser.add_argument('--pose', type=float, nargs=3, metavar=('X','Y','YAW_RAD'))
    args = parser.parse_args()
    try:
        report = register(read_landmarks(args.landmarks), args.map_origin, args.pose)
        text = json.dumps(report, indent=2, allow_nan=False) + '\n'
        if args.output:
            if args.output.resolve() == args.landmarks.resolve():
                raise ValueError('Output must be different from input CSV')
            args.output.write_text(text, encoding='utf-8')
        else:
            print(text, end='')
    except (OSError, ValueError) as exc:
        parser.exit(2, str(exc) + '\n')


if __name__ == '__main__':
    main()
