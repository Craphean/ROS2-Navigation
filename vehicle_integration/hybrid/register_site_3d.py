"""Fit an offline, metre-scale 3D local-to-PCD transform from paired landmarks."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np

from register_site import residual_summary


def fit_3d(path):
    source, target, roles, names = [], [], [], []
    with path.open(encoding='utf-8-sig', newline='') as f:
        table = csv.DictReader(f)
        required = {'id', 'role'} | {f'{frame}_{axis}' for frame in ('pcd', 'local') for axis in 'xyz'}
        if not required.issubset(table.fieldnames or []):
            raise ValueError('Expected id,role,pcd_x,pcd_y,pcd_z,local_x,local_y,local_z')
        for line, row in enumerate(table, 2):
            name, role = row['id'].strip(), row['role'].strip()
            if not name or name in names or role not in ('fit', 'check'):
                raise ValueError(f'Invalid or repeated landmark on line {line}')
            names.append(name)
            roles.append(role)
            source.append([float(row['local_' + axis]) for axis in 'xyz'])
            target.append([float(row['pcd_' + axis]) for axis in 'xyz'])
    if roles.count('fit') < 3:
        raise ValueError('At least three non-collinear fit landmarks required')
    x, y = np.array(source), np.array(target)
    if not (np.isfinite(x).all() and np.isfinite(y).all()):
        raise ValueError('Landmark coordinates must be finite')
    if len(set(map(tuple, x))) != len(x) or len(set(map(tuple, y))) != len(y):
        raise ValueError('Use distinct physical landmark locations')
    fit = np.array(roles) == 'fit'
    xf, yf = x[fit], y[fit]
    a, b = xf - xf.mean(0), yf - yf.mean(0)
    for centered in (a, b):
        spans = np.linalg.svd(centered, compute_uv=False)
        if spans[1] <= max(1e-10, spans[0] * 1e-6):
            raise ValueError('Fit landmarks are collinear or nearly collinear')
    u, _, vt = np.linalg.svd(a.T @ b)
    correction = np.diag([1., 1., np.linalg.det(vt.T @ u.T)])
    rotation = vt.T @ correction @ u.T
    translation = yf.mean(0) - rotation @ xf.mean(0)
    matrix = np.eye(4)
    matrix[:3, :3], matrix[:3, 3] = rotation, translation
    differences = x @ rotation.T + translation - y
    norms = np.linalg.norm(differences, axis=1)
    return dict(direction='local_to_pcd_3d', units='metres', scale=1.,
                transform_4x4_row_major=matrix.tolist(),
                fit=residual_summary(norms[fit].tolist()), check=residual_summary(norms[~fit].tolist()),
                residuals=[dict(id=name, role=role, delta_xyz_m=d.tolist(), error_m=float(n))
                           for name, role, d, n in zip(names, roles, differences, norms)])


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('landmarks', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    try:
        if args.landmarks.resolve() == args.output.resolve():
            raise ValueError('Output must differ from input CSV')
        result = fit_3d(args.landmarks)
        args.output.write_text(json.dumps(result, indent=2, allow_nan=False) + '\n')
    except (OSError, ValueError) as exc:
        parser.exit(2, f'{exc}\n')
