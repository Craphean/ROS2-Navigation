"""Freeze a field-reviewed 2D evaluation mask in PCD XY (world), in metres."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import re
import tempfile

import numpy as np
from scipy.ndimage import distance_transform_edt

from reference_map import MAX_CELLS, reachable


def checked_ring(geometry):
    if geometry.get('type') != 'Polygon' or len(geometry.get('coordinates', [])) != 1:
        raise ValueError('Use simple Polygon features with a single closed outer ring')
    ring = np.asarray(geometry['coordinates'][0], dtype=float)
    if (ring.ndim != 2 or ring.shape[1] != 2 or len(ring) < 4 or not np.isfinite(ring).all()
            or not np.array_equal(ring[0], ring[-1]) or len(np.unique(ring[:-1], axis=0)) != len(ring)-1):
        raise ValueError('Expected a closed 2D ring with distinct vertices')
    # Translate away any large projected-coordinate origin.
    v = ring - ring[0]
    def cross(a, b):
        return a[0]*b[1] - a[1]*b[0]
    if abs(sum(cross(a, b) for a, b in zip(v[:-1], v[1:]))) < 1e-10:
        raise ValueError('Polygon has zero area')
    for i, (a, b) in enumerate(zip(v[:-1], v[1:])):
        for j in range(i+2, len(v)-1):
            if i == 0 and j == len(v)-2:
                continue
            c, d = v[j:j+2]
            if (np.maximum(np.minimum(a,b), np.minimum(c,d)) > np.minimum(np.maximum(a,b), np.maximum(c,d))).any():
                continue
            if cross(b-a, c-a)*cross(b-a, d-a) <= 0 and cross(d-c, a-c)*cross(d-c, b-c) <= 0:
                raise ValueError('Self-intersecting polygon')
    return ring


def burn(mask, ring, origin, res, include):
    """Include only full cells; block even narrow exclusions passing between centres.

    The circumscribed disk safely approximates the cell when testing distance
    to a polygon edge. This can discard an extra boundary cell.
    """
    vertices = (ring - origin) / res
    height, width = mask.shape
    x0, y0 = np.maximum(np.floor(vertices.min(axis=0)-1), 0).astype(int)
    x1, y1 = np.minimum(np.ceil(vertices.max(axis=0)+1), [width,height]).astype(int)
    if x0 >= x1 or y0 >= y1:
        return
    x = np.arange(x0, x1)[None, :] + .5
    for row in range(y0, y1, 128):
        end = min(row+128, y1)
        y = np.arange(row, end)[:, None] + .5
        inside = np.zeros((end-row, x1-x0), bool)
        near = np.zeros_like(inside)
        for (ax, ay), (bx, by) in zip(vertices[:-1], vertices[1:]):
            dx, dy = bx-ax, by-ay
            if dy:
                inside ^= ((ay > y) != (by > y)) & (x < ax + dx * (y-ay) / dy)
            t = np.clip(((x-ax)*dx + (y-ay)*dy)/(dx*dx + dy*dy), 0., 1.)
            near |= ((x-ax-t*dx)**2 + (y-ay-t*dy)**2 <= .5 + 1.e-10)
        mask[row:end, x0:x1] |= (inside & ~near) if include else (inside | near)


def classify(evidence, meta, zones, starts, clearance):
    if not math.isfinite(clearance) or clearance < 0:
        raise ValueError('clearance must be finite and nonnegative')
    origin = np.asarray(meta['origin'], dtype=float)
    res = float(meta['resolution'])
    if (origin.shape != (2,) or not np.isfinite(origin).all() or not math.isfinite(res) or res <= 0
            or meta.get('frame_id') != 'world' or not re.fullmatch('[0-9a-fA-F]{64}', meta['pcd_sha256'])):
        raise ValueError('Invalid evidence origin, resolution, world frame or PCD SHA256')
    floor, obstacle, ambiguous = [evidence[k] for k in ('floor_candidate','obstacle_candidate','ambiguous')]
    if (floor.ndim != 2 or not 0 < floor.size <= MAX_CELLS
            or any(v.dtype != bool or v.shape != floor.shape for v in (floor, obstacle, ambiguous))):
        raise ValueError('Evidence must contain equally sized 2D bool grids within the cell limit')
    if zones.get('type') != 'FeatureCollection' or not isinstance(zones.get('features'), list):
        raise ValueError('Expected GeoJSON FeatureCollection in PCD XY metres')
    flags = {k: np.zeros_like(floor) for k in ('include','no_go','unknown')}
    for feature in zones['features']:
        role = feature.get('properties', {}).get('role')
        if feature.get('type') != 'Feature' or role not in flags:
            raise ValueError('Zone role must be include, no_go or unknown')
        burn(flags[role], checked_ring(feature['geometry']), origin, res, role=='include')
    roi = flags['include']
    if not roi.any():
        raise ValueError('Field-reviewed include polygon containing full grid cells required')
    no_go = flags['no_go']
    reviewed = roi & ~no_go & ~flags['unknown'] & ~ambiguous
    occupied = reviewed & obstacle
    free = reviewed & floor & ~obstacle
    unknown = ~(no_go | occupied | free)
    clear = free.copy()
    if clearance > 0:
        # Two circumscribed cell radii bound the distance from a full
        # eligible cell to any point in a forbidden cell. Pad outside as blocked.
        distances = distance_transform_edt(np.pad(free, 1))[1:-1,1:-1] * res
        clear &= distances > clearance + math.sqrt(2)*res
    start_cells = {}
    for name in ('robot1','robot2'):
        xy = np.asarray(starts[name], dtype=float)
        if xy.shape != (2,) or not np.isfinite(xy).all():
            raise ValueError('Expected finite XY for ' + name)
        col, row = np.floor((xy-origin)/res).astype(int)
        if not (0 <= row < clear.shape[0] and 0 <= col < clear.shape[1] and clear[row,col]):
            raise ValueError(f'{name} start outside clearance-qualified, evidenced and reviewed floor')
        start_cells[name] = (int(row), int(col))
    eligible = reachable(clear, start_cells.values())
    masks = dict(roi=roi, no_go=no_go, reviewed_unknown=flags['unknown'],
                 unknown=unknown, known_free=free, occupied=occupied, eligible=eligible)
    info = dict(frame_id='world', origin=list(map(float,origin)), resolution=res, shape=list(floor.shape),
                scene_sha256=meta['pcd_sha256'], pcd_sha256=meta['pcd_sha256'], clearance=clearance,
                eligible_count=int(eligible.sum()), eligible_area_m2=float(eligible.sum()*res**2),
                robot_starts={name:list(map(float,starts[name])) for name in start_cells},
                start_cells_rc=start_cells, row_order='row 0 at ymin, increasing row points to +y',
                rule='Reviewed include fully inside, local floor support, no obstacles, ambiguous evidence, unknown or no-go polygons. Four-connected to either start after conservative full-cell circular clearance. Reference for evaluation only.')
    return masks, info


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def finalize(evidence_dir, zones_file, output, starts, clearance):
    if output.exists():
        raise FileExistsError(f'Choose a new output directory: {output}')
    metadata = evidence_dir/'evidence.json'
    archive = evidence_dir/'evidence.npz'
    meta = json.loads(metadata.read_text())
    digest = sha(archive)
    if 'evidence_npz_sha256' in meta and meta['evidence_npz_sha256'] != digest:
        raise ValueError('Evidence archive checksum differs from metadata')
    zones = json.loads(zones_file.read_text())
    if zones.get('pcd_sha256', meta['pcd_sha256']) != meta['pcd_sha256']:
        raise ValueError('Reviewed polygons refer to a different PCD')
    with np.load(archive, allow_pickle=False) as source:
        masks, info = classify(source, meta, zones, starts, clearance)
    info.update(zones_sha256=sha(zones_file), evidence_json_sha256=sha(metadata), evidence_npz_sha256=digest)
    output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=output.parent) as temp:
        staging = Path(temp)/'staging'
        staging.mkdir()
        np.savez_compressed(staging/'reference.npz', **masks)
        info['reference_npz_sha256'] = sha(staging/'reference.npz')
        (staging/'reference.json').write_text(json.dumps(info, indent=2, allow_nan=False)+'\n')
        output.mkdir()
        staging.replace(output)
    return info


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for arg in ('evidence_dir','zones_file','output_dir'):
        parser.add_argument(arg, type=Path)
    for name in ('robot1','robot2'):
        parser.add_argument('--'+name, nargs=2, type=float, required=True, metavar=('X','Y'))
    parser.add_argument('--clearance', type=float, required=True, help='Conservative circular vehicle radius, metres')
    args = parser.parse_args()
    try:
        info = finalize(args.evidence_dir, args.zones_file, args.output_dir,
                        {'robot1':args.robot1,'robot2':args.robot2},args.clearance)
    except (ValueError, KeyError, OSError, TypeError) as exc:
        parser.exit(2, f'{parser.prog}: {exc}\n')
    print(f"{info['eligible_count']} eligible cells, {info['eligible_area_m2']:.3f} m²")


if __name__ == '__main__':
    main()
