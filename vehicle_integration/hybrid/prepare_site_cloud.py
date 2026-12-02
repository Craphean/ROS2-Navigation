"""Prepare evidence rasters from a binary float32 XYZ-intensity PCD in its native XY frame."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import tempfile

import numpy as np


PCD_FIELDS = ('x', 'y', 'z', 'intensity')
POINT_DTYPE = np.dtype('<f4')
MAX_GRID_CELLS = 4_000_000
PLANE_FIT_BAND = 0.065
FLOOR_BAND = 0.09
BODY_HEIGHT_MIN = 0.12
FLOOR_MIN_RETURNS = 3
FLOOR_MIN_SUPPORTED_NEIGHBOURS = 5
OBSTACLE_MIN_RETURNS = 2


def positive_header_integer(header, name):
    values = header.get(name, [])
    if len(values) != 1:
        raise ValueError(f'Expected one positive integer in PCD {name}')
    value = int(values[0])
    if value < 1:
        raise ValueError(f'Expected positive PCD {name}')
    return value


def read_xyzi(path):
    with path.open('rb') as source:
        header = {}
        while True:
            raw = source.readline(8192)
            if not raw:
                raise ValueError('Missing PCD DATA header')
            if not raw.endswith(b'\n'):
                raise ValueError('Unterminated or oversized PCD header line')
            line = raw.decode('ascii').strip()
            if not line or line.startswith('#'):
                continue
            key, *values = line.split()
            if key in header:
                raise ValueError(f'Duplicate PCD header field: {key}')
            header[key] = values
            if key == 'DATA':
                break

        layout = {'DATA': ['binary'], 'FIELDS': list(PCD_FIELDS), 'SIZE': ['4'] * 4,
                  'TYPE': ['F'] * 4, 'COUNT': ['1'] * 4}
        if any(header.get(key) != values for key, values in layout.items()):
            raise ValueError('Expected binary PCD with float32 x y z intensity')
        point_count = positive_header_integer(header, 'POINTS')
        if 'WIDTH' in header or 'HEIGHT' in header:
            width = positive_header_integer(header, 'WIDTH')
            height = positive_header_integer(header, 'HEIGHT') if 'HEIGHT' in header else 1
            if width * height != point_count:
                raise ValueError('PCD WIDTH times HEIGHT must equal POINTS')
        if point_count > np.iinfo(np.uint32).max:
            raise ValueError('Point count exceeds the uint32 evidence count range')
        values_per_point = len(PCD_FIELDS)
        value_count = point_count * values_per_point
        if path.stat().st_size - source.tell() != value_count * POINT_DTYPE.itemsize:
            raise ValueError('PCD payload length does not match POINTS')
        values = np.fromfile(source, dtype=POINT_DTYPE, count=value_count)
        if values.size != value_count:
            raise ValueError('PCD payload was truncated while reading')
        points = values.reshape(point_count, values_per_point)
        if not np.isfinite(points).all():
            raise ValueError('Non-finite coordinates or intensity')
        return points


def estimate_floor(points):
    """Fit a low, near-horizontal plane and return each point's signed Z difference."""
    if len(points) < 20:
        raise ValueError('At least 20 points are required to estimate the floor')
    xyz = points[:, :3].astype(float)
    z = xyz[:, 2]
    low_limit, high_limit = np.percentile(z, [1, 32])
    low_points = xyz[(z >= low_limit) & (z <= high_limit)]
    if len(low_points) < 20:
        raise ValueError('At least 20 lower-height returns are required to estimate the floor')

    rng = np.random.default_rng(93)
    sampled = rng.choice(len(low_points), min(16_000, len(low_points)), replace=False)
    support = low_points[sampled]
    design = np.column_stack((support[:, :2], np.ones(len(support))))
    best_count = 0
    best_plane = None
    for _ in range(400):
        indices = rng.choice(len(support), 3, replace=False)
        triangle = design[indices]
        # Reject triangles with less than 1 m² of horizontal area.
        if abs(np.linalg.det(triangle)) < 2.0:
            continue
        plane = np.linalg.solve(triangle, support[indices, 2])
        if np.linalg.norm(plane[:2]) > 0.15:
            continue
        count = np.count_nonzero(np.abs(design @ plane - support[:, 2]) < PLANE_FIT_BAND)
        if count > best_count:
            best_count = count
            best_plane = plane
    if best_plane is None or best_count < max(20, len(support) * 0.15):
        raise ValueError('No dominant low, near-horizontal plane')

    design = np.column_stack((xyz[:, :2], np.ones(len(xyz))))
    for _ in range(5):
        inliers = np.abs(design @ best_plane - z) <= PLANE_FIT_BAND
        if np.count_nonzero(inliers) < 3:
            raise ValueError('Too few inliers to refine the floor plane')
        best_plane, _, rank, _ = np.linalg.lstsq(design[inliers], z[inliers], rcond=None)
        if rank < 3 or not np.isfinite(best_plane).all():
            raise ValueError('Floor-plane inliers do not span a two-dimensional area')
    return best_plane, z - design @ best_plane


def grid_coordinates(points, resolution):
    xy = points[:, :2].astype(float)
    try:
        with np.errstate(over='raise', invalid='raise'):
            origin = np.floor(xy.min(axis=0) / resolution) * resolution
            if (origin + resolution <= origin).any():
                raise ValueError('Resolution is too fine for survey coordinates')
            cell_xy = np.floor((xy - origin) / resolution)
    except FloatingPointError as exc:
        raise ValueError('Resolution and coordinates exceed the supported grid range') from exc
    # Check dimensions in floating point before converting possibly enormous indices.
    highest = cell_xy.max(axis=0)
    if (cell_xy.min(axis=0) < 0).any() or (highest >= MAX_GRID_CELLS).any():
        raise ValueError('Grid too large or imprecise; increase resolution')
    width, height = (int(value) + 1 for value in highest)
    if width * height > MAX_GRID_CELLS:
        raise ValueError('Grid too large; increase resolution')
    columns, rows = cell_xy.astype(np.intp).T
    return origin, rows, columns, (height, width)


def evidence_grids(rows, columns, shape, ground_dz, overhead):
    height, width = shape
    flat_indices = rows * width + columns

    def count(mask):
        counts = np.bincount(flat_indices[mask], minlength=height * width)
        return counts.reshape(shape).astype(np.uint32)

    total = count(slice(None))
    ground = count(np.abs(ground_dz) <= FLOOR_BAND)
    body = count((ground_dz >= BODY_HEIGHT_MIN) & (ground_dz <= overhead))
    below = count(ground_dz < -0.18)
    ground_supported = ground >= FLOOR_MIN_RETURNS
    padded = np.pad(ground_supported, 1)
    # The 3 x 3 support count includes the cell itself. No floor dilation.
    neighbours = np.zeros(shape, dtype=np.uint8)
    for dy in range(3):
        for dx in range(3):
            neighbours += padded[dy:dy+height, dx:dx+width]
    obstacle = body >= OBSTACLE_MIN_RETURNS
    floor = (ground_supported & (neighbours >= FLOOR_MIN_SUPPORTED_NEIGHBOURS)
             & (body == 0) & (below == 0))
    return dict(floor_candidate=floor, obstacle_candidate=obstacle,
                ambiguous=(total > 0) & ~obstacle & ~floor,
                return_count=total, floor_returns=ground, body_returns=body)


def sha256(path):
    digest = hashlib.sha256()
    with path.open('rb') as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(chunk)
    return digest.hexdigest()


def write_review_cloud(path, points, ground_dz, classes):
    """Keep raw XYZI and point order; append height difference and cell class."""
    dtype = [(name, POINT_DTYPE) for name in (*PCD_FIELDS, 'ground_dz')]
    dtype.append(('review_class', 'u1'))
    output = np.empty(len(points), dtype=dtype)
    for column, name in enumerate(PCD_FIELDS):
        output[name] = points[:, column]
    output['ground_dz'] = ground_dz
    output['review_class'] = classes
    header = ('VERSION 0.7\nFIELDS x y z intensity ground_dz review_class\n'
              'SIZE 4 4 4 4 4 1\nTYPE F F F F F U\nCOUNT 1 1 1 1 1 1\n'
              f'WIDTH {len(output)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n'
              f'POINTS {len(output)}\nDATA binary\n')
    with path.open('wb') as stream:
        stream.write(header.encode('ascii'))
        output.tofile(stream)


def prepare(path, dest, resolution, overhead):
    if dest.exists():
        raise FileExistsError(f'Choose a new output directory: {dest}')
    if not (math.isfinite(resolution) and resolution > 0 and math.isfinite(overhead) and overhead > 0.15):
        raise ValueError('Expected positive resolution and obstacle top above 0.15')
    points = read_xyzi(path)
    origin, rows, columns, shape = grid_coordinates(points, resolution)
    plane, ground_dz = estimate_floor(points)
    grids = evidence_grids(rows, columns, shape, ground_dz, overhead)
    total = grids['return_count']
    counts = {'observed': int(np.count_nonzero(total))}
    for name in ('floor_candidate', 'obstacle_candidate', 'ambiguous'):
        counts[name] = int(np.count_nonzero(grids[name]))
    counts['no_returns'] = int(np.count_nonzero(total == 0))

    meta = dict(frame_id='world', local_frame='world XY = original PCD XY; no transform applied',
                pcd_sha256=sha256(path), source_name=path.name, points=len(points), origin=origin.tolist(),
                resolution=resolution, shape=list(shape), xyz_min=points[:, :3].min(axis=0).tolist(),
                xyz_max=points[:, :3].max(axis=0).tolist(), floor_plane_z_eq_ax_by_c=plane.tolist(),
                floor_fit_band=PLANE_FIT_BAND, fit_band_points=int((np.abs(ground_dz) <= PLANE_FIT_BAND).sum()),
                height_band_obstacle=[BODY_HEIGHT_MIN, overhead], floor_band=[-FLOOR_BAND, FLOOR_BAND],
                floor_min_returns=FLOOR_MIN_RETURNS, floor_min_supported_neighbours=FLOOR_MIN_SUPPORTED_NEIGHBOURS,
                obstacle_min_returns=OBSTACLE_MIN_RETURNS, unit_assumption='metre; verify by field measurement',
                review_required=True, rows='row 0 at ymin, col 0 at xmin', counts=counts)
    labels = np.where(grids['obstacle_candidate'], 2, np.where(grids['floor_candidate'], 1, 3)).astype('u1')
    dest.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=dest.parent) as temp:
        staging = Path(temp) / 'evidence'
        staging.mkdir()
        archive = staging / 'evidence.npz'
        np.savez_compressed(archive, **grids)
        meta['evidence_npz_sha256'] = sha256(archive)
        (staging / 'evidence.json').write_text(json.dumps(meta, indent=2, allow_nan=False) + '\n')
        write_review_cloud(staging / 'GlobalMap_review.pcd', points, ground_dz, labels[rows, columns])
        # Reserve the destination after writing so concurrent runs cannot overwrite it.
        dest.mkdir()
        staging.replace(dest)
    return meta


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('pcd', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--resolution', type=float, default=0.20)
    parser.add_argument('--obstacle-top', type=float, default=1.50)
    args = parser.parse_args()
    try:
        result = prepare(args.pcd, args.output, args.resolution, args.obstacle_top)
    except (ValueError, OSError) as exc:
        parser.exit(2, f'{parser.prog}: {exc}\n')
    print(json.dumps(result, indent=2))
