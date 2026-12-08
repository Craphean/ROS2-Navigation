"""Generate axis-aligned Nav2 keepout masks in the two independent SLAM map frames."""
import hashlib
import json
import math
from pathlib import Path

import numpy as np
import yaml
from scipy.ndimage import distance_transform_edt

from reference_map import MAX_CELLS


def read_policy(reference, scene, policy):
    if scene.get('model') == 'bag_observation_2d':
        from site_sim_scene import FREE, SiteScene
        if policy != 'bag_observed_floor':
            raise ValueError('Bag site requires the observed-floor mask')
        survey = SiteScene(scene, reference, 'robot1')
        allowed = survey.cells == FREE
        distances = distance_transform_edt(np.pad(allowed, 1))[1:-1,1:-1] * survey.resolution
        return distances, np.array([survey.ox, survey.oy]), survey.resolution
    metadata_bytes = (reference/'reference.json').read_bytes()
    meta = json.loads(metadata_bytes)
    archive = reference/'reference.npz'
    if (meta['frame_id'] != 'world' or not meta.get('pcd_sha256')
            or scene.get('pcd_sha256') != meta['pcd_sha256']
            or hashlib.sha256(archive.read_bytes()).hexdigest() != meta['reference_npz_sha256']):
        raise ValueError('Scene PCD, world frame and frozen reference checksum must agree')
    if scene.get('model') == 'reviewed_site_2d' and (
            scene.get('reference_npz_sha256') != meta['reference_npz_sha256']
            or scene.get('reference_json_sha256') != hashlib.sha256(metadata_bytes).hexdigest()):
        raise ValueError('Field scene and keepout reference must use the same frozen review')
    if policy not in ('reviewed', 'known_floor'):
        raise ValueError('site_keepout_policy must be reviewed or known_floor')
    origin = np.asarray(meta['origin'], dtype=float)
    res = float(meta['resolution'])
    if origin.shape != (2,) or not np.isfinite(origin).all() or not math.isfinite(res) or res <= 0:
        raise ValueError('Invalid site reference grid geometry')
    shape = tuple(meta['shape'])
    if len(shape) != 2 or min(shape) < 1 or math.prod(shape) > MAX_CELLS:
        raise ValueError('Invalid site mask dimensions')
    with np.load(archive, allow_pickle=False) as masks:
        layers = {}
        for k in ['roi','no_go','reviewed_unknown'] + (['known_free'] if policy == 'known_floor' else []):
            if k not in masks:
                raise ValueError(f'Missing {k}; regenerate field-reviewed masks with finalize_site.py')
            layers[k] = masks[k]
            if layers[k].shape != shape or layers[k].dtype != bool:
                raise ValueError(f'Invalid {k} raster')
    allowed = layers['roi'] & ~layers['no_go'] & ~layers['reviewed_unknown']
    if policy == 'known_floor':
        allowed &= layers['known_free']
    for robot in ('robot1','robot2'):
        start = np.asarray(scene[robot], dtype=float)
        if (start.shape != (3,) or not np.isfinite(start).all()
                or not np.allclose(start[:2], meta['robot_starts'][robot], rtol=0., atol=1.e-6)):
            raise ValueError(f'{robot} scene start differs from the field-reviewed start')
    # Padded zeros treat the entire region beyond the finite world grid as forbidden.
    distances = distance_transform_edt(np.pad(allowed, 1))[1:-1,1:-1] * res
    return distances, origin, res


def project(distances, origin, res, start, radius, costmap_res):
    """Sample inverse-mapped pixels. A full permitted costmap cell fits inside the policy."""
    h, w = distances.shape
    x, y, yaw = start
    c, s = math.cos(yaw), math.sin(yaw)
    xy = origin + res*np.array([[0,0], [w,0], [0,h], [w,h]]) - [x,y]
    corners = xy @ np.array([[c,-s],[s,c]])  # world to local for row vectors
    padding = 2 + math.ceil(costmap_res/res)
    lo = np.floor(corners.min(axis=0)/res).astype(int) - padding
    hi = np.ceil(corners.max(axis=0)/res).astype(int) + padding
    width, height = map(int, hi-lo)
    if not 0 < width*height <= 4*MAX_CELLS:
        raise ValueError('Rotated site mask exceeds raster size limit')
    out = np.zeros((height,width), dtype=np.uint8)
    lx = (lo[0] + np.arange(width)[None,:] + .5) * res
    # Bound distance from source cell centre to target centre, target centre
    # to target edge, and forbidden source centre to its edge. Add the Nav2
    # cell half-diagonal because the filter samples each costmap cell's centre.
    threshold = radius + (3*res + costmap_res)*math.sqrt(.5)
    for first in range(0, height, 128):
        last = min(first+128, height)
        ly = (lo[1] + np.arange(first,last)[:,None] + .5) * res
        cols = np.floor((x + c*lx - s*ly - origin[0])/res).astype(int)
        rows = np.floor((y + s*lx + c*ly - origin[1])/res).astype(int)
        inside = (cols>=0) & (cols<w) & (rows>=0) & (rows<h)
        block = out[first:last]
        block[inside] = 255*(distances[rows[inside],cols[inside]] > threshold)
    if not (0 <= -lo[1] < height and 0 <= -lo[0] < width and out[-lo[1],-lo[0]]):
        raise ValueError('Vehicle start is blocked by the selected policy and footprint margin')
    return out, lo*res


def write_mask(directory, robot, policy_data, start, dims, costmap_res):
    distances, origin, res = policy_data
    radius = math.hypot(max(dims['front'],dims['rear']), dims['half_width'])
    pixels, lower = project(distances, origin, res, start, radius, costmap_res)
    h,w = pixels.shape
    file = directory/(robot+'_keepout')
    file.with_suffix('.pgm').write_bytes(f'P5\n{w} {h}\n255\n'.encode() + pixels[::-1].tobytes())
    descriptor = dict(image=file.with_suffix('.pgm').name, resolution=res,
                      origin=[float(lower[0]),float(lower[1]),0.], negate=0,
                      occupied_thresh=.65, free_thresh=.2, mode='trinary')
    file.with_suffix('.yaml').write_text(yaml.safe_dump(descriptor, sort_keys=False))
    occupancy = np.where(pixels,0,100).astype(np.int8)
    expected = dict(width=w,height=h,resolution=res,origin=descriptor['origin'][:2],
                    sha256=hashlib.sha256(occupancy.tobytes()).hexdigest())
    return file.with_suffix('.yaml'), expected


def matches_mask(msg, expected):
    info = msg.info
    p, q = info.origin.position, info.origin.orientation
    return (msg.header.frame_id in ('map', expected.get('frame_id', 'map')) and (info.width,info.height) == (expected['width'],expected['height'])
            and math.isclose(info.resolution, expected['resolution'], rel_tol=1.e-6)
            and np.allclose([p.x,p.y,p.z,q.x,q.y,q.z,q.w], expected['origin']+[0.,0.,0.,0.,1.],
                            atol=1.e-6,rtol=0.)
            and hashlib.sha256(np.asarray(msg.data, dtype=np.int8).tobytes()).hexdigest() == expected['sha256'])


class MaskReadiness:
    """Verify the two latched maps, policies, Nav2 subscribers and current reference points."""
    def __init__(self, expected, scene):
        self.expected = expected
        self.scene = scene
        self.maps = {}
        self.info_ok = dict.fromkeys(expected, False)
        self.connections = dict.fromkeys(expected, False)

    def mask(self, robot, msg):
        if matches_mask(msg, self.expected[robot]):
            self.maps[robot] = np.asarray(msg.data, dtype=np.int8).reshape(msg.info.height, msg.info.width)
        else:
            self.maps.pop(robot, None)

    def info(self, robot, msg):
        self.info_ok[robot] = (msg.type == 0 and msg.base == 0 and msg.multiplier == 1
                               and msg.filter_mask_topic == f'/{robot}/keepout_filter_mask')

    def position_ok(self, robot, world_xy):
        if robot not in self.maps or not np.isfinite(world_xy).all():
            return False
        x,y,yaw = self.scene[robot]
        dx, dy = world_xy[0]-x, world_xy[1]-y
        c,s = math.cos(yaw), math.sin(yaw)
        info = self.expected[robot]
        u,v = info['origin']
        ix = math.floor((c*dx+s*dy-u)/info['resolution'])
        iy = math.floor((-s*dx+c*dy-v)/info['resolution'])
        grid = self.maps[robot]
        return 0 <= iy < grid.shape[0] and 0 <= ix < grid.shape[1] and grid[iy,ix] == 0

    def check_connections(self, node):
        for robot in self.expected:
            topic = f'/{robot}/keepout_filter_mask'
            listeners = {(ep.node_namespace,ep.node_name) for ep in node.get_subscriptions_info_by_topic(topic)}
            costmaps = ('local_costmap','global_costmap')
            self.connections[robot] = (all((f'/{robot}/{k}',k) in listeners for k in costmaps)
                                       and node.count_publishers(topic) == 1
                                       and node.count_publishers(f'/{robot}/keepout_costmap_filter_info') == 1)
