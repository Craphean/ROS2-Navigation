"""Score the merged world map against a frozen free-space reference, offline."""
import argparse
from dataclasses import dataclass
import hashlib
import json
import math
from pathlib import Path

import numpy as np


@dataclass
class Reference:
    x: np.ndarray
    y: np.ndarray
    metadata: dict

    @classmethod
    def load(cls, folder):
        info = json.loads((folder/'reference.json').read_text())
        grid = folder/'reference.npz'
        if hashlib.sha256(grid.read_bytes()).hexdigest() != info['reference_npz_sha256']:
            raise ValueError('Reference checksum mismatch')
        with np.load(grid, allow_pickle=False) as arrays:
            mask = arrays['eligible']
            if mask.dtype != np.bool_ or list(mask.shape) != info['shape']:
                raise ValueError('Invalid reference mask or dimensions')
            rows, cols = np.nonzero(mask)
        if len(cols) == 0 or len(cols) != info['eligible_count']:
            raise ValueError('Invalid reference area')
        res = float(info['resolution'])
        ox, oy = info['origin']
        if not math.isfinite(res) or res <= 0 or not all(map(math.isfinite, (ox, oy))):
            raise ValueError('Invalid reference geometry')
        return cls(ox+(cols+.5)*res, oy+(rows+.5)*res, info)

    def count_free(self, msg):
        if msg.header.frame_id.strip('/') != self.metadata['frame_id']:
            raise ValueError('Map frame differs from reference, expected ' + self.metadata['frame_id'])
        g = msg.info
        p, q = g.origin.position, g.origin.orientation
        norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w
        if (not math.isfinite(norm) or abs(norm-1)>1e-3 or abs(q.x)+abs(q.y)>1e-4
                or not all(map(math.isfinite,(p.x, p.y, g.resolution))) or g.resolution <= 0):
            raise ValueError('Invalid planar map geometry')
        if not g.width or not g.height or len(msg.data) != g.width*g.height:
            raise ValueError('Invalid map shape')
        yaw = 2*math.atan2(q.z, q.w)
        c, s = math.cos(yaw), math.sin(yaw)
        dx, dy = self.x-p.x, self.y-p.y
        cols = np.floor((c*dx+s*dy)/g.resolution).astype(np.int64)
        rows = np.floor((-s*dx+c*dy)/g.resolution).astype(np.int64)
        valid = (cols>=0) & (rows>=0) & (cols<g.width) & (rows<g.height)
        observed = np.asarray(msg.data)[rows[valid]*g.width + cols[valid]]
        # Match the course coordinator's free-cell classification.
        return int(np.count_nonzero((observed>=0) & (observed<20)))


def score(reference, records, duration):
    if not math.isfinite(duration) or duration <= 0:
        raise ValueError('duration must be positive')
    total = reference.metadata['eligible_count']
    t0 = first90 = end = latest_count = latest_time = None
    prestart_seen = False
    start_observed = False
    latest_prestart = None
    series = []
    previous = None
    failure = None

    def sample(stamp, count):
        nonlocal first90, latest_time, latest_count
        latest_time, latest_count = stamp, count
        elapsed = (stamp-t0)*1e-9
        if first90 is None and 10*count>=9*total:
            first90 = elapsed
        if not series or series[-1]['free_cells'] != count:
            series.append({'seconds':elapsed, 'free_cells':count, 'fraction':count/total})

    for topic, stamp, msg in records:
        if previous is not None and stamp < previous:
            raise ValueError('Bag receive times are out of order')
        previous = stamp
        if end is not None and stamp > end:
            break
        if topic == '/team/status':
            status = json.loads(msg.data)
            if t0 is None:
                if status.get('ready') is True and status.get('coordinator') is True:
                    t0 = stamp
                    start_observed = prestart_seen
                    end = stamp + round(duration*1e9)
                    if latest_prestart is not None:
                        sample(stamp, reference.count_free(latest_prestart))
                else:
                    prestart_seen = True
            if t0 is not None and status.get('failure'):
                failure = status['failure']
        elif topic == '/map':
            if t0 is None:
                latest_prestart = msg
            else:
                sample(stamp, reference.count_free(msg))

    window_complete = bool(end is not None and previous is not None and previous>=end)
    map_at_end = bool(window_complete and latest_time is not None and (end-latest_time)<=4e9)
    # team_world publishes fresh heartbeat snapshots at 1 Hz when its inputs remain unchanged.
    incomplete = []
    if not start_observed:
        incomplete.append('start_transition_missing')
    if not window_complete:
        incomplete.append('recording_short_or_no_start')
    if latest_count is None:
        incomplete.append('no_map')
    if window_complete and not map_at_end:
        incomplete.append('end_map_missing')
    return {'scene_sha256':reference.metadata['scene_sha256'],
            'reference_sha256':reference.metadata['reference_npz_sha256'],
            'eligible_cells':total, 'origin_frame':reference.metadata['frame_id'],
            'duration_s':duration, 't0_bag_ns':t0, 't0_rule':'first ready and coordinator status (bag receive time)',
            'free_value_range':[0,19], 'window_complete':window_complete,
            'run_status':'incomplete' if incomplete else ('failed' if failure else 'complete'),
            'incomplete_reasons':incomplete, 'team_failure':failure,
            'last_map_s':None if latest_time is None else (latest_time-t0)*1e-9,
            'final_coverage':latest_count/total if map_at_end and start_observed else None,
            'last_observed_coverage':None if latest_count is None else latest_count/total,
            't90_s':first90 if start_observed else None, 'coverage_changes':series}


def read_bag(folder):
    import rosbag2_py
    from nav_msgs.msg import OccupancyGrid
    from std_msgs.msg import String
    from rclpy.serialization import deserialize_message
    import yaml
    metadata = yaml.safe_load((folder/'metadata.yaml').read_text())['rosbag2_bagfile_information']
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(folder),storage_id=metadata['storage_identifier']),
                rosbag2_py.ConverterOptions('', ''))
    types = {'/map': OccupancyGrid, '/team/status':String}
    expected = {'/map':'nav_msgs/msg/OccupancyGrid', '/team/status':'std_msgs/msg/String'}
    actual = {m.name:m.type for m in reader.get_all_topics_and_types()}
    for topic, name in expected.items():
        if actual.get(topic) != name:
            raise ValueError(f'Bag needs {topic} ({name})')
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(types)))
    while reader.has_next():
        topic, raw, stamp = reader.read_next()
        yield topic, stamp, deserialize_message(raw,types[topic])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--reference', type=Path, required=True)
    parser.add_argument('--bag', type=Path, required=True)
    parser.add_argument('--duration', type=float, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args=parser.parse_args()
    result = score(Reference.load(args.reference), read_bag(args.bag), args.duration)
    args.output.write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    print(json.dumps({k:result[k] for k in ('run_status','final_coverage','t90_s')}))


if __name__ == '__main__':
    main()
