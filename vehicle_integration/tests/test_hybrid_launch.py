"""Inspect the actual launch graph without requiring Linux ROS launch libraries."""
import contextlib
import hashlib
import importlib.util
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import types
import unittest
from unittest.mock import patch

import yaml
import numpy as np

HYBRID = Path(__file__).resolve().parents[1] / 'hybrid'


class LaunchValue:
    def __init__(self, value):
        self.value = value

    def perform(self, context):
        return context[self.value]


class Action:
    def __init__(self, *args, **kwargs):
        self.args = args
        self.__dict__.update(kwargs)


def fake_module(**objects):
    obj = types.ModuleType('launch_test_double')
    obj.__dict__.update(objects)
    return obj


def load_graph():
    modules = {
        'ament_index_python': fake_module(),
        'ament_index_python.packages': fake_module(get_package_share_directory=lambda name: '/ros/' + name),
        'launch': fake_module(LaunchDescription=Action),
        'launch.actions': fake_module(**{n: Action for n in [
            'DeclareLaunchArgument', 'EmitEvent', 'ExecuteProcess', 'GroupAction',
            'IncludeLaunchDescription', 'OpaqueFunction']}),
        'launch.events': fake_module(Shutdown=Action),
        'launch.launch_description_sources': fake_module(PythonLaunchDescriptionSource=Action),
        'launch.substitutions': fake_module(LaunchConfiguration=LaunchValue),
    }
    spec = importlib.util.spec_from_file_location('dual_launch', HYBRID / 'hybrid.launch.py')
    module = importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules, modules), patch.object(sys, 'path', list(sys.path)):
        spec.loader.exec_module(module)
    return module


def hardware_profile(speed):
    return {
        'collision_monitor': {'ros__parameters': {'enabled': True, 'cmd_vel_out_topic': 'cav/cmd_vel'}},
        'slam_toolbox': {'ros__parameters': {'scan_topic': 'scan'}},
        'robot1': {'slam_toolbox': {'ros__parameters': {'throttle_scans': 1}}},
        'robot2': {'slam_toolbox': {'ros__parameters': {'throttle_scans': 2}}},
        'controller_server': {'ros__parameters': {'FollowPath': {
            'motion_model': 'ackermann', 'vx_min': 0.0, 'vx_max': speed, 'ackermann': {'min_turning_r': 2.2}}}},
        'global_costmap': {'global_costmap': {'ros__parameters': {
            'static_layer': {}, 'plugins': ['static_layer', 'inflation_layer']}}},
        'local_costmap': {'local_costmap': {'ros__parameters': {
            'voxel_layer': {}, 'footprint': json.dumps([[1.25, .4], [1.25, -.4], [-.35, -.4], [-.35, .4]])}}},
    }


class DualGraph(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        root = Path(temp.name)
        (root/'scripts').mkdir()
        (root/'config').mkdir()
        for file in ['scripts/multi_robot_coordinator.py', 'config/coordinator_params.yaml',
                     'config/octomap_params.yaml']:
            (root/file).touch()
        for robot, speed in [('a', .4), ('b', .3)]:
            (root/(robot+'.yaml')).write_text(yaml.safe_dump(hardware_profile(speed)))
        self.ctx = dict(course=str(root), vehicle_params=str(root/'a.yaml'), robot2_params=str(root/'b.yaml'),
                        scene=str(HYBRID/'example_scene.json'), robot1_wheelbase='1.0', robot2_wheelbase='1.0',
                        scan_range='12.0', projected_scan='false', publish_odom='true', explore='true', use_3d_gain='false',
                        site_reference='', site_keepout_policy='reviewed')
        self.mod = load_graph()

    @contextlib.contextmanager
    def build(self, mode, **kw):
        ctx = dict(self.ctx, mode=mode)
        ctx.update(kw)
        cleanup = []
        with patch.object(self.mod.atexit, 'register', side_effect=lambda fn: cleanup.append(fn)), \
                patch.object(sys, 'path', [str(HYBRID),*sys.path]):
            try:
                graph = self.mod.start(ctx)
            except Exception:
                for fn in cleanup:
                    fn()
                raise
        paths = [Path(dict(a.actions[0].launch_arguments)['params_file']) for a in graph if hasattr(a, 'actions')]
        try:
            yield graph
        finally:
            for fn in cleanup:
                fn()
            self.assertTrue(all(not f.exists() for f in paths))

    def test_simulation_both_virtual_scoped_navigation_and_gate(self):
        with self.build('simulation') as graph:
            procs = [a for a in graph if hasattr(a, 'cmd')]
            self.assertEqual(sum('virtual_robot.py' in ' '.join(a.cmd) for a in procs), 2)
            self.assertFalse(any('ros2_nav.py' in ' '.join(a.cmd) for a in procs))
            self.assertEqual([a.name for a in procs if a.name in ('team_gate','se2_map_merge')],
                             ['se2_map_merge', 'team_gate'])
            nav = [a for a in graph if hasattr(a, 'actions')]
            self.assertEqual(len(nav), 2)
            for n, group in enumerate(nav, 1):
                self.assertTrue(group.scoped)
                args = dict(group.actions[0].launch_arguments)
                self.assertEqual((args['namespace'], args['use_sim_time']), (f'robot{n}', 'False'))
                self.assertEqual(args['use_keepout_zones'], 'False')
                cfg = yaml.safe_load(Path(args['params_file']).read_text())
                self.assertEqual(cfg['collision_monitor']['ros__parameters']['cmd_vel_out_topic'], 'cav/nav_cmd_vel')
                self.assertEqual(cfg[f'robot{n}']['slam_toolbox']['ros__parameters']['throttle_scans'], n)
                self.assertNotIn(f'robot{3-n}', cfg)
                speed = .4 if n == 1 else .3
                self.assertIn(f'speed:={speed}', next(a.cmd for a in procs if a.name == f'robot{n}_virtual_robot'))

    def test_two_input_hybrid_graph(self):
        with self.build('hybrid', projected_scan='true') as graph:
            args = {a.name:a.cmd for a in graph if hasattr(a, 'cmd')}
            self.assertCountEqual(args, ['ros2_nav','ros2_scan','robot2_virtual_robot','se2_map_merge','team_gate'])
            self.assertIn('explore:=true', args['team_gate'])
            self.assertIn('require_cav:=true', args['team_gate'])
            self.assertIn('publish_per_robot_shared_map:=true', args['se2_map_merge'])
            for group in [a for a in graph if hasattr(a, 'actions')]:
                cfg = yaml.safe_load(Path(dict(group.actions[0].launch_arguments)['params_file']).read_text())
                self.assertEqual(cfg['global_costmap']['global_costmap']['ros__parameters']['static_layer']['map_topic'], 'shared_map')
                self.assertEqual(cfg['local_costmap']['local_costmap']['ros__parameters']['voxel_layer']['observation_sources'], 'scan')
            self.assertEqual(len([a for a in graph if hasattr(a, 'actions')]), 2)

    def test_hybrid_single_real_edge_and_octomap(self):
        with self.build('hybrid', explore='false', use_3d_gain='true') as graph:
            procs = [a for a in graph if hasattr(a, 'cmd')]
            self.assertCountEqual([a.name for a in procs],
                ['ros2_nav','robot2_virtual_robot','team_octomap','team_world','se2_map_merge','team_gate'])
            args = {a.name:a.cmd for a in procs}
            self.assertIn('cloud_in:=/team/points', args['team_octomap'])
            self.assertIn('relay_points:=true', args['team_world'])
            self.assertIn('explore:=false', args['team_gate'])
            self.assertTrue(all(a.on_exit for a in procs))
            self.assertFalse(any('multi_robot_coordinator.py' in ' '.join(a.cmd) for a in procs))

    def test_packaged_defaults_and_physical_profile(self):
        with self.build('simulation', course=str(HYBRID.parent/'course'), vehicle_params='', robot2_params='') as graph:
            self.assertEqual(len([a for a in graph if hasattr(a, 'actions')]), 2)
        with self.assertRaisesRegex(ValueError, 'measured geometry'):
            with self.build('hybrid', vehicle_params=''):
                pass
        field_scene = Path(self.ctx['course'])/'field.json'
        field_scene.write_text(json.dumps({'model':'reviewed_site_2d'}))
        with self.assertRaisesRegex(ValueError, 'site_reference'):
            with self.build('hybrid',scene=str(field_scene)):
                pass

    def test_input_configs_survive(self):
        source = Path(self.ctx['vehicle_params'])
        original = source.read_bytes()
        with self.build('simulation', robot2_params=''):
            self.assertEqual(source.read_bytes(), original)
        self.assertEqual(source.read_bytes(), original)

    def test_reviewed_filters_and_gate_in_both_namespaces(self):
        folder = Path(self.ctx['course'])
        spec = json.loads((HYBRID/'example_scene.json').read_text())
        spec['pcd_sha256'] = 'c'*64
        scene = folder/'scene.json'
        scene.write_text(json.dumps(spec))
        all_inside = np.ones((100,100), dtype=bool)
        archive = folder/'reference.npz'
        np.savez_compressed(archive,roi=all_inside,no_go=~all_inside,reviewed_unknown=~all_inside)
        meta = dict(shape=[100,100],origin=[-20,-20],resolution=.4,frame_id='world',
                    pcd_sha256=spec['pcd_sha256'],reference_npz_sha256=hashlib.sha256(archive.read_bytes()).hexdigest(),
                    robot_starts={r:spec[r][:2] for r in ('robot1','robot2')})
        (folder/'reference.json').write_text(json.dumps(meta))
        with self.build('simulation',course=str(HYBRID.parent/'course'),vehicle_params='',robot2_params='',
                        scene=str(scene),site_reference=str(folder)) as graph:
            gate = next(a for a in graph if getattr(a,'name','')=='team_gate')
            file = json.loads(next(v.split(':=',1)[1] for v in gate.cmd if v.startswith('site_masks:=')))
            contract = json.loads(Path(file).read_text())
            self.assertEqual(contract['policy'],'reviewed')
            for group in (a for a in graph if hasattr(a,'actions')):
                args = dict(group.actions[0].launch_arguments)
                robot = args['namespace']
                self.assertIn(robot,contract['masks'])
                self.assertEqual(args['use_keepout_zones'],'True')
                self.assertEqual(Path(args['keepout_mask']).stem,robot+'_keepout')
                profile = yaml.safe_load(Path(args['params_file']).read_text())
                for key in ('global_costmap','local_costmap'):
                    filt = profile[key][key]['ros__parameters']['keepout_filter']
                    self.assertTrue(filt['enabled'])
                    self.assertFalse(filt['override_lethal_cost'])
                    self.assertEqual(filt['filter_info_topic'],f'/{robot}/keepout_costmap_filter_info')


if __name__ == '__main__':
    unittest.main()
