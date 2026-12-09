"""Supervise the native ROS Noetic hardware edge and exploration team."""
import fcntl
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time

KIT = Path(__file__).resolve().parents[1]
WORKER = ['bash', str(KIT / 'hybrid/run_stack.sh')]
MEASURES = ('WHEELBASE MAX_ANGLE SPEED FRONT REAR HALF_WIDTH STOP_MARGIN REF_X REF_Y '
            'LIDAR_X LIDAR_Y LIDAR_Z LIDAR_ROLL LIDAR_PITCH LIDAR_YAW').split()


def selected(names):
    return {key: os.environ[key] for key in names.split() if os.environ.get(key)}


def stop_group(pid, sig):
    try:
        os.killpg(pid, sig)
    except ProcessLookupError:
        pass


def start_trial_recording(directory, env):
    parent = Path(directory).expanduser().resolve(strict=True)
    run = Path(tempfile.mkdtemp(prefix=time.strftime('trial-%Y%m%d-%H%M%S-'), dir=parent))
    topics = list(dict.fromkeys([
        env['STATE_TOPIC'], env['CLOUD_TOPIC'], env['CONTROL_TOPIC'],
        env.get('YHS_FEEDBACK_TOPIC') or '/ctrl_fb',
        '/tf', '/tf_static', '/team/status', '/robot1/scan', '/robot2/scan',
        '/robot1/odom', '/robot2/odom', '/robot1/plan', '/robot2/plan',
        '/robot1/move_base/goal', '/robot2/move_base/goal',
        '/robot1/cav/nav_cmd_vel', '/robot1/cav/cmd_vel',
        '/robot1/cav/VehicleState', '/robot1/cav/control_preview', '/robot1/cav/PlanedPath',
    ]))
    values = {key: env[key] for key in (*MEASURES, 'SCAN_RANGE', 'SCAN_LOW', 'SCAN_HIGH',
                                       'SCENE', 'SITE_REFERENCE', 'DRIVER_NODE',
                                       'STATE_TOPIC', 'CLOUD_TOPIC', 'CONTROL_TOPIC') if key in env}
    (run / 'settings.json').write_text(json.dumps(values, indent=2) + '\n', encoding='utf-8')
    if 'SCENE' in values:
        (run / 'scene.json').write_bytes(Path(values['SCENE']).read_bytes())
    bag = run / 'trial.bag'
    recorder = subprocess.Popen(WORKER + ['record', '-O', str(bag), *topics],
                                env=env, start_new_session=True)
    try:
        deadline = time.monotonic() + 5.
        while recorder.poll() is None and time.monotonic() < deadline:
            if bag.with_suffix('.bag.active').is_file():
                print('短程试跑录包：' + str(bag), flush=True)
                return recorder
            time.sleep(.05)
        raise RuntimeError('录包没有就绪，控制器未启动：' + str(bag))
    except BaseException:
        stop_group(recorder.pid, signal.SIGINT)
        try:
            recorder.wait(timeout=5.)
        except subprocess.TimeoutExpired:
            stop_group(recorder.pid, signal.SIGKILL)
            recorder.wait()
        raise


def supervise(edge, team, controller=None, record_directory=None):
    children = []
    recorder = None
    try:
        if record_directory:
            recorder = start_trial_recording(record_directory, {**edge[1], 'SCENE': team[1]['SCENE']})
        for cmd, env in ([edge, controller, team] if controller else [edge, team]):
            children.append(subprocess.Popen(cmd, env=env, start_new_session=True))
        while all(child.poll() is None for child in children) and (recorder is None or recorder.poll() is None):
            time.sleep(.1)
        raise RuntimeError('一个实验进程已退出，请查看上方首条错误；本轮双车实验已停止。')
    finally:
        for child in children:
            stop_group(child.pid, signal.SIGTERM)
        until = time.monotonic() + 5.
        for child in children:
            try:
                child.wait(timeout=max(0., until - time.monotonic()))
            except subprocess.TimeoutExpired:
                pass
        for child in children:
            stop_group(child.pid, signal.SIGKILL)
            child.wait()
        if recorder is not None:
            stop_group(recorder.pid, signal.SIGINT)
            try:
                recorder.wait(timeout=8.)
            except subprocess.TimeoutExpired:
                stop_group(recorder.pid, signal.SIGKILL)
                recorder.wait()
                print('录包未能正常结束，请检查 .bag.active 文件。', file=sys.stderr)


def run(mode):
    common = dict(os.environ, KIT=str(KIT))
    one = dict(common, STATE_TOPIC='/VehicleState', CLOUD_TOPIC='/rslidar_points',
               LIDAR_FRAME='laser_link')
    one.update(selected('STATE_TOPIC CLOUD_TOPIC LIDAR_FRAME ROS1_SETUP CAR_SETUP ROS_MASTER_URI ROS_IP ROS_HOSTNAME'))
    if mode == '--check-inputs':
        return subprocess.run(WORKER + ['inputs'], env=one).returncode

    geometry = selected(' '.join(MEASURES))
    quick = mode in ('--quick', '--quick-calibrate')
    if quick:
        from quick_calibration import quick_profile
        with tempfile.TemporaryDirectory(prefix='cav-quick-') as probe_dir:
            report = Path(probe_dir) / 'sensors.json'
            subprocess.run(WORKER + ['inputs'], env=dict(one, CAV_QUICK_PROBE=str(report)), check=True)
            profile = quick_profile(json.loads(report.read_text()), one, float(geometry['SPEED']),
                                    renew=mode == '--quick-calibrate', configured=geometry)
        if mode == '--quick-calibrate':
            print('标定检查完成。用 --quick 启动一实一虚。', flush=True)
            return 0
        geometry.update(profile)
        mode = '--publish-path'
    length = os.getenv('BODY_LENGTH')
    if length and bool(geometry.get('FRONT')) != bool(geometry.get('REAR')):
        known, other = ('FRONT', 'REAR') if 'FRONT' in geometry else ('REAR', 'FRONT')
        geometry[other] = str(float(length) - float(geometry[known]))
    missing = [key for key in MEASURES if key not in geometry]
    if not os.getenv('SCENE'):
        missing.append('SCENE')
    if mode == '--auto' and not os.getenv('DRIVER_NODE'):
        missing.append('DRIVER_NODE（用 rostopic info /Control 核对底盘订阅节点）')
    if missing:
        raise ValueError('请在 vehicle.env 填写 ' + ', '.join(missing))
    scan = {'SCAN_RANGE': '12', 'SCAN_LOW': '0.15', 'SCAN_HIGH': '1.5'}
    scan.update(selected('SCAN_RANGE SCAN_LOW SCAN_HIGH'))
    dims = {k: float(v) for k, v in {**geometry, **scan}.items()}
    if (not all(map(math.isfinite, dims.values())) or not 0 < dims['MAX_ANGLE'] < math.pi/2
            or not 0 < dims['WHEELBASE'] <= dims['FRONT']
            or min(dims[k] for k in ('HALF_WIDTH', 'SPEED', 'STOP_MARGIN', 'REAR', 'LIDAR_Z')) <= 0
            or not 0 < dims['SCAN_LOW'] < dims['SCAN_HIGH'] or dims['SCAN_RANGE'] <= .15):
        raise ValueError('车体、雷达或扫描参数超出范围，见 一键双车.md')
    scene = Path(os.environ['SCENE']).expanduser().resolve(strict=True)
    if not scene.is_file():
        raise ValueError('SCENE 需要指定场地 JSON 文件')
    site = os.getenv('SITE_REFERENCE')
    two = {**common, **geometry, **scan, 'SCENE': str(scene)}
    if mode == 'preview' or (mode == '--auto' and os.getenv('CAV_FIELD_TRIAL') == '1'):
        two['CAV_HYBRID_MANUAL'] = '1'
    if site:
        site = Path(site).expanduser().resolve(strict=True)
        if not site.is_dir():
            raise ValueError('SITE_REFERENCE 需要指定评估目录')
        two['SITE_REFERENCE'] = str(site)
    if mode == '--auto':
        if scene == KIT / 'hybrid/example_scene.json':
            raise ValueError('自动驾驶需要与现场对齐的 SCENE')
        control = os.getenv('CONTROL_TOPIC') or '/Control'
        driver = os.environ['DRIVER_NODE']
        if not driver.startswith('/') or not control.startswith('/') or control == '/robot1/cav/control_preview':
            raise ValueError('请填写底盘订阅节点和独立的绝对控制话题')
        one.update(CAV_HYBRID_AUTO='1', CONTROL_TOPIC=control, DRIVER_NODE=driver)
        one.update(selected('YHS_FEEDBACK_TOPIC'))
        if driver == '/cav_bywire_fr':
            one.setdefault('YHS_FEEDBACK_TOPIC', '/ctrl_fb')
        two['CAV_HYBRID_AUTO'] = '1'
    spec = json.loads(scene.read_text())
    if spec.get('model') in ('reviewed_site_2d', 'bag_observation_2d'):
        if not site:
            raise ValueError('栅格场地需要填写同版 SITE_REFERENCE')
        grid = (scene.parent / spec['cells']).resolve(strict=True)
        if grid.parent != scene.parent or not grid.is_file():
            raise ValueError('复核场地的格网文件应位于 scene.json 同一目录')
    lockdir = Path.home() / '.cache'
    lockdir.mkdir(exist_ok=True)
    with (lockdir / 'cav-hybrid.lock').open('a') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise RuntimeError('一键双车程序已在运行')
        # A first-run measurement may take time. Recheck the live inputs under the lock.
        subprocess.run(WORKER + ['inputs'], env=one, check=True)
        with tempfile.TemporaryDirectory(prefix='cav-team.', dir='/tmp') as runtime:
            output = '/PlanedPath' if mode == '--publish-path' else '/robot1/cav/PlanedPath'
            one.update(geometry, **scan, PATH_OUTPUT=output, CAV_LINK_DIR=runtime)
            two['CAV_LINK_DIR'] = runtime
            team = (WORKER + ['team'], two)
            print('实车输入 {}、{}；轨迹输出 {}。按 Ctrl+C 结束。'.format(
                one['STATE_TOPIC'], one['CLOUD_TOPIC'], output), flush=True)
            controller = None
            if mode == '--auto':
                controller = (WORKER + ['controller'], one)
                print('自动驾驶已选择。双车 ready 后由现场人员静止解锁，解锁前协调器等待。', flush=True)
            record_directory = (os.getenv('CAV_FIELD_BAG_DIR') if controller and
                                os.getenv('CAV_FIELD_TRIAL') == '1' else None)
            supervise((WORKER + ['edge'], one), team, controller, record_directory)
    return 0


def terminate(*_):
    raise KeyboardInterrupt


if __name__ == '__main__':
    signal.signal(signal.SIGTERM, terminate)
    try:
        sys.exit(run(sys.argv[1]))
    except KeyboardInterrupt:
        sys.exit(130)
    except (OSError, ValueError, RuntimeError, subprocess.CalledProcessError) as exc:
        sys.exit(str(exc))
