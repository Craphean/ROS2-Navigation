"""Supervise the ROS 1 hardware edge and the native or containerized ROS 2 team."""
import fcntl
import json
import math
import os
from pathlib import Path
import shutil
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


def supervise(edge, team, container=None, controller=None):
    children = []
    try:
        for cmd, env in ([edge, controller, team] if controller else [edge, team]):
            children.append(subprocess.Popen(cmd, env=env, start_new_session=True))
        while all(child.poll() is None for child in children):
            time.sleep(.1)
        raise RuntimeError('一个实验进程已退出，请查看上方首条错误；本轮双车实验已停止。')
    finally:
        for child in children:
            stop_group(child.pid, signal.SIGTERM)
        if container:
            subprocess.run(['docker', 'stop', '-t', '4', container], stdout=subprocess.DEVNULL,
                           stderr=subprocess.DEVNULL, check=False)
        until = time.monotonic() + 5.
        for child in children:
            try:
                child.wait(timeout=max(0., until - time.monotonic()))
            except subprocess.TimeoutExpired:
                pass
        for child in children:
            stop_group(child.pid, signal.SIGKILL)
            child.wait()


def run(mode):
    common = {'HOME': str(Path.home()), 'PATH': '/usr/local/bin:/usr/bin:/bin',
              'LANG': os.getenv('LANG') or 'C.UTF-8', 'KIT': str(KIT)}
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
    two = {**common, **geometry, **scan, 'SCENE': str(scene),
           **selected('ROS2_SETUP ROS_DOMAIN_ID')}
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
    assets = [scene]
    spec = json.loads(scene.read_text())
    if spec.get('model') in ('reviewed_site_2d', 'bag_observation_2d'):
        if not site:
            raise ValueError('栅格场地需要填写同版 SITE_REFERENCE')
        grid = (scene.parent / spec['cells']).resolve(strict=True)
        if grid.parent != scene.parent or not grid.is_file():
            raise ValueError('复核场地的格网文件应位于 scene.json 同一目录')
        assets.append(grid)
    if site:
        assets.append(site)
    image = os.getenv('ROS2_IMAGE')
    if not image and not Path(two.get('ROS2_SETUP', '/opt/ros/lyrical/setup.bash')).is_file():
        image = 'cav-hybrid:mine-07b1d32e'
    if image and (not shutil.which('docker') or subprocess.run(
            ['docker', 'image', 'inspect', image], stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL).returncode):
        raise RuntimeError('找不到本机 ROS 2 环境或 Docker 镜像 ' + image + '。首次构建见 一键双车.md。')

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
            container = None
            if image:
                container = Path(runtime).name
                docker = ['docker', 'run', '--rm', '--init', '--name', container,
                          '--network', 'host', '--ipc', 'host', '--user', f'{os.getuid()}:{os.getgid()}',
                          '-v', f'{KIT}:{KIT}:ro', '-v', f'{runtime}:{runtime}']
                for path in assets:
                    if path != KIT and KIT not in path.parents:
                        docker.extend(['-v', f'{path}:{path}:ro'])
                two['HOME'] = '/tmp'
                for key, value in two.items():
                    if key != 'PATH':
                        docker.extend(['-e', f'{key}={value}'])
                team = (docker + [image] + WORKER + ['team'], None)
            print('实车输入 {}、{}；轨迹输出 {}。按 Ctrl+C 结束。'.format(
                one['STATE_TOPIC'], one['CLOUD_TOPIC'], output), flush=True)
            controller = None
            if mode == '--auto':
                controller = (WORKER + ['controller'], one)
                print('自动驾驶已选择。双车 ready 后由现场人员静止解锁，解锁前协调器等待。', flush=True)
            supervise((WORKER + ['edge'], one), team, container, controller)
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
