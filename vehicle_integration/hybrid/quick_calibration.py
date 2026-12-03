"""Resolve the YHS profile without editing vehicle.env. Persist only operator measurements."""
import json
import math
import os
from pathlib import Path
import socket
import sys
import tempfile

# Recorded 2026-11-24 /tf_static; the origin of base_link was not recorded.
RECORDED_BASE_LIDAR = [.60, 0., 1.24, 0., 0., 0.]
MOUNT = 'LIDAR_X LIDAR_Y LIDAR_Z LIDAR_ROLL LIDAR_PITCH LIDAR_YAW'.split()


def ask(label):
    if not sys.stdin.isatty():
        raise ValueError('首次缺少实测值，交互标定需要在终端运行 --quick-calibrate：' + label)
    try:
        return input(label + '：').strip()
    except EOFError:
        raise ValueError('未收到标定数据，结束本次启动') from None


def numbers(label, count):
    answer = ask(label)
    try:
        values = [float(v) for v in answer.split()]
    except ValueError as exc:
        raise ValueError(label + '，请输入有效数值') from exc
    if len(values) != count or not all(map(math.isfinite, values)):
        raise ValueError(label + '，需要 {} 个有限数值'.format(count))
    return values


def resolve(probe, data, speed, configured=None, *, interactive=False):
    configured = configured or {}
    if not math.isfinite(speed) or speed <= 0:
        raise ValueError('试验限速必须是有限正数')
    length, width, wheelbase = (probe[k] for k in ('length', 'width', 'wheelbase'))
    if not all(math.isclose(v, target, abs_tol=.01) for v, target in
               zip((length, width, wheelbase), (1.60, .82, .85))):
        raise ValueError('实车尺寸与本场地的 YHS 配置不一致，请核对车辆')
    missing = []
    # Resolve body overhang independently from the state reference point.
    if probe.get('rear_bumper') is not None:
        rear = -probe['rear_bumper'][0]
    elif configured.get('REAR'):
        rear = float(configured['REAR'])
    elif configured.get('FRONT'):
        rear = length - float(configured['FRONT'])
    else:
        if interactive and 'rear' not in data:
            data['rear'], = numbers('实测后轴中心到车尾外缘的距离，米', 1)
        rear = data.get('rear')
    front = None if rear is None else length - rear
    if rear is None:
        missing.append('后轴中心到车尾的距离')
    elif not 0 < rear or front < wheelbase:
        raise ValueError('后悬与实车总长、轴距不一致')

    if probe['axle_center'] is not None:
        ref_x, ref_y = probe['axle_center'][:2]
    elif all(configured.get(k) for k in ('REF_X', 'REF_Y')):
        ref_x, ref_y = float(configured['REF_X']), float(configured['REF_Y'])
    else:
        if interactive and 'ref' not in data:
            answer = ask('rtk.cpp 上报车体中心。确认定位点是车身矩形几何中心请输 center，否则输入后轴到定位点的前、左偏移（米）')
            if answer == 'center':
                data['ref'] = 'center'
            else:
                parts = answer.split()
                if len(parts) != 2:
                    raise ValueError('请提供定位点的前、左偏移两个数值')
                data['ref'] = [float(v) for v in parts]
        if 'ref' not in data:
            missing.append('车态定位点相对后轴的位置')
        elif data['ref'] == 'center':
            if rear is not None:
                ref_x, ref_y = length/2 - rear, 0.
        else:
            ref_x, ref_y = data['ref']

    if probe['base_lidar'] is not None and any(
            abs(a-b) > 1.e-5 for a, b in zip(probe['base_lidar'], RECORDED_BASE_LIDAR)):
        # Never fall back to the old bag after observing a different installation.
        data['recorded_mount'] = False
    mount = probe['axle_lidar']
    if mount is not None and 'manual_mount' in data and any(
            abs(a-b) > 1.e-5 for a, b in zip(mount, data['manual_mount'])):
        data.pop('manual_mount')
    if mount is None and all(configured.get(k) for k in MOUNT):
        mount = [float(configured[k]) for k in MOUNT]
    if mount is None:
        base_lidar = probe['base_lidar']
        if base_lidar is None and probe['lidar_frame'] == 'laser_link' and 'manual_mount' not in data:
            if interactive and 'recorded_mount' not in data:
                data['recorded_mount'] = ask('未收到雷达静态 TF。确认雷达仍按 11 月该车的安装方式固定请输 yes，否则回车输入实测外参') == 'yes'
            if data.get('recorded_mount'):
                base_lidar = RECORDED_BASE_LIDAR
        if base_lidar is not None and 'manual_mount' not in data:
            if interactive and 'base_origin' not in data:
                answer = ask('确认 base_link 与车身前左上同向且原点在地面。后轴地面输 axle，车身几何中心地面输 center，其他情况输 manual')
                if answer not in ('axle', 'center', 'manual'):
                    raise ValueError('无法确定 base_link 原点')
                data['base_origin'] = answer
            if data.get('base_origin') in ('axle', 'center'):
                mount = list(base_lidar)
                if data['base_origin'] == 'center' and rear is not None:
                    mount[0] += length/2 - rear
        if mount is None:
            if interactive and 'manual_mount' not in data:
                data['manual_mount'] = numbers('输入雷达相对后轴中心地面的 x y z roll pitch yaw（米、弧度，以空格分隔）', 6)
            mount = data.get('manual_mount')
    if mount is None:
        missing.append('雷达相对后轴地面的安装位姿')
    elif len(mount) != 6 or mount[2] <= 0:
        raise ValueError('雷达位姿无效，请核对参考帧和离地高度')
    braking = probe.get('braking') or {}
    if configured.get('STOP_MARGIN'):
        margin = float(configured['STOP_MARGIN'])
    elif (isinstance(braking, dict) and braking.get('speed_mps') == speed
          and type(braking.get('margin_m')) in (int, float)):
        margin = braking['margin_m']
    else:
        if interactive and 'margin' not in data:
            data['margin'], = numbers('本车在限速 {:.2f} m/s 下已测得的停车净空，含延迟和余量，米'.format(speed), 1)
        margin = data.get('margin')
    if margin is None:
        missing.append('{:.2f} m/s 下的实测停车净空'.format(speed))
    if missing:
        raise ValueError('未启动双车实验。缺少已核实的数据：' + '、'.join(missing))
    profile = dict(WHEELBASE=wheelbase, FRONT=front, REAR=rear, HALF_WIDTH=width/2,
                   REF_X=ref_x, REF_Y=ref_y, STOP_MARGIN=margin, **dict(zip(MOUNT, mount)))
    if not all(map(math.isfinite, profile.values())) or margin <= 0:
        raise ValueError('标定值必须有限，停车净空必须大于零')
    return {k: str(v) for k, v in profile.items()}


def quick_profile(probe, one, speed, renew=False, configured=None):
    directory = Path.home() / '.config/cav-hybrid'
    path = directory / 'yhs-quick.json'
    identity = [socket.gethostname(), one.get('ROS_MASTER_URI', 'http://localhost:11311'),
                one['STATE_TOPIC'], one['CLOUD_TOPIC'], probe['lidar_frame'], speed,
                probe['length'], probe['width'], probe['wheelbase']]
    data = {}
    if path.exists() and not renew:
        saved = json.loads(path.read_text())
        if saved['vehicle'] == identity:
            data = saved['measurements']
    before = dict(data)
    result = resolve(probe, data, speed, configured, interactive=renew)
    if data != before or renew:
        directory.mkdir(parents=True, exist_ok=True)
        with tempfile.NamedTemporaryFile(mode='w', dir=directory, delete=False) as f:
            json.dump(dict(vehicle=identity, measurements=data), f, allow_nan=False)
        os.replace(f.name, path)
    print('本次使用的车体、雷达和停车参数：' + json.dumps(result, ensure_ascii=False), flush=True)
    return result
