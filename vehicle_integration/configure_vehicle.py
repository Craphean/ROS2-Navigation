#!/usr/bin/env python3
"""交互式生成 Noetic 双车配置。配置文件使用普通 KEY=VALUE 赋值。"""

import argparse
import json
import math
import os
from pathlib import Path
import re
import shlex
import stat
import sys
import tempfile

KIT = Path(__file__).resolve().parent
DEFAULT_CONFIG = KIT / 'vehicle.env'
PROFILES = {
    'yhs': KIT / 'examples/yhs.env',
    'custom': KIT / 'vehicle.env.example',
}
ASSIGNMENT = re.compile(r'\s*(?:export\s+)?([A-Za-z_][A-Za-z0-9_]*)=(.*)')
LITERAL = re.compile(
    r"""(?P<value>(?:'[^']*'|"(?:[^"\\$`]|\\.)*"|[^ \t"'\\$`;|&<>()]|\\.)*)"""
    r"""(?P<comment>[ \t]+\#.*)?[ \t]*"""
)
MEASUREMENTS = {
    'WHEELBASE': '前后轴中心间距（米）',
    'FRONT': '后轴中心到车头最外缘的距离（米）',
    'REAR': '后轴中心到车尾最外缘的距离（米）',
    'HALF_WIDTH': '车体最大宽度的一半（米）',
    'REF_X': '车辆状态上报定位点相对后轴中心的前向偏移（米，前为正）',
    'REF_Y': '车辆状态上报定位点相对后轴中心的横向偏移（米，左为正）',
    'MAX_ANGLE': '前轮最大转角（弧度）',
    'SPEED': '本轮试验限速（米/秒）',
    'STOP_MARGIN': '按本轮限速实测的停车净空（米）',
    'LIDAR_X': '雷达原点相对后轴中心在地面投影的前向偏移（米，前为正）',
    'LIDAR_Y': '雷达原点相对后轴中心在地面投影的横向偏移（米，左为正）',
    'LIDAR_Z': '雷达原点离地高度（米）',
    'LIDAR_ROLL': '雷达安装横滚角（绕 X 轴，弧度）',
    'LIDAR_PITCH': '雷达安装俯仰角（绕 Y 轴，弧度）',
    'LIDAR_YAW': '雷达安装偏航角（绕 Z 轴，弧度）',
}
SCAN_DEFAULTS = {'SCAN_LOW': '0.15', 'SCAN_HIGH': '1.5', 'SCAN_RANGE': '12'}
INPUT_DEFAULTS = {
    'STATE_TOPIC': '/VehicleState',
    'CLOUD_TOPIC': '/rslidar_points',
    'LIDAR_FRAME': 'laser_link',
}


def read_settings(path):
    """Read literal assignments without evaluating commands or shell expansions."""
    lines = Path(path).read_text(encoding='utf-8-sig').splitlines()
    values = {}
    for number, line in enumerate(lines, 1):
        if not line.strip() or line.lstrip().startswith('#'):
            continue
        match = ASSIGNMENT.fullmatch(line)
        if not match:
            raise ValueError(f'{path}:{number} 请使用 KEY=VALUE 格式')
        key, raw = match.groups()
        literal = LITERAL.fullmatch(raw)
        if literal is None:
            raise ValueError(f'{path}:{number} {key} 需要填写字面值，含空格的值请加引号')
        words = shlex.split(literal['value'])
        if key in values:
            raise ValueError(f'{path}:{number} {key} 重复定义')
        values[key] = words[0] if words else ''
    return lines, values


def load_config(path):
    return read_settings(path)[1]


def finite_number(key, value):
    try:
        result = float(value)
    except (ValueError, TypeError) as exc:
        raise ValueError(f'{key} 需要填写数值') from exc
    if not math.isfinite(result):
        raise ValueError(f'{key} 必须是有限数值')
    return result


def site_path(value):
    path = Path(value).expanduser()
    return (KIT / path).resolve()


def validate_config(values):
    """Return normalized settings for the Noetic hybrid launcher."""
    result = {**INPUT_DEFAULTS, **SCAN_DEFAULTS}
    result.update({key: str(value) for key, value in values.items()
                   if value or key not in result})
    front, rear = result.get('FRONT'), result.get('REAR')
    if bool(front) != bool(rear) and result.get('BODY_LENGTH'):
        length = finite_number('BODY_LENGTH', result['BODY_LENGTH'])
        known, missing = ('FRONT', 'REAR') if front else ('REAR', 'FRONT')
        result[missing] = str(round(length - finite_number(known, result[known]), 10))

    missing = [key for key in (*MEASUREMENTS, 'SCENE') if not result.get(key)]
    if missing:
        raise ValueError('请填写实测参数或场地文件 ' + '、'.join(missing))

    dims = {key: finite_number(key, result[key]) for key in (*MEASUREMENTS, *SCAN_DEFAULTS)}
    for key in ('WHEELBASE', 'FRONT', 'REAR', 'HALF_WIDTH', 'SPEED', 'STOP_MARGIN', 'LIDAR_Z'):
        if dims[key] <= 0:
            raise ValueError(f'{key} 必须大于零')
    if dims['WHEELBASE'] > dims['FRONT']:
        raise ValueError('FRONT 必须至少等于 WHEELBASE')
    if not 0 < dims['MAX_ANGLE'] < math.pi / 2:
        raise ValueError('MAX_ANGLE 必须大于 0 且小于 π/2，单位为弧度')
    if not 0 < dims['SCAN_LOW'] < dims['SCAN_HIGH']:
        raise ValueError('扫描高度需满足 0 < SCAN_LOW < SCAN_HIGH')
    if dims['SCAN_RANGE'] <= .5:
        raise ValueError('SCAN_RANGE 必须大于 0.5 米')
    for key in ('STATE_TOPIC', 'CLOUD_TOPIC'):
        if not re.fullmatch(r'/(?:[A-Za-z0-9_]+/)*[A-Za-z0-9_]+', result[key]):
            raise ValueError(f'{key} 需要填写绝对 ROS 话题名，例如 /VehicleState')

    scene = site_path(result['SCENE'])
    if not scene.is_file():
        raise ValueError(f'SCENE 找不到场地文件 {scene}')
    with scene.open(encoding='utf-8-sig') as stream:
        spec = json.load(stream)
    if not isinstance(spec, dict):
        raise ValueError('SCENE 必须是一个 JSON 对象')
    for robot in ('robot1', 'robot2'):
        pose = spec.get(robot)
        if not isinstance(pose, list) or len(pose) != 3:
            raise ValueError(f'SCENE 需要包含 {robot} 的 [x, y, yaw] 起始位姿')
        for value in pose:
            finite_number(f'SCENE 中 {robot} 的起始位姿', value)

    reference = site_path(result['SITE_REFERENCE']) if result.get('SITE_REFERENCE') else None
    if reference is not None and not reference.is_dir():
        raise ValueError(f'SITE_REFERENCE 找不到参考目录 {reference}')
    model = spec.get('model')
    if model in ('reviewed_site_2d', 'bag_observation_2d'):
        if reference is None:
            raise ValueError('栅格场地需要填写同版 SITE_REFERENCE')
        grid = (scene.parent / spec.get('cells', '')).resolve()
        if grid.parent != scene.parent or not grid.is_file():
            raise ValueError('栅格文件必须与 SCENE 位于同一目录')
        if model == 'bag_observation_2d' and not (reference / grid.name).is_file():
            raise ValueError(f'SITE_REFERENCE 缺少 {grid.name}')
        if model == 'reviewed_site_2d':
            absent = [name for name in ('reference.json', 'reference.npz')
                      if not (reference / name).is_file()]
            if absent:
                raise ValueError('SITE_REFERENCE 缺少 ' + '、'.join(absent))
    result['SCENE'] = str(scene)
    if reference is not None:
        result['SITE_REFERENCE'] = str(reference)
    return result


def ask(key, description, default='', optional=False):
    hint = f' [{default}]' if default else '（可留空）' if optional else ''
    if optional and default:
        hint += '（输入 - 清空）'
    while True:
        value = input(f'{key} · {description}{hint}：').strip()
        if value == '-' and optional:
            return ''
        if value or default or optional:
            return value or default
        print('请填写此项。')


def ask_measurement(key, values):
    while True:
        answer = ask(key, MEASUREMENTS[key], values.get(key, ''))
        try:
            finite_number(key, answer)
        except ValueError as exc:
            print(exc)
        else:
            return answer


def collect(values, edit, new):
    result = dict(values)
    print('本配置用于一实一虚双车。距离单位为米，角度单位为弧度。')
    print('数字已填好的项目可回车保留。若车辆或安装有变动，请使用 --edit 逐项核对。')
    if new or edit or not result.get('SCENE'):
        result['SCENE'] = ask('SCENE', '现场场地的 JSON 文件，相对 vehicle_integration 或绝对路径',
                              result.get('SCENE', ''))
        result['SITE_REFERENCE'] = ask('SITE_REFERENCE', '对应场地参考目录',
                                       result.get('SITE_REFERENCE', ''), optional=True)
    scene = site_path(result['SCENE'])
    if scene.is_file() and not result.get('SITE_REFERENCE'):
        spec = json.loads(scene.read_text(encoding='utf-8-sig'))
        if isinstance(spec, dict) and spec.get('model') in ('reviewed_site_2d', 'bag_observation_2d'):
            result['SITE_REFERENCE'] = ask('SITE_REFERENCE', '对应场地参考目录', str(scene.parent))
    for key in MEASUREMENTS:
        if key in ('FRONT', 'REAR') and result.get('BODY_LENGTH'):
            # One measured overhang plus the total length determines the other.
            if key == 'FRONT':
                continue
            if not edit and (result.get('FRONT') or result.get('REAR')):
                continue
            if result.get('FRONT') and not result.get('REAR'):
                result['REAR'] = str(round(finite_number('BODY_LENGTH', result['BODY_LENGTH'])
                                           - finite_number('FRONT', result['FRONT']), 10))
            result['REAR'] = ask_measurement('REAR', result)
            result['FRONT'] = ''
        elif edit or not result.get(key):
            result[key] = ask_measurement(key, result)
    if edit:
        for key, default in INPUT_DEFAULTS.items():
            result[key] = ask(key, '现场 ROS 输入', result.get(key) or default)
        result['DRIVER_NODE'] = ask('DRIVER_NODE', '底盘驱动节点名，用于后续底盘使能',
                                    result.get('DRIVER_NODE', ''), optional=True)
        result['CONTROL_TOPIC'] = ask('CONTROL_TOPIC', '底盘控制话题，用于后续底盘使能',
                                      result.get('CONTROL_TOPIC') or '/Control')
    return result


def save_config(path, lines, values):
    """Keep comments and assignment order and replace the configuration atomically."""
    remaining = dict(values)
    output = []
    for line in lines:
        match = ASSIGNMENT.fullmatch(line)
        if match:
            key = match[1]
            value = remaining.pop(key)
            comment = LITERAL.fullmatch(match[2])['comment'] or ''
            output.append(f'{key}={shlex.quote(value) if value else ""}{comment}')
        else:
            output.append(line)
    output.extend(f'{key}={shlex.quote(value) if value else ""}' for key, value in remaining.items())

    temporary = None
    try:
        with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8', newline='\n',
                                         dir=path.parent, prefix='.' + path.name + '.', delete=False) as stream:
            temporary = Path(stream.name)
            if path.exists():
                os.fchmod(stream.fileno(), stat.S_IMODE(path.stat().st_mode))
            stream.write('\n'.join(output) + '\n')
        temporary.replace(path)
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=DEFAULT_CONFIG, help='配置路径，默认 vehicle.env')
    parser.add_argument('--profile', choices=sorted(PROFILES), default='yhs',
                        help='新建配置的来源，默认 yhs')
    action = parser.add_mutually_exclusive_group()
    action.add_argument('--check', action='store_true', help='只读校验配置和场地文件')
    action.add_argument('--edit', action='store_true', help='逐项核对并修改已有参数')
    args = parser.parse_args()
    path = args.config.expanduser().resolve()
    try:
        if args.check:
            if not path.is_file():
                raise ValueError(f'配置文件不存在 {path}。请先运行配置向导。')
            validate_config(load_config(path))
            print(f'实车配置检查通过 {path}')
            return 0

        new = not path.exists()
        lines, initial = read_settings(PROFILES[args.profile] if new else path)
        if new and args.profile == 'yhs':
            # The source template calls this an estimate and asks the operator to confirm it.
            initial['LIDAR_Z'] = ''
        values = collect(initial, args.edit, new)
        normalized = validate_config(values)
        values.update({key: normalized[key] for key in ('FRONT', 'REAR')})
        save_config(path, lines, values)
    except (EOFError, KeyboardInterrupt):
        print('\n配置已取消，原文件保持原样。', file=sys.stderr)
        return 130
    except (OSError, ValueError, TypeError) as exc:
        print(f'配置未完成，原文件保持原样。{exc}', file=sys.stderr)
        return 2
    print(f'已保存实车配置 {path}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
