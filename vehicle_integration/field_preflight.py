"""Validate native Noetic vehicle configuration and inspect live inputs."""
import argparse
import os
from pathlib import Path
import signal
import subprocess
import sys

from configure_vehicle import INPUT_DEFAULTS, KIT, MEASUREMENTS, SCAN_DEFAULTS, load_config, validate_config


CONFIG_KEYS = (
    *MEASUREMENTS, *SCAN_DEFAULTS, *INPUT_DEFAULTS,
    'SCENE', 'SITE_REFERENCE', 'BODY_LENGTH', 'ROS1_SETUP', 'CAR_SETUP',
    'ROS_MASTER_URI', 'ROS_IP', 'ROS_HOSTNAME', 'DRIVER_NODE', 'CONTROL_TOPIC', 'YHS_FEEDBACK_TOPIC',
)


def stage(label, command, environment, timeout):
    print(label, flush=True)
    child = subprocess.Popen(command, cwd=KIT, env=environment, start_new_session=True)
    try:
        status = child.wait(timeout=timeout)
    except (subprocess.TimeoutExpired, KeyboardInterrupt) as exc:
        try:
            os.killpg(child.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        child.wait()
        if isinstance(exc, KeyboardInterrupt):
            raise
        raise RuntimeError(f'{label}超时。请核对 ROS master 地址和网络。') from None
    if status != 0:
        raise RuntimeError(f'{label}失败（退出码 {status}）。请查看上方第一条错误。')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=('check', 'preview'))
    parser.add_argument('--config', type=lambda value: Path(value).expanduser(), default=KIT / 'vehicle.env')
    args = parser.parse_args()
    try:
        if not args.config.is_file():
            raise ValueError(f'找不到配置文件 {args.config}。请先运行 bash vehicle_field.sh setup。')
        values = validate_config(load_config(args.config))
        if sys.version_info[:2] != (3, 8):
            raise ValueError('实车检查需要 Ubuntu 20.04 的系统 Python 3.8（/usr/bin/python3）。')
        environment = dict(os.environ)
        for flag in ('CAV_HYBRID_AUTO', 'CAV_HYBRID_MANUAL', 'CAV_LINK_DIR', 'CAV_QUICK_PROBE', 'PATH_OUTPUT'):
            environment.pop(flag, None)
        for key in CONFIG_KEYS:
            if values.get(key):
                environment[key] = values[key]
            elif key in values:
                environment.pop(key, None)
        environment['KIT'] = str(KIT)
        environment['CAV_HYBRID_MANUAL'] = '1'
        environment['CAV_CHECK_PREVIEW'] = '1'
        print(f'[1/3] 车辆参数和场地文件通过：{args.config}', flush=True)
        worker = ['bash', str(KIT / 'hybrid/run_stack.sh')]
        stage('[2/3] 检查 Noetic 工作区和实际启动图', worker + ['verify'], environment, 45)
        stage('[3/3] 只读检查 ROS master、VehicleState 和雷达', worker + ['inputs'], environment, 35)
        print('通过：配置、启动图和实车输入均可用。', flush=True)
        if args.mode == 'preview':
            os.chdir(KIT)
            os.execve(sys.executable, [sys.executable, str(KIT / 'hybrid/start_team.py'), 'preview'], environment)
        return 0
    except (OSError, ValueError, RuntimeError) as exc:
        print(f'检查未通过：{exc}', file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        return 130


if __name__ == '__main__':
    raise SystemExit(main())
