#!/usr/bin/env python3
"""Check the two-robot Noetic launch on an isolated loopback ROS master."""
import argparse
import json
import math
import os
from pathlib import Path
import shutil
import signal
import socket
import subprocess
import sys
import tempfile
import threading
import time
import xmlrpc.client

from team_sync import ROBOTS


HERE = Path(__file__).resolve().parent


def private_master():
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        sock.bind(('127.0.0.1', 0))
        port = sock.getsockname()[1]
    return port, f'http://127.0.0.1:{port}'


class TimedTransport(xmlrpc.client.Transport):
    def make_connection(self, host):
        conn = super().make_connection(host)
        conn.timeout = .5
        return conn


def process_identity(pid):
    # /proc/<pid>/stat contains a parenthesized executable name with possible spaces.
    try:
        fields = Path(f'/proc/{pid}/stat').read_text().rsplit(')', 1)[1].split()
    except (OSError, IndexError):
        return None
    if fields[0] != 'Z':
        return int(fields[1]), int(fields[3]), fields[19]
    return None


def owned_by(pid, root_pid):
    while pid > 1:
        if pid == root_pid:
            return True
        identity = process_identity(pid)
        if identity is None:
            return False
        parent, session, _ = identity
        if session == root_pid:
            return True
        pid = parent
    return False


def wait_for_master(core, uri, deadline):
    with xmlrpc.client.ServerProxy(uri, transport=TimedTransport()) as master:
        while time.monotonic() < deadline:
            if core.poll() is not None:
                raise RuntimeError(f'临时 roscore 已退出，状态码 {core.returncode}')
            try:
                code, _, pid = master.getPid('/noetic_smoke')
            except (OSError, xmlrpc.client.Error):
                time.sleep(.1)
                continue
            if code == 1:
                if not owned_by(pid, core.pid):
                    raise RuntimeError('临时端口已被另一 ROS master 占用，重新运行即可')
                return
            time.sleep(.1)
    raise RuntimeError('临时 roscore 启动超时')


def start(command, env, log):
    with log.open('wb') as output:
        return subprocess.Popen(command, cwd=str(HERE), env=env, stdin=subprocess.DEVNULL,
                                stdout=output, stderr=subprocess.STDOUT, start_new_session=True)


def stop(proc):
    if proc is None:
        return
    # roslaunch normally shuts down node processes through their process monitors.
    # Keep identities for this launch's descendants in case a child needs escalation.
    children = {}
    for folder in Path('/proc').iterdir():
        if folder.name.isdigit():
            pid = int(folder.name)
            if pid != proc.pid and owned_by(pid, proc.pid):
                identity = process_identity(pid)
                if identity:
                    children[pid] = identity[2]
    deadline = time.monotonic() + 12.
    if proc.poll() is None:
        try:
            os.killpg(proc.pid, signal.SIGINT)
            proc.wait(timeout=max(0., deadline - time.monotonic()))
        except ProcessLookupError:
            pass
        except subprocess.TimeoutExpired:
            try:
                os.killpg(proc.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            proc.wait()
    while children and time.monotonic() < deadline:
        children = {pid: t for pid, t in children.items() if identity_matches(pid, t)}
        if children:
            time.sleep(.1)
    for pid, started in children.items():
        if identity_matches(pid, started):
            try:
                os.kill(pid, signal.SIGKILL)
            except ProcessLookupError:
                pass


def identity_matches(pid, started):
    identity = process_identity(pid)
    return identity is not None and identity[2] == started


def nonempty_grid(msg):
    return (msg.info.width > 0 and msg.info.height > 0 and msg.info.resolution > 0
            and len(msg.data) == msg.info.width * msg.info.height)


class Observer:
    def __init__(self, rospy):
        from actionlib_msgs.msg import GoalStatusArray
        from nav_msgs.msg import OccupancyGrid, Odometry
        from sensor_msgs.msg import LaserScan
        from std_msgs.msg import String

        self.received = {}
        self.status, self.status_time = {}, 0.
        self.lock = threading.Lock()
        self.topics = {'/map': 4.}
        self.subscribers = [rospy.Subscriber('/team/status', String, self.team_status, queue_size=1)]
        self.subscribers.append(rospy.Subscriber('/map', OccupancyGrid, self.observe,
                                                 ('/map', nonempty_grid), queue_size=1))
        for robot in ROBOTS:
            for name, kind, age, valid in [
                ('scan', LaserScan, 1., lambda m: bool(m.ranges) and m.header.stamp.to_sec() > 0),
                ('odom', Odometry, 1., lambda m: bool(m.header.frame_id) and m.header.stamp.to_sec() > 0),
                ('shared_map', OccupancyGrid, 4., nonempty_grid),
                ('move_base/status', GoalStatusArray, 2., lambda m: True),
            ]:
                topic = f'/{robot}/{name}'
                self.topics[topic] = age
                self.subscribers.append(rospy.Subscriber(topic, kind, self.observe,
                                                         (topic, valid), queue_size=1))

    def observe(self, message, topic_and_validation):
        topic, valid = topic_and_validation
        if valid(message):
            with self.lock:
                self.received[topic] = time.monotonic()

    def team_status(self, message):
        try:
            status = json.loads(message.data)
        except (TypeError, ValueError):
            return
        if isinstance(status, dict):
            with self.lock:
                self.status, self.status_time = status, time.monotonic()

    def check(self, now):
        with self.lock:
            missing = [t for t, age in self.topics.items() if now - self.received.get(t, 0.) > age]
            if now - self.status_time > 3.:
                missing.append('/team/status')
            elif not self.status.get('ready'):
                missing += self.status.get('missing') or ['/team/status.ready']
            if self.status.get('coordinator'):
                raise RuntimeError('手动模式下出现了探索协调器')
            if self.status.get('failure'):
                raise RuntimeError(f'双车启动失败：{self.status["failure"]}')
            return missing


def wait_for_team(core, team, observer, deadline):
    stable_since = None
    missing = ['/team/status']
    while time.monotonic() < deadline:
        if core.poll() is not None:
            raise RuntimeError(f'临时 roscore 已退出，状态码 {core.returncode}')
        if team.poll() is not None:
            raise RuntimeError(f'双车 roslaunch 已退出，状态码 {team.returncode}')
        now = time.monotonic()
        missing = observer.check(now)
        if missing:
            stable_since = None
        elif stable_since is None:
            stable_since = now
        elif now - stable_since >= 1.5:
            return
        time.sleep(.15)
    raise RuntimeError('双车就绪检查超时。待就绪：' + (', '.join(missing) or '稳定数据流'))


def show_log_tail(log):
    if not log.is_file():
        return
    with log.open('rb') as stream:
        stream.seek(max(0, log.stat().st_size - 16000))
        lines = stream.read().decode('utf-8', errors='replace').splitlines()
    if lines:
        print(f'{log.name} 最后 {min(len(lines), 20)} 行', file=sys.stderr)
        print('\n'.join(lines[-20:]), file=sys.stderr)


def timed_out(_signum, _frame):
    raise TimeoutError('双车启动检查超过时限')


def interrupted(_signum, _frame):
    raise KeyboardInterrupt


def main():
    cli = argparse.ArgumentParser(description='在独立的本机 ROS master 检查两辆虚拟车能否启动')
    cli.add_argument('--timeout', type=float, default=90., metavar='秒')
    cli.add_argument('--log-dir', type=Path, help='保存每次检查日志的父目录')
    args = cli.parse_args()
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        cli.error('--timeout 必须是正数')
    if sys.platform != 'linux' or os.getenv('ROS_DISTRO') != 'noetic':
        cli.error('请在 Ubuntu 上加载 ROS Noetic 工作区后运行')
    for executable in ('roscore', 'roslaunch'):
        if not shutil.which(executable):
            cli.error(f'找不到 {executable}，请加载 ROS Noetic 环境')

    if args.log_dir:
        args.log_dir.mkdir(parents=True, exist_ok=True)
    logs = Path(tempfile.mkdtemp(prefix='cav-noetic-smoke-', dir=args.log_dir)).resolve()
    core_log, team_log = logs / 'roscore.log', logs / 'team.log'
    port, uri = private_master()
    env = {key: value for key, value in os.environ.items() if not key.startswith('CAV_')}
    env.update(ROS_MASTER_URI=uri, ROS_IP='127.0.0.1', ROS_HOSTNAME='127.0.0.1', ROS_NAMESPACE='/',
               ROS_HOME=str(logs), ROS_LOG_DIR=str(logs / 'ros'), PYTHONUNBUFFERED='1')
    os.environ.update(env)
    print(f'正在检查两辆虚拟车。临时 ROS master {uri}', flush=True)

    core = team = ros = None
    signal.signal(signal.SIGTERM, interrupted)
    signal.signal(signal.SIGALRM, timed_out)
    deadline = time.monotonic() + args.timeout
    signal.setitimer(signal.ITIMER_REAL, args.timeout + 1.)
    try:
        core = start(['roscore', '-p', str(port)], env, core_log)
        wait_for_master(core, uri, min(deadline, time.monotonic() + 12.))
        import rospy
        ros = rospy
        ros.init_node('noetic_smoke', disable_signals=True)
        observer = Observer(ros)
        team = start([sys.executable, str(HERE / 'noetic_team.py'), '--mode', 'simulation', '--manual'],
                     env, team_log)
        wait_for_team(core, team, observer, deadline)
        print('通过。两辆虚拟车的扫描、里程计、共享地图、TF 和 move_base 均就绪。')
        return 0
    except KeyboardInterrupt:
        print('已取消双车启动检查。', file=sys.stderr)
        return 130
    except (OSError, RuntimeError, ImportError) as exc:
        print(f'未通过。{exc}', file=sys.stderr)
        show_log_tail(team_log)
        show_log_tail(core_log)
        return 1
    finally:
        signal.setitimer(signal.ITIMER_REAL, 0.)
        try:
            stop(team)
        finally:
            try:
                if ros is not None:
                    ros.signal_shutdown('smoke check complete')
            finally:
                stop(core)
                print(f'日志 {logs}')


if __name__ == '__main__':
    raise SystemExit(main())
