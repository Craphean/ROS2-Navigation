"""Exercise the actual ROS 1 message handshake before either navigation stack starts."""
import json
import math
import os
from pathlib import Path
import sys

import rospy
from cav_msgs.msg import PlanedPath, Point, VehicleState
from sensor_msgs.msg import PointCloud2

from cloud_scan import xyz_fields
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'ros1_ws/src/cav_control/scripts'))
from link import fresh


def check():
    rospy.init_node('check_hybrid_inputs', anonymous=True)
    for cls, expected in (
        (VehicleState, '66d93e01fe7d910289d2565124742db5'),
        (Point, '6f9a468bcb79a1dd903443b966005c5d'),
        (PlanedPath, 'c81ebe469d3c8540c20f292a56d467d8'),
    ):
        if cls._md5sum != expected:
            raise ValueError('{} 消息定义不匹配，车端 {}，课程 {}'.format(cls._type, cls._md5sum, expected))
    print('cav_msgs/PlanedPath 与课程订阅端定义一致，MD5 ' + PlanedPath._md5sum, flush=True)
    if rospy.get_param('/use_sim_time', False):
        raise ValueError('现场运行需要 /use_sim_time=false')
    if os.environ.get('CAV_CHECK_PREVIEW') == '1':
        code, reason, graph = rospy.get_master().getSystemState()
        if code != 1:
            raise ValueError(reason)
        pubs = dict(graph[0])
        for topic in ('/robot1/cav/PlanedPath', '/robot1/scan', '/robot1/odom',
                      '/robot1/cav/cmd_vel', '/robot2/scan', '/team/status', '/map'):
            if pubs.get(topic):
                raise ValueError(f'预览话题 {topic} 已由 {pubs[topic]} 发布，请先停止旧导航进程。')
    if os.environ.get('CAV_HYBRID_AUTO') == '1':
        output, driver = os.environ['CONTROL_TOPIC'], os.environ['DRIVER_NODE']
        code, reason, graph = rospy.get_master().getSystemState()
        if code != 1:
            raise ValueError(reason)
        pubs, subs, services = map(dict, graph)
        for topic in (output, '/robot1/cav/control_preview', '/robot1/cav/VehicleState', '/robot1/cav/PlanedPath'):
            if pubs.get(topic):
                raise ValueError('话题已有发布者 {} {}'.format(topic, pubs[topic]))
        if driver not in subs.get(output, []):
            raise ValueError('底盘节点 {} 未订阅 {}'.format(driver, output))
        fb_topic = os.environ.get('YHS_FEEDBACK_TOPIC')
        if fb_topic:
            from yhs_can_msgs.msg import ctrl_fb
            if set(pubs.get(fb_topic, [])) != {driver}:
                raise ValueError('需由 {} 独立发布 {}'.format(driver, fb_topic))
            sample = rospy.wait_for_message(fb_topic, ctrl_fb, timeout=5)
            print('{} 已收到 CAN 反馈，mode={} gear={}'.format(
                fb_topic, sample.ctrl_fb_mode, sample.ctrl_fb_gear), flush=True)
        if '/cav_drive_gate/arm' in services:
            raise ValueError('已有底盘解锁服务在运行')
    for name, cls in [(os.environ['STATE_TOPIC'], VehicleState), (os.environ['CLOUD_TOPIC'], PointCloud2)]:
        for _ in range(2):
            msg = rospy.wait_for_message(name, cls, timeout=8)
            stamp = msg.timestamp if cls is VehicleState else msg.header.stamp.to_sec()
            if not fresh(stamp, rospy.get_time()):
                raise ValueError(name + ' 采样时间过旧或超前，请核对车端时钟')
            if cls is VehicleState:
                if not (msg.wheelbase > 0 and all(math.isfinite(v) for v in (
                        msg.wheelbase, msg.x, msg.y, msg.heading, msg.speed_x, msg.speed_y, msg.yaw_rate))):
                    raise ValueError(name + ' 位姿、速度或轴距无效')
                state = msg
                detail = '轴距 {:.3f} m'.format(msg.wheelbase)
            else:
                xyz_fields(msg)
                lidar_frame = msg.header.frame_id.lstrip('/')
                detail = '{} 点，frame={}'.format(msg.width * msg.height, msg.header.frame_id)
                expected = os.environ.get('LIDAR_FRAME')
                if expected and msg.header.frame_id.lstrip('/') != expected.lstrip('/'):
                    raise ValueError('点云 frame 与配置不符: ' + detail)
            if _ == 0:
                first = stamp
            elif stamp <= first:
                raise ValueError(name + ' 采样时间没有前进')
        print('{}  {}  {}'.format(name, cls._type, detail), flush=True)

    if os.environ.get('CAV_QUICK_PROBE'):
        from quick_probe import snapshot
        report = snapshot(state, lidar_frame)
        Path(os.environ['CAV_QUICK_PROBE']).write_text(json.dumps(report, allow_nan=False))


if __name__ == '__main__':
    try:
        check()
    except (OSError, ValueError, rospy.ROSException) as exc:
        sys.exit(f'实车输入检查失败：{exc}')
