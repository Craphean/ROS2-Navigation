"""Compile the shipped C++ controller and replay inputs. Only roscpp transport is stubbed."""
import math
from pathlib import Path
import subprocess
import sys
import tempfile

SRC = Path(__file__).resolve().parents[1] / 'ros1_ws/src'
CAV = SRC / 'cav_control'
sys.path.insert(0, str(CAV / 'scripts'))
from motion import local_arc


ROS = r"""
#pragma once
#include <functional>
#include <memory>
#include <vector>
#include <string>
#include <iostream>
#include <cmath>
#include <iomanip>
#define ROS_ERROR(...) ((void)0)
#define ROS_WARN_THROTTLE(...) ((void)0)
#define ROS_INFO_THROTTLE(...) ((void)0)
namespace ros {
inline double clock_s = 0;
inline bool running = true;
inline std::function<void()> on_spin;
template<class M> inline std::function<void(const std::shared_ptr<const M>&)> receive;
struct Time { static Time now() {return {};} double toSec() const {return clock_s;}
              static bool isSimTime(){return false;} };
struct Publisher {template<class M> void publish(const M& m) {
  std::cout << std::setprecision(15) << "OUT " << m.speed_cmd << " "
            << m.steering_cmd_front_wheel << " " << m.gear_cmd << "\n"; }};
struct Subscriber {};
struct NodeHandle {
  NodeHandle(std::string ns=""){}
  template<class M> Publisher advertise(const char*,int){return {};}
  template<class M,class T> Subscriber subscribe(const char*, int,
    void (T::*f)(const std::shared_ptr<const M>&), T* obj) {
    receive<M> = [=](const auto& m) { (obj->*f)(m); }; return {};
  }
  template<class T> void getParam(const char*,T&) {}
  template<class T> void param(std::string key,T& value,T def) {
    value = key=="local_arc" ? static_cast<T>(true) : def; }
};
struct Rate {Rate(int){} void sleep(){}};
inline void spinOnce(){on_spin();}
inline bool ok(){return running;}
inline void init(int,char**,const char*){}
inline void shutdown(){}
}
"""
DRIVER = r"""
#define main vehicle_main
#include "main.cpp"
#undef main
int main(int argc, char** argv) {
  ros::on_spin = [] {
    int n;
    auto s = std::make_shared<cav_msgs::VehicleState>();
    auto p = std::make_shared<cav_msgs::PlanedPath>();
    if (!(std::cin >> ros::clock_s >> s->timestamp >> s->x >> s->y >> s->heading >>
          s->speed_x >> s->wheelbase >> p->timestamp >> p->Go >> p->Estop >> n)) {
      ros::running=false; return;
    }
    for(int i=0;i<n;++i) {
      cav_msgs::Point q;
      std::cin >> q.t >> q.x >> q.y >> q.v >> q.heading >> q.cr;
      p->planedPath.push_back(q);
    }
    ros::receive<cav_msgs::VehicleState>(s);
    ros::receive<cav_msgs::PlanedPath>(p);
  };
  return vehicle_main(argc,argv);
}
"""


def make_messages(tmp):
    folder = tmp / 'cav_msgs'
    folder.mkdir()
    known = {'float64': 'double', 'int16': 'int16_t', 'int32': 'int32_t',
             'int64': 'int64_t', 'string': 'std::string', 'bool': 'bool',
             'Point[]': 'std::vector<Point>'}
    for name in ('Point', 'PlanedPath', 'VehicleState', 'Control'):
        header = ['#pragma once', '#include <cstdint>', '#include <string>', '#include <vector>',
                  '#include <memory>']
        if name == 'PlanedPath':
            header.append('#include "Point.h"')
        header += ['namespace cav_msgs {', 'struct ' + name + ' {',
                   'using ConstPtr = std::shared_ptr<const ' + name + '>;']
        for line in (SRC/'cav_msgs/msg'/f'{name}.msg').read_text().splitlines():
            line = line.partition('#')[0].strip()
            if line:
                kind, field = line.split()
                header.append(f'{known[kind]} {field}{{}};')
        (folder/f'{name}.h').write_text('\n'.join(header + ['}; }']))


def run_feedback(binary):
    """Toy upstream goal + bicycle plant; feed actual C++ output back as next state."""
    car = subprocess.Popen([str(binary)], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                           text=True, bufsize=1)
    x = y = yaw = speed = 0.
    target = 1.2
    stopped = 0
    try:
        for tick in range(250):
            stamp = 200 + .04 * tick
            # Cancel while moving, stay stopped briefly, then issue a fresh goal.
            paused = 22 <= tick < 32
            requested = 0. if paused or x >= target - .015 else min(.3, 1.5 * (target - x))
            omega = .12 * requested
            pts = local_arc(x, y, yaw, 1., requested, omega, .4, .4)
            data = [stamp, stamp, x, y, yaw, speed, 1., stamp, int(bool(pts)),
                    0 if pts else 3, len(pts)]
            for pt in pts:
                data.extend(pt)
            car.stdin.write(' '.join(map(str, data)) + '\n')
            car.stdin.flush()
            for line in car.stdout:
                if line.startswith('OUT '):
                    break
            else:
                raise RuntimeError('Controller exited early')
            speed, steer, _ = map(float, line.split()[1:])
            if paused:
                assert speed == 0.
            yaw += speed * math.tan(steer) * .04
            x += speed * math.cos(yaw) * .04
            y += speed * math.sin(yaw) * .04
            if x >= target - .015 and speed == 0.:
                stopped += 1
                if stopped == 5:
                    break
        assert stopped == 5 and y > .04, (x, y, stopped)
        print(f'Kinematic feedback replay: stopped at x={x:.3f}, y={y:.3f} m; '
              f'10 pause ticks and 5 terminal stop ticks verified.')
    finally:
        car.stdin.close()
        car.stdout.read()
        car.stdout.close()
        car.wait(timeout=3)


def main():
    with tempfile.TemporaryDirectory() as directory:
        tmp = Path(directory)
        make_messages(tmp)
        (tmp/'ros').mkdir()
        (tmp/'ros/ros.h').write_text(ROS)
        (tmp/'driver.cpp').write_text(DRIVER)
        includes = [tmp, CAV/'include', CAV/'src', *(p for p in (CAV/'src').iterdir() if p.is_dir())]
        subprocess.run(['c++','-std=c++17', *['-I'+str(p) for p in includes],
                        str(tmp/'driver.cpp'), *map(str,(CAV/'src').glob('*/*.cpp')),
                        '-o',str(tmp/'controller')], check=True)
        frames, expected = [], []

        def frame(v, w, measured=0., age=0., path_age=0., wheelbase=1., offset=0., truncate=None):
            now = 100 + .04 * len(frames)
            x, y, h = 442664.5, 4428704.8, math.pi/2
            points = local_arc(x, y, h, 1., v, w, .4, .4)
            if truncate is not None:
                points = points[:truncate]
            fields = [now, now-age, x+offset, y, h, measured, wheelbase, now-path_age,
                      int(bool(points) or truncate is not None), 0 if (points or truncate is not None) else 3, len(points)]
            for pt in points:
                fields.extend(pt)
            frames.append(' '.join(map(str, fields)))
            moving = len(points) > 40 and age <= .25 and path_age <= .25 and wheelbase > 0 and not offset
            expected.append((v, math.atan(w/v)) if moving else (0.,0.))

        frame(.3, 0.)
        frame(.3,.06)
        frame(.04,-.01)  # crawl; old endpoint and low-speed rules would suppress this
        frame(0.,0.)     # final stop after reaching/cancelling a goal
        frame(.25,.05)
        frame(.25,.05,age=.30)
        frame(.25,.05,path_age=.30)
        frame(.25,.05,wheelbase=0.)
        frame(.25,.05,offset=5.)
        frame(-.2,0.)
        frame(0.,.3)
        frame(.25,.05)
        for count in (0, 1):
            frame(.25,.05)
            frame(.25,.05,truncate=count)
        data = subprocess.run([str(tmp/'controller')],input='\n'.join(frames)+'\n',
                              capture_output=True,text=True,check=True)
        rows = [list(map(float, line.split()[1:])) for line in data.stdout.splitlines() if line.startswith('OUT ')]
        assert len(rows) == len(frames)+1  # final EOF tick
        for i, ((v, angle), (actual_v, actual_angle, gear)) in enumerate(zip(expected, rows)):
            assert abs(actual_v-v)<1e-9 and abs(actual_angle-angle)<1e-9, (i,rows[i],expected[i])
            if v:
                assert gear == 4
        print(f'{len(frames)} input frames passed against the compiled C++ control loop.')
        run_feedback(tmp/'controller')


if __name__ == '__main__':
    main()
