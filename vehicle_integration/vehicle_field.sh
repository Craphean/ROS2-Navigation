#!/usr/bin/env bash
set -eo pipefail
kit="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
root="$(dirname -- "$kit")"

case "${1:-help}" in
    help|-h|--help)
        cat <<'EOF'
用法：bash vehicle_field.sh <操作> [参数]

  prepare [--install-deps] [--profile yhs|custom]
                                 编译、配置实车参数并检查虚拟双车启动
  deps                           用 apt 安装 Ubuntu 20.04 / Noetic 项目依赖
  build                          用系统 Python 3.8 编译两个 Noetic 工作区
  setup [--profile yhs|custom]    交互录入和校验实车参数，写入 vehicle.env
  check [--config PATH]           校验实车配置、启动图和实际传感器，只读
  smoke [--timeout 秒]           在独立 ROS master 上启动两辆虚拟车并检查就绪
  preview [--config PATH]         检查后启动一实一虚手动预览
EOF
        ;;
    prepare)
        shift
        if [[ "${1:-}" == --install-deps ]]; then
            shift
            bash "$kit/vehicle_field.sh" deps
        fi
        bash "$kit/vehicle_field.sh" build
        bash "$kit/vehicle_field.sh" setup "$@"
        exec bash "$kit/vehicle_field.sh" smoke
        ;;
    deps)
        if [[ $# != 1 ]]; then
            echo 'deps 不接受额外参数' >&2
            exit 2
        fi
        if [[ ! -r /etc/os-release ]]; then
            echo '依赖安装入口仅支持 Ubuntu 20.04' >&2
            exit 2
        fi
        source /etc/os-release
        if [[ "${ID:-}" != ubuntu || "${VERSION_ID:-}" != 20.04 ]]; then
            echo '依赖安装入口仅支持 Ubuntu 20.04' >&2
            exit 2
        fi
        apt=(apt-get)
        if (( EUID != 0 )); then apt=(sudo apt-get); fi
        "${apt[@]}" update
        exec "${apt[@]}" install -y \
            build-essential cmake python3-dev python3-venv pybind11-dev \
            python3-numpy python3-scipy python3-opencv python3-yaml python3-psutil python3-pil \
            ros-noetic-ros-base ros-noetic-xacro ros-noetic-gazebo-ros-pkgs \
            ros-noetic-navigation ros-noetic-slam-gmapping ros-noetic-robot-localization \
            ros-noetic-octomap-server ros-noetic-explore-lite ros-noetic-multirobot-map-merge \
            ros-noetic-teb-local-planner ros-noetic-rviz xvfb
        ;;
    build)
        if [[ $# != 1 ]]; then
            echo 'build 不接受额外参数' >&2
            exit 2
        fi
        setup="${ROS1_SETUP:-/opt/ros/noetic/setup.bash}"
        if [[ ! -r "$setup" ]]; then
            echo "找不到 ROS Noetic 环境：$setup。安装命令见仓库 README.md。" >&2
            exit 2
        fi
        source "$setup"
        if [[ "${ROS_VERSION:-}" != 1 || "${ROS_DISTRO:-}" != noetic ]]; then
            echo '需要 ROS Noetic 环境' >&2
            exit 2
        fi
        if ! /usr/bin/python3 -c 'import sys; sys.exit(sys.version_info[:2] != (3, 8))'; then
            echo '需要 Ubuntu 20.04 自带的 /usr/bin/python3（Python 3.8）' >&2
            exit 2
        fi
        echo '[1/2] 编译导航工作区'
        (cd "$root" && catkin_make -DCATKIN_ENABLE_TESTING=OFF \
            -DPYTHON_EXECUTABLE=/usr/bin/python3 -DPython3_EXECUTABLE=/usr/bin/python3)
        echo '[2/2] 编译实车消息和控制器'
        (cd "$kit/ros1_ws" && catkin_make -DCATKIN_ENABLE_TESTING=OFF \
            -DPYTHON_EXECUTABLE=/usr/bin/python3)
        ;;
    setup)
        shift
        exec /usr/bin/python3 "$kit/configure_vehicle.py" "$@"
        ;;
    check|preview)
        exec /usr/bin/python3 "$kit/field_preflight.py" "$@"
        ;;
    smoke)
        shift
        source "$root/scripts/noetic_env.sh"
        exec /usr/bin/python3 "$kit/hybrid/smoke_noetic.py" "$@"
        ;;
    *)
        echo '未知操作。运行 bash vehicle_field.sh --help 查看用法。' >&2
        exit 2
        ;;
esac
