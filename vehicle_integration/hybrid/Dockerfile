FROM ros:lyrical-ros-base
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-lyrical-navigation2 ros-lyrical-nav2-bringup ros-lyrical-slam-toolbox \
    ros-lyrical-ament-cmake-python ros-lyrical-sensor-msgs-py \
    build-essential cmake python3-dev python3-colcon-common-extensions pybind11-dev \
    python3-numpy python3-scipy python3-opencv python3-yaml \
    && rm -rf /var/lib/apt/lists/*
WORKDIR /opt/cav-mine/07b1d32e21000d4538b06669213d747669942527
COPY course/src ./src
RUN bash -ec 'source /opt/ros/lyrical/setup.bash; colcon build --merge-install --cmake-args -DBUILD_TESTING=OFF; source install/local_setup.bash; python3 -c "from hier_explore_core.geom_kernel import has_cpp_kernel; assert has_cpp_kernel()"; test -x install/lib/se2_map_merge/se2_map_merge_node'
