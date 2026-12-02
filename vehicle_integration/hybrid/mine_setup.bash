# Source after the ROS 2 Lyrical underlay. The Docker image already has this overlay.
mine_version=07b1d32e21000d4538b06669213d747669942527
if [[ -r /opt/cav-mine/$mine_version/install/local_setup.bash ]]; then
    mine_prefix=/opt/cav-mine/$mine_version
else
    mine_kit="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
    mine_prefix="${XDG_CACHE_HOME:-$HOME/.cache}/cav-mine/$mine_version"
    mkdir -p "$mine_prefix" || return 1
    (
        flock -x 9 || exit 1
        if [[ ! -f "$mine_prefix/complete" ]]; then
            cd "$mine_prefix" || exit 1
            colcon build --base-paths "$mine_kit/course/src" --merge-install \
                --packages-select hier_explore_core se2_map_merge \
                --cmake-args -DBUILD_TESTING=OFF && touch complete
        fi
    ) 9>"$mine_prefix/build.lock" || return 1
fi
source "$mine_prefix/install/local_setup.bash" || return 1
python3 -c 'from hier_explore_core.geom_kernel import has_cpp_kernel
if not has_cpp_kernel(): raise SystemExit("巡检协调器未加载 C++ 几何模块")' || return 1
