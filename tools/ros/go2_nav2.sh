#!/usr/bin/env bash
# Invoke with bash in Ubuntu-22.04 WSL. One launch per ROS domain.
# V1 default: --site factory_hall (ROS_DOMAIN_ID=42 live / 43 replay).
# V2 support: --site factory_v2   (ROS_DOMAIN_ID=45 live / 46 replay).
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/../.."
source /opt/ros/humble/setup.bash

site="factory_hall"
if [[ "${1:-}" == "--site" ]]; then
    if [[ $# -lt 2 ]]; then
        echo 'Usage: go2_nav2.sh [--site factory_hall|factory_v2] {mapping|navigation|save|demo|check|calibrate|supervisor|camera}' >&2
        exit 2
    fi
    site="$2"
    shift 2
else
    for arg in "$@"; do
        case "$arg" in
            site:=*) site="${arg#site:=}" ;;
        esac
    done
fi

case "$site" in
    factory_hall) default_domain=42 ;;
    factory_v2)   default_domain=45 ;;
    *)
        echo "Unsupported site: $site (expected factory_hall or factory_v2)" >&2
        exit 2
        ;;
esac

export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-$default_domain}
# Use Fast DDS UDP for these WSL processes.
export FASTRTPS_DEFAULT_PROFILES_FILE=${FASTRTPS_DEFAULT_PROFILES_FILE:-"$PWD/tools/ros/go2_fastdds_udp.xml"}
case "${1:-}" in
    mapping|navigation)
        mode=$1
        shift
        has_site_arg=0
        for arg in "$@"; do
            [[ "$arg" == site:=* ]] && has_site_arg=1
        done
        extra=()
        [[ "$has_site_arg" == 0 ]] && extra=("site:=$site")
        exec flock --nonblock --no-fork "/tmp/go2-nav2-${ROS_DOMAIN_ID}.lock" \
            ros2 launch tools/ros/go2_nav2.launch.py "mode:=$mode" "${extra[@]}" "$@"
        ;;
    save)
        if [[ $# != 2 || -e "$2.yaml" || -e "$2.pgm" ]]; then
            echo 'Usage: go2_nav2.sh [--site SITE] save NEW_MAP_PREFIX' >&2
            exit 2
        fi
        mkdir -p "$(dirname "$2")"
        exec ros2 run nav2_map_server map_saver_cli -f "$2" --fmt pgm --free 0.196 --occ 0.65 \
            --ros-args -p use_sim_time:=true -p map_subscribe_transient_local:=true
        ;;
    demo|check|calibrate)
        cmd=$1
        shift
        exec python3 tools/ros/go2_nav2_run.py "$cmd" --site "$site" "$@"
        ;;
    supervisor)
        shift
        exec python3 tools/ros/obstacle_supervisor.py "$@"
        ;;
    camera)
        shift
        exec python3 tools/ros/camera_bridge_node.py "$@"
        ;;
    *)
        echo 'Usage: go2_nav2.sh [--site factory_hall|factory_v2] {mapping|navigation|save|demo|check|calibrate|supervisor|camera}' >&2
        exit 2
        ;;
esac
