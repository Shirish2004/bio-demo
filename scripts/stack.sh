#!/usr/bin/env bash
# Starts or stops the ROS side (Zenoh router, robot bringup, Nav2) as whole
# process groups, so no node outlives its launch.
#   pixi run up | pixi run down
set -uo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
run="$root/outputs/stack"
mkdir -p "$run"
ready_robot="activated gripper_controller"
ready_moveit="You can start planning"
ready_nav="lifecycle_manager_navigation.*Managed nodes are active"
abort_nav="Aborting bringup"
ready_sam3="Serving .* on service segment"
ready_cgn="Service ready: .*generate_grasps"
sam3_ws="$root/../sam3_ros"
cgn_ws="$root/../contact_graspnet_ros"
timeout_s=180

stop_group() {
    local pidfile="$run/$1.pgid"
    [[ -f "$pidfile" ]] || return 0
    local pgid; pgid=$(cat "$pidfile")
    if kill -0 -- "-$pgid" 2>/dev/null; then
        kill -INT -- "-$pgid" 2>/dev/null
        for _ in $(seq 1 20); do kill -0 -- "-$pgid" 2>/dev/null || break; sleep 0.5; done
        kill -KILL -- "-$pgid" 2>/dev/null
    fi
    rm -f "$pidfile"
}

start_group() {
    local name=$1; shift
    # The pid file is written from inside the new session, so it always holds the group id
    # (setsid forks when the caller is a group leader, e.g. an interactive shell job).
    setsid bash -c 'echo $$ > "$0"; exec "$@"' "$run/$name.pgid" "$@" > "$run/$name.log" 2>&1 < /dev/null &
    for _ in $(seq 1 20); do [[ -s "$run/$name.pgid" ]] && break; sleep 0.1; done
}

wait_for() {
    local log=$1 pattern=$2 fail=${3:-"process has died"}
    for _ in $(seq 1 $((timeout_s / 2))); do
        grep -qE "$pattern" "$log" && return 0
        grep -qE "$fail" "$log" && { echo "✗ $(basename "$log"): $(grep -m1 -E "$fail" "$log")"; return 1; }
        sleep 2
    done
    echo "✗ $(basename "$log"): timed out waiting for $pattern"; return 1
}

case "${1:-}" in
    down)
        for g in sam3 graspnet nav robot zenoh; do stop_group "$g"; done
        pkill -f "ros2cli.daemon" 2>/dev/null
        echo "✓ stack down"
        ;;
    up)
        "$0" down > /dev/null
        start_group zenoh ros2 run rmw_zenoh_cpp rmw_zenohd
        sleep 2
        start_group robot ros2 launch bio_demo robot.launch.py rviz:="${RVIZ:-true}"
        wait_for "$run/robot.log" "$ready_robot" || exit 1
        wait_for "$run/robot.log" "$ready_moveit" || exit 1
        if grep -qE '^navigator:\s*nav2' "$root/configs/modes.yaml"; then
            start_group nav ros2 launch bio_demo nav.launch.py
            wait_for "$run/nav.log" "$ready_nav" "$abort_nav|process has died" || exit 1
        fi
        # Perception servers run in their own pixi environments, on this ROS domain.
        if grep -qE '^detector:\s*sam3' "$root/configs/modes.yaml"; then
            start_group sam3 env -u PIXI_PROJECT_MANIFEST -u CONDA_PREFIX pixi run --manifest-path "$sam3_ws/pixi.toml" -e sam3 \
                bash -c "cd '$sam3_ws' && source install/setup.bash && export RMW_IMPLEMENTATION=rmw_zenoh_cpp ROS_DOMAIN_ID=$ROS_DOMAIN_ID && ros2 launch sam3_ros sam3_server.launch.py"
            wait_for "$run/sam3.log" "$ready_sam3" "Traceback|process has died" || exit 1
        fi
        if grep -qE '^grasper:\s*(contact_graspnet|graspnet_guided)' "$root/configs/modes.yaml"; then
            start_group graspnet env -u PIXI_PROJECT_MANIFEST -u CONDA_PREFIX pixi run --manifest-path "$cgn_ws/pixi.toml" -e jazzy \
                bash -c "cd '$cgn_ws' && source install/jazzy/setup.bash && export RMW_IMPLEMENTATION=rmw_zenoh_cpp ROS_DOMAIN_ID=$ROS_DOMAIN_ID && ros2 launch contact_graspnet_ros graspnet.launch.py config_dir:=$root/configs/graspnet"
            wait_for "$run/graspnet.log" "$ready_cgn" "Traceback|process has died" || exit 1
        fi
        echo "✓ stack up (logs in $run)"
        ;;
    *) echo "usage: $0 up|down"; exit 2 ;;
esac
