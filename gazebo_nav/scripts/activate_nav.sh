#!/usr/bin/env bash
# Robustly activate Nav2 lifecycle nodes after a launch with autostart:=false.
#
# The Nav2 lifecycle managers' change_state calls time out under Fast DDS on
# this host, leaving nodes configured but inactive (no costmaps, no planning).
# The CLI transitions still execute even when the response is not delivered,
# so drive them here with generous timeouts and verify with get_state.
set -u

REPO="${1:-$HOME/workspace/matterport3D2world}"
source /opt/ros/humble/setup.bash >/dev/null 2>&1
source "$REPO/ros2_ws/install/setup.bash" >/dev/null 2>&1
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-1}"
export FASTDDS_BUILTIN_TRANSPORTS="${FASTDDS_BUILTIN_TRANSPORTS:-UDPv4}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-77}"

NODES=(
  map_server
  global_costmap/global_costmap
  local_costmap/local_costmap
  planner_server
  controller_server
  behavior_server
  bt_navigator
  waypoint_follower
  velocity_smoother
  smoother_server
)

state_of() {
  timeout 5 ros2 lifecycle get "/$1" 2>/dev/null | tail -1
}

run_transition() {
  timeout 30 ros2 lifecycle set "/$1" "$2" >/dev/null 2>&1
}

for round in 1 2 3; do
  for n in "${NODES[@]}"; do
    s="$(state_of "$n")"
    case "$s" in
      *active*) continue ;;
      *unconfigured*) run_transition "$n" configure ;;
    esac
    run_transition "$n" activate
  done
  sleep 2
  ok=1
  for n in "${NODES[@]}"; do
    s="$(state_of "$n")"
    case "$s" in
      *active*) ;;
      *) ok=0; echo "not active: $n ($s)" ;;
    esac
  done
  if [ "$ok" -eq 1 ]; then
    echo "all lifecycle nodes active"
    exit 0
  fi
  echo "retrying activation (round $round)"
done
echo "activation failed"
exit 1
