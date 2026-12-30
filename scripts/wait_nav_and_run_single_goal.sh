#!/usr/bin/env bash
# Wait for the navigation lifecycle to become active, then immediately run the
# single-goal mission. The mission itself waits for map->base_footprint TF.
#
# Usage:
#   ros2 run nav_mission wait_nav_and_run_single_goal.sh \
#       <nav2-launch.log> <output-rel-path> [goal_x goal_y goal_yaw]
set -u -o pipefail

LOG="${1:?usage: $0 <nav2-launch.log> <output-rel-path> [goal_x goal_y goal_yaw]}"
OUTPUT="${2:?usage: $0 <nav2-launch.log> <output-rel-path> [goal_x goal_y goal_yaw]}"
GOAL_X="${3:-2.0}"
GOAL_Y="${4:-0.0}"
GOAL_YAW="${5:-0.0}"

echo "Waiting for navigation manager 'Managed nodes are active' in $LOG ..."
OK=0
for _ in $(seq 1 1800); do
    if [ -f "$LOG" ] && grep -q 'lifecycle_manager_navigation.*Managed nodes are active' "$LOG" 2>/dev/null; then
        OK=1
        break
    fi
    sleep 0.2
done
if [ "$OK" -ne 1 ]; then
    echo "ERROR: navigation lifecycle did not become active within 6 minutes."
    exit 1
fi
echo "Nav2 navigation lifecycle is active; waiting for TF inside the mission script."
sleep 0.5

NAV_WS="${NAV_WS:-$HOME/nav_ws}"
set +u
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
# shellcheck disable=SC1091
source "$NAV_WS/install/setup.bash"
set -u
exec ros2 run nav_mission single_goal.py --ros-args \
  -p "goal_x:=${GOAL_X}" -p "goal_y:=${GOAL_Y}" -p "goal_yaw:=${GOAL_YAW}" \
  -p "output:=${OUTPUT}"
