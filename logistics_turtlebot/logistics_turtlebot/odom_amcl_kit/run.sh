#!/usr/bin/env bash
set -e
cd "$(dirname "$0")"
export PYTHONDONTWRITEBYTECODE=1
case "$1" in
  plan|help|""|-h|--help) exec /usr/bin/python3 -s mission.py "$@" ;;
esac
source /opt/ros/humble/setup.bash
if [[ -f ~/turtlebot3_ws/install/setup.bash ]]; then source ~/turtlebot3_ws/install/setup.bash; fi
if [[ -z "${FASTRTPS_DEFAULT_PROFILES_FILE:-}" && -f "$PWD/fastdds_unicast.xml" ]]; then
  export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/fastdds_unicast.xml"
fi
exec /usr/bin/python3 -s mission.py "$@"
