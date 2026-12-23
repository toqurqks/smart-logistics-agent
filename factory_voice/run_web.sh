#!/bin/bash
cd "$(dirname "$0")" || exit 1
source env.bash
export ROS_DOMAIN_ID=91 HF_HUB_OFFLINE=1
exec /usr/bin/python3 -u web_server.py
