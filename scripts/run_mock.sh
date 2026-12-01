#!/usr/bin/env bash
# No ROS needed: closed-loop test of the whole tracker logic.
cd "$(dirname "$0")/../ros2_ws/src/uav_tracker" && python3 -m pytest -q && python3 -m uav_tracker.mock_sim --csv ../../../docs/mock_run.csv
