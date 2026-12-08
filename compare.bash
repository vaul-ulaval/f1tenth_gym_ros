#!/usr/bin/env bash
# Compare a real rosbag with the simulator (tools/sim_vs_real.py, evo metrics).
# Usage: ./compare.bash <bag> [options]     (./compare.bash -h for all options)
#   ./compare.bash rosbags/Race4_pouliot --map maps/race_2026_12_03_map
#   ./compare.bash rosbags/Race4_pouliot --map maps/race_2026_12_03_map --segment 2
# Runs in the sim container (or a temporary one if the sim is not running).
# Results go to trajectories/<bag>/.

cd "$(dirname "$0")" || exit 1
export MSYS_NO_PATHCONV=1  # Git Bash: do not rewrite the container paths

script=/sim_ws/src/f1tenth_gym_ros/tools/sim_vs_real.py
workdir=/sim_ws/src/f1tenth_gym_ros

if [ -n "$(docker compose ps --status running -q sim 2>/dev/null)" ]; then
    docker compose exec -w "$workdir" sim python3 "$script" "$@"
else
    docker compose run --rm --no-deps -w "$workdir" --entrypoint python3 sim "$script" "$@"
fi
