#!/usr/bin/env bash
set -e
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
colcon build --base-paths jetbot_lab --symlink-install
source install/setup.bash
scenario=${1:-cross}
if [ "$#" -gt 0 ]; then shift; fi
case "$scenario" in cross|empty|static|passing|approach|blue|dark|contact) ;; *) echo 'Unknown scenario' >&2; exit 2;; esac
mkdir -p runs
export GZ_PARTITION="jetbot_local_$$" ROS_LOCALHOST_ONLY=1 OPENBLAS_NUM_THREADS=1
# Reserve a ROS domain for this local simulation, including concurrent runs.
for id in $(seq 90 139); do
    exec 8>"/tmp/jetbot-demo-domain-$id.lock"
    if flock -n 8; then export ROS_DOMAIN_ID="$id"; break; fi
    exec 8>&-
done
if ! flock -n 8; then echo 'No free local ROS domain' >&2; exit 1; fi
dst="runs/$(date +%Y%m%d-%H%M%S)-$scenario-$$"
python3 experiments/run.py "$dst" "$scenario" "$@"
echo "$dst"
