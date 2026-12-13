#!/usr/bin/env bash
# Extract only missing binary dependencies into this checkout. apt verifies downloads.
set -euo pipefail
export LC_ALL=C
shopt -s nullglob
cd "$(dirname "$0")/.."
: "${ROS_DISTRO:?Source ROS 2 first}"
mkdir -p .runtime/moveit/{deb,root}
cd .runtime/moveit
apt-get -s --no-install-recommends install "ros-$ROS_DISTRO-moveit-ros-move-group" \
  "ros-$ROS_DISTRO-moveit-planners-ompl" "ros-$ROS_DISTRO-moveit-simple-controller-manager" > packages.txt
if grep -q '^Remv ' packages.txt; then
  echo 'Resolve package conflicts before using this overlay' >&2
  exit 1
fi
cd deb
awk '/^Inst / {print $2}' ../packages.txt | xargs -r -P 5 -n 1 apt-get download
for package in *.deb; do
  [[ -f "$package" ]] && dpkg-deb -x "$package" ../root
done
