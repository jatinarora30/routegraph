#!/usr/bin/env bash
set -euo pipefail

cd /workspaces/route-server
mkdir -p src

if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
  sudo rosdep init
fi

rosdep update --rosdistro humble

if [[ -d src ]]; then
  rosdep install \
    --from-paths src \
    --ignore-src \
    --rosdistro humble \
    -r -y
fi
