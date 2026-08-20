#!/usr/bin/env bash
set -e

source /opt/ros/humble/setup.bash

if [[ -f /workspaces/route-server/install/setup.bash ]]; then
  source /workspaces/route-server/install/setup.bash
fi

exec "$@"
