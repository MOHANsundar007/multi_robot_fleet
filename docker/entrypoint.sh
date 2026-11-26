#!/bin/bash
set -e
source /opt/ros/humble/setup.bash
# Gazebo's own paths (bundled models such as sun / ground_plane)
source /usr/share/gazebo/setup.sh
# Containers often have no route to the online model database; querying it at
# startup blocks gzserver long enough for spawn_entity to time out.
export GAZEBO_MODEL_DATABASE_URI=""
source /fleet_ws/install/setup.bash
exec "$@"
