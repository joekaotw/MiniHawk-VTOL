#!/bin/sh
# Run inside the shared Compose dev container, from the MiniHawk root.
set -eu
if [ "$#" -ne 2 ]; then
  echo "Usage: sh gazebo/run04.sh PATH_TO_ARDUPLANE NEW_RUN_DIRECTORY" >&2
  exit 2
fi
export GZ_IP=127.0.0.1 GZ_SIM_RESOURCE_PATH="$PWD:$PWD/gazebo" SDF_PATH="$PWD:$PWD/gazebo"
export PYTHONDONTWRITEBYTECODE=1
mkdir -p /tmp/mh04
install -m755 "$1" /tmp/mh04/arduplane
sh gazebo/build03.sh
/opt/venv/bin/python -u gazebo/mission.py "$2"
