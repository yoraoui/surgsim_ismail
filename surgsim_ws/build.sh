#!/usr/bin/env bash
# Compilation du workspace (pas de --symlink-install : les nœuds Python gardent
# le shebang "/usr/bin/env python3" et s'exécutent donc avec le venv "ismail").
set -e
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$WS"
source "$WS/env.sh"
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release "$@"
echo
echo "OK. Dans un nouveau terminal :  source $WS/env.sh"
echo "    ros2 launch surgsim_bringup surgsim.launch.py"
