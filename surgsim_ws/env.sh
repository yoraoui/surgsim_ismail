#!/usr/bin/env bash
# À sourcer dans chaque terminal :   source ~/claude_ismail/surgsim_ws/env.sh
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
source "$WS/../ismail/bin/activate"                       # venv python "ismail"
[ -f "$WS/install/setup.bash" ] && source "$WS/install/setup.bash"

# Cette machine est configurée pour un serveur de découverte DDS distant
# (ROS_DISCOVERY_SERVER / FASTRTPS_DEFAULT_PROFILES_FILE dans ~/.bashrc).
# Pour une simulation 100 % locale on le désactive ; exportez SURGSIM_KEEP_DDS=1
# pour conserver la configuration réseau (ex. maître haptique sur un autre PC).
if [ -z "$SURGSIM_KEEP_DDS" ]; then
  unset ROS_DISCOVERY_SERVER FASTRTPS_DEFAULT_PROFILES_FILE
  export ROS_DOMAIN_ID=${SURGSIM_DOMAIN_ID:-42}
fi
# ~/.local contient un setuptools incompatible avec le packaging système : on l'isole
export PYTHONNOUSERSITE=1
echo "[surgsim] ROS 2 $ROS_DISTRO | venv: $(basename "$VIRTUAL_ENV") | ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
