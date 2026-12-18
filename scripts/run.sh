#!/usr/bin/env bash
# =============================================================================
#  Lancer Sentinel AMR
#
#    bash scripts/run.sh explore            # exploration autonome + carte
#    bash scripts/run.sh patrol             # patrouille sur la carte de reference
#    bash scripts/run.sh patrol mymap       # patrouille sur la carte explorée
#    bash scripts/run.sh model              # voir le robot seul dans RViz
#    bash scripts/run.sh sim                # Gazebo seul + pilotage au clavier
#
#  Options (variables d'environnement) :
#    LIGHT=1  -> sans fenetre Gazebo (PC lent / machine virtuelle)
#
#  Tout est enregistre dans ~/sentinel_run.log
# =============================================================================
set -o pipefail

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
LOG="$HOME/sentinel_run.log"
MODE="${1:-patrol}"

# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash 2>/dev/null || { echo "ROS 2 Humble introuvable : lance d'abord scripts/setup.sh"; exit 1; }
# shellcheck disable=SC1091
source "$PROJECT_DIR/install/setup.bash" 2>/dev/null || { echo "Projet non compile : lance d'abord scripts/setup.sh"; exit 1; }
# shellcheck disable=SC1091
source /usr/share/gazebo/setup.sh 2>/dev/null || true

# nettoyer une simulation precedente restee ouverte
killall -9 gzserver gzclient > /dev/null 2>&1 || true
ros2 daemon stop > /dev/null 2>&1 || true

GUI=true
[ "${LIGHT:-0}" = "1" ] && GUI=false
# rendu logiciel dans une machine virtuelle sans acceleration 3D
if systemd-detect-virt -q 2>/dev/null; then
  export LIBGL_ALWAYS_SOFTWARE=1
  echo "Machine virtuelle detectee : rendu logiciel active."
fi

echo "Sentinel AMR - mode '$MODE' - journal : $LOG"
echo "Arret : Ctrl+C"
echo

case "$MODE" in
  explore)
    ros2 launch sentinel_bringup bringup.launch.py mode:=explore gui:=$GUI ;;
  patrol)
    if [ "${2:-}" = "mymap" ]; then
      SRC_MAP="$HOME/sentinel_maps/warehouse_explored.yaml"
      [ -f "$SRC_MAP" ] || { echo "Aucune carte explorée trouvée ($SRC_MAP). Lance d'abord : bash scripts/run.sh explore"; exit 1; }
      # SLAM puts the map origin where the robot started (the dock, x=-8.5 m),
      # whereas waypoints and AMCL use the warehouse centre: shift the origin.
      MAP="$HOME/sentinel_maps/warehouse_explored_world.yaml"
      python3 - "$SRC_MAP" "$MAP" <<'PY'
import sys, yaml
SPAWN_X, SPAWN_Y = -8.5, 0.0   # must match sim.launch.py (yaw 0)
src, dst = sys.argv[1], sys.argv[2]
with open(src) as f:
    meta = yaml.safe_load(f)
meta['origin'][0] = round(meta['origin'][0] + SPAWN_X, 4)
meta['origin'][1] = round(meta['origin'][1] + SPAWN_Y, 4)
with open(dst, 'w') as f:
    yaml.safe_dump(meta, f, default_flow_style=None)
print(f"Carte recalée sur le repère de l'entrepôt : {dst}")
PY
      ros2 launch sentinel_bringup bringup.launch.py mode:=patrol gui:=$GUI map:="$MAP"
    else
      ros2 launch sentinel_bringup bringup.launch.py mode:=patrol gui:=$GUI
    fi ;;
  model)
    ros2 launch sentinel_description display.launch.py ;;
  sim)
    echo "Dans un 2e terminal :  ros2 run teleop_twist_keyboard teleop_twist_keyboard"
    ros2 run sentinel_autonomy safety_governor --ros-args -p use_sim_time:=true &
    GOV=$!
    trap 'kill $GOV 2>/dev/null' EXIT
    ros2 launch sentinel_gazebo sim.launch.py gui:=$GUI ;;
  *)
    echo "Mode inconnu : $MODE (explore | patrol | model | sim)"; exit 1 ;;
esac 2>&1 | tee "$LOG"
