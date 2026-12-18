#!/usr/bin/env bash
# =============================================================================
#  Sentinel AMR - installation complete en une commande (Ubuntu 22.04)
#
#    cd ~/sentinel-amr
#    bash scripts/setup.sh
#
#  Le script installe ROS 2 Humble + toutes les dependances, compile le
#  projet, lance les tests et configure le terminal.
#  Tout est enregistre dans ~/sentinel_setup.log
#  Il peut etre relance sans risque : les etapes deja faites sont sautees.
# =============================================================================
set -eo pipefail

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
LOG="$HOME/sentinel_setup.log"
exec > >(tee "$LOG") 2>&1

step() { echo; echo "=================================================="; echo ">> $*"; echo "=================================================="; }
ok()   { echo "   [OK] $*"; }
fail() { echo; echo "   [ERREUR] $*"; echo "   Envoie le fichier $LOG a Claude."; exit 1; }
trap 'fail "La commande a la ligne $LINENO a echoue."' ERR

echo "Sentinel AMR setup - $(date)"
echo "Projet : $PROJECT_DIR"

# -----------------------------------------------------------------------------
step "1/7 Verification du systeme"
. /etc/os-release
echo "   Systeme : $PRETTY_NAME ($(uname -m))"
if [ "$VERSION_CODENAME" != "jammy" ]; then
  fail "Ubuntu 22.04 (jammy) est requis pour ROS 2 Humble. Tu as : $PRETTY_NAME"
fi
[ -d "$PROJECT_DIR/src/sentinel_autonomy" ] || fail "Lance ce script depuis le dossier sentinel-amr."
FREE_GB=$(df -BG --output=avail "$HOME" | tail -1 | tr -dc '0-9')
echo "   Espace libre : ${FREE_GB} Go"
[ "$FREE_GB" -ge 8 ] || echo "   [ATTENTION] Moins de 8 Go libres, l'installation risque d'echouer."
ok "Ubuntu 22.04 detecte"

echo
echo "   Le mot de passe administrateur (sudo) va etre demande une fois."
sudo -v

# -----------------------------------------------------------------------------
step "2/7 Preparation d'apt"
sudo apt-get update
sudo apt-get install -y software-properties-common curl locales
sudo add-apt-repository -y universe
sudo locale-gen en_US en_US.UTF-8 > /dev/null
ok "apt pret"

# -----------------------------------------------------------------------------
step "3/7 Depot ROS 2"
if dpkg -s ros2-apt-source > /dev/null 2>&1; then
  ok "Depot ROS 2 deja installe"
else
  DEB=$(find "$HOME" "$PROJECT_DIR/.." -maxdepth 3 -name 'ros2-apt-source*jammy*_all.deb' 2>/dev/null | head -1 || true)
  if [ -n "$DEB" ]; then
    echo "   Fichier trouve : $DEB"
  else
    echo "   Aucun fichier .deb local, telechargement de la derniere version..."
    VER=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest \
          | grep -F '"tag_name"' | awk -F'"' '{print $4}')
    [ -n "$VER" ] || fail "Impossible de trouver la version du depot ROS (internet ?)"
    DEB="/tmp/ros2-apt-source_${VER}.jammy_all.deb"
    curl -fL -o "$DEB" \
      "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${VER}/ros2-apt-source_${VER}.jammy_all.deb"
  fi
  sudo apt-get install -y "$DEB"
  ok "Depot ROS 2 installe"
fi
sudo apt-get update

# -----------------------------------------------------------------------------
step "4/7 Installation de ROS 2 Humble et des dependances (10 a 30 min)"
sudo apt-get install -y \
  ros-humble-desktop ros-dev-tools \
  ros-humble-gazebo-ros-pkgs \
  ros-humble-navigation2 ros-humble-nav2-bringup \
  ros-humble-slam-toolbox \
  ros-humble-robot-localization \
  ros-humble-xacro ros-humble-joint-state-publisher-gui \
  ros-humble-teleop-twist-keyboard \
  python3-colcon-common-extensions python3-numpy python3-pytest python3-yaml
ok "Paquets installes"

if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
  sudo rosdep init
fi
rosdep update --rosdistro humble > /dev/null
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
rosdep install --from-paths "$PROJECT_DIR/src" --ignore-src -y --rosdistro humble
ok "Dependances du projet resolues"

# -----------------------------------------------------------------------------
step "5/7 Compilation du projet"
cd "$PROJECT_DIR"
rm -rf build install log
colcon build --symlink-install --event-handlers console_cohesion+
# shellcheck disable=SC1091
source install/setup.bash
for pkg in sentinel_interfaces sentinel_description sentinel_gazebo \
           sentinel_navigation sentinel_autonomy sentinel_bringup; do
  ros2 pkg prefix "$pkg" > /dev/null || fail "Package $pkg introuvable apres compilation"
done
ok "6 packages compiles"

# -----------------------------------------------------------------------------
step "6/7 Tests"
colcon test --packages-select sentinel_autonomy --event-handlers console_direct+
colcon test-result --verbose
ok "Tests reussis"

# -----------------------------------------------------------------------------
step "7/7 Configuration du terminal"
add_line() { grep -qxF "$1" "$HOME/.bashrc" || echo "$1" >> "$HOME/.bashrc"; }
add_line "source /opt/ros/humble/setup.bash"
add_line "source $PROJECT_DIR/install/setup.bash"
add_line "source /usr/share/gazebo/setup.sh"
ok "$HOME/.bashrc mis a jour"

trap - ERR
echo
echo "=================================================="
echo "  INSTALLATION TERMINEE"
echo "=================================================="
echo "  Ouvre un NOUVEAU terminal, puis :"
echo
echo "    cd $PROJECT_DIR"
echo "    bash scripts/run.sh explore     # exploration + cartographie"
echo "    bash scripts/run.sh patrol      # patrouille"
echo
echo "  Journal complet : $LOG"
