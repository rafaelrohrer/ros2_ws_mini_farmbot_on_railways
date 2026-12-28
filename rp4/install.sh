#!/usr/bin/env bash
# Installation des Mini Farmbot auf einem Raspberry Pi 4 (Ubuntu Server 22.04 LTS, 64 bit).
#
# Verwendung (auf dem Pi, im Workspace):
#   cd ~/ros2_ws_mini_farmbot_on_railways
#   ./rp4/install.sh                 # alles: Pakete, Build, Autostart
#   ./rp4/install.sh --skip-apt      # nur neu bauen und Autostart einrichten
#   ./rp4/install.sh --skip-apt --no-autostart   # nur neu bauen
#
# Schritte:
#   1. ROS 2 Humble (ros-base, ohne rviz2/Gazebo) und benoetigte Pakete per apt installieren
#   2. Benutzer zur Gruppe dialout hinzufuegen (Zugriff auf /dev/ttyACM0)
#   3. Nur die Pakete bauen, die auf dem Pi laufen (kein launch_file, kein Gazebo)
#   4. systemd-Dienste fuer Hardware und Weboberflaeche einrichten und aktivieren
#
# Das Skript startet die Dienste NICHT sofort, weil beim Start die Referenzfahrt beginnt.

set -euo pipefail

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
RUN_USER="$(id -un)"
SKIP_APT=0
SKIP_BUILD=0
NO_AUTOSTART=0

for arg in "$@"; do
  case "$arg" in
    --skip-apt) SKIP_APT=1 ;;
    --skip-build) SKIP_BUILD=1 ;;
    --no-autostart) NO_AUTOSTART=1 ;;
    -h|--help) sed -n '2,16p' "$0"; exit 0 ;;
    *) echo "Unbekannte Option: $arg" >&2; exit 1 ;;
  esac
done

if [ "$(id -u)" -eq 0 ]; then
  echo "Bitte ohne sudo starten. Das Skript fragt selbst nach dem Passwort, wo noetig." >&2
  exit 1
fi

. /etc/os-release
if [ "${VERSION_CODENAME:-}" != "jammy" ]; then
  echo "Warnung: ROS 2 Humble ist fuer Ubuntu 22.04 (jammy) gedacht, gefunden: ${PRETTY_NAME:-unbekannt}." >&2
fi

echo "Workspace: $WS_DIR"
echo "Benutzer:  $RUN_USER"

# --- 1. Pakete -----------------------------------------------------------------
if [ "$SKIP_APT" -eq 0 ]; then
  echo "== Pakete installieren"
  sudo apt-get update
  sudo apt-get install -y locales software-properties-common curl avahi-daemon
  sudo locale-gen en_US en_US.UTF-8
  sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
  export LANG=en_US.UTF-8
  sudo add-apt-repository -y universe

  if ! dpkg -s ros2-apt-source >/dev/null 2>&1; then
    echo "== ROS-2-Paketquelle einrichten"
    ver="$(curl -fsSL https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest \
      | grep -F '"tag_name"' | awk -F'"' '{print $4}')"
    curl -fL -o /tmp/ros2-apt-source.deb \
      "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ver}/ros2-apt-source_${ver}.${VERSION_CODENAME}_all.deb"
    sudo dpkg -i /tmp/ros2-apt-source.deb
    rm -f /tmp/ros2-apt-source.deb
  fi

  sudo apt-get update
  sudo apt-get install -y \
    ros-humble-ros-base ros-dev-tools \
    ros-humble-ros2-control ros-humble-ros2-controllers \
    ros-humble-xacro ros-humble-robot-state-publisher \
    ros-humble-rosbridge-server

  # Weitere Abhaengigkeiten aus den package.xml der zu bauenden Pakete (falls oben etwas fehlt)
  if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
    sudo rosdep init
  fi
  rosdep update
  set +u
  # shellcheck disable=SC1091
  source /opt/ros/humble/setup.bash
  set -u
  rosdep install --from-paths "$WS_DIR/src" --ignore-src --rosdistro humble -y \
    --skip-keys "ros_gz_sim ros_gz_bridge rviz2 gz_ros2_control" || \
    echo "Warnung: rosdep konnte nicht alle Abhaengigkeiten aufloesen (siehe oben)." >&2
  sudo apt-get clean
fi

# --- 2. Zugriff auf die serielle Schnittstelle --------------------------------
NEED_RELOGIN=0
if ! id -nG "$RUN_USER" | grep -qw dialout; then
  echo "== Benutzer $RUN_USER zur Gruppe dialout hinzufuegen"
  sudo usermod -aG dialout "$RUN_USER"
  NEED_RELOGIN=1
fi

# --- 3. Build ------------------------------------------------------------------
if [ "$SKIP_BUILD" -eq 0 ]; then
  echo "== Workspace bauen (dauert auf dem Pi einige Minuten)"
  set +u
  # shellcheck disable=SC1091
  source /opt/ros/humble/setup.bash
  set -u
  cd "$WS_DIR"
  MAKEFLAGS=-j1 colcon build --symlink-install --parallel-workers 1 \
    --packages-up-to mini_farmbot_description mini_farmbot_hardware mini_farmbot_tasks mini_farmbot_web
  rm -rf "$WS_DIR/log"
fi

# --- 4. Autostart ----------------------------------------------------------------
if [ "$NO_AUTOSTART" -eq 0 ]; then
  echo "== systemd-Dienste einrichten"
  for unit in minifarmbot-hardware minifarmbot-web; do
    sed -e "s|@USER@|${RUN_USER}|g" -e "s|@WS_DIR@|${WS_DIR}|g" \
      "$WS_DIR/rp4/systemd/${unit}.service.in" \
      | sudo tee "/etc/systemd/system/${unit}.service" >/dev/null
  done
  sudo systemctl daemon-reload
  sudo systemctl enable minifarmbot-hardware.service minifarmbot-web.service
fi

echo
echo "Fertig."
if [ "$NEED_RELOGIN" -eq 1 ]; then
  echo "- Gruppe dialout wurde ergaenzt: neu anmelden oder den Pi neu starten."
fi
if [ "$NO_AUTOSTART" -eq 0 ]; then
  echo "- Die Dienste starten beim naechsten Einschalten automatisch (sudo reboot)."
  echo "  Sofort starten: sudo systemctl start minifarmbot-hardware.service minifarmbot-web.service"
  echo "  ACHTUNG: Beim Start beginnt die Referenzfahrt. Arbeitsraum freihalten."
fi
echo "- Weboberflaeche: http://$(hostname).local:8000"
