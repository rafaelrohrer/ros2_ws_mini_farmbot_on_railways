# ROS-2-Umgebung fuer den Mini Farmbot auf dem Raspberry Pi.
#
# Verwendung (in jedem Terminal bzw. einmalig in ~/.bashrc eintragen):
#   source ~/ros2_ws_mini_farmbot_on_railways/rp4/ros_env.sh
#
# Wirkung:
# - ROS 2 Humble und der gebaute Workspace werden geladen.
# - ROS_LOCALHOST_ONLY=1: Alle ROS-2-Nodes kommunizieren (DDS) nur innerhalb des Raspberry Pi.
#   Andere Geraete im WLAN koennen die Nodes weder sehen noch Nachrichten einspeisen.
#   Von aussen ist der Roboter nur ueber die Webseite/rosbridge erreichbar, und rosbridge gibt
#   nur /mini_farmbot/* frei (siehe src/mini_farmbot_web/launch/web_interface.launch.py).
#   Wichtig: Alle Terminals (Launch-Dateien UND ros2-Kommandos) brauchen denselben Wert,
#   sonst sehen sie sich gegenseitig nicht. Nach einer Aenderung: ros2 daemon stop
#
# Zum Debuggen vom Laptop aus (ros2 topic echo, rviz) voruebergehend:
#   export ROS_LOCALHOST_ONLY=0 && ros2 daemon stop
# und die Launch-Dateien neu starten.

_ws_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

source /opt/ros/humble/setup.bash
if [ -f "${_ws_dir}/install/setup.bash" ]; then
  source "${_ws_dir}/install/setup.bash"
else
  echo "Hinweis: ${_ws_dir}/install/setup.bash fehlt, Workspace zuerst mit colcon bauen."
fi

export ROS_LOCALHOST_ONLY=1

unset _ws_dir
