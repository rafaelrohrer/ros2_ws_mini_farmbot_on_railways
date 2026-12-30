> Für den Betrieb auf dem Raspberry Pi ist der Branch `ros2_humble_rp4` vorgesehen (ohne Simulation):
> `git clone -b ros2_humble_rp4 --single-branch --depth 1 https://github.com/rafaelrohrer/ros2_ws_mini_farmbot_on_railways.git`
> `install.sh` funktioniert auch in diesem Branch; Gazebo und RViz werden dabei nicht installiert.

# Mini Farmbot auf dem Raspberry Pi 4

Voraussetzung: Ubuntu Server 22.04 LTS (64 bit), mit dem Raspberry Pi Imager geschrieben
(Hostname, Benutzer, WLAN und SSH dort einstellen). Firmware ist bereits auf den UNO geladen.

Mikroschritte der DM542 (DIP-Schalter SW5–SW8, bei ausgeschalteter Stromversorgung):
X1, X2 und Y auf 1600 Schritte/Umdrehung (OFF OFF ON ON), Z auf 400 (OFF ON ON ON).

## Installation

```bash
cd ~/ros2_ws_mini_farmbot_on_railways
./rp4/install.sh
sudo reboot
```

`install.sh` installiert ROS 2 Humble ohne grafische Werkzeuge (ros-base), baut nur die Pakete,
die auf dem Pi laufen (`mini_farmbot_description`, `_hardware`, `_tasks`, `_web` und deren
Abhaengigkeiten), fuegt den Benutzer der Gruppe `dialout` hinzu und richtet zwei systemd-Dienste ein:

| Dienst | startet |
|---|---|
| `minifarmbot-hardware` | `ros2 launch mini_farmbot_hardware hardware.launch.py` |
| `minifarmbot-web` | `ros2 launch mini_farmbot_web web_interface.launch.py` |

Nach dem Einschalten verbindet sich der Pi mit dem WLAN, startet beide Dienste, fuehrt die
Referenzfahrt aus und stellt die Weboberflaeche unter `http://<hostname>.local:8000` bereit.

**Achtung:** Beim Start der Hardware beginnt die Referenzfahrt (zuerst Z, dann Y).

## Betrieb

```bash
systemctl status minifarmbot-hardware.service      # Zustand
journalctl -u minifarmbot-hardware.service -f      # Log
sudo systemctl stop minifarmbot-web.service minifarmbot-hardware.service   # Autostart-Dienste stoppen
sudo shutdown now                                  # vor dem Trennen der Stromversorgung
```

Nach einer Code-Aenderung:

```bash
./rp4/install.sh --skip-apt
sudo systemctl restart minifarmbot-hardware.service minifarmbot-web.service
```

Manuell (ohne Dienste) in zwei Terminals:

```bash
source ~/ros2_ws_mini_farmbot_on_railways/rp4/ros_env.sh
ros2 launch mini_farmbot_hardware hardware.launch.py
ros2 launch mini_farmbot_web web_interface.launch.py
```
