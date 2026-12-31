# Mini Farmbot – ROS 2 Humble für den Raspberry Pi 4

Dieser Branch (`ros2_humble_rp4`) enthält nur die Software, die für den Betrieb des Mini Farmbot
auf dem Raspberry Pi 4 nötig ist. Simulation (Gazebo Fortress, RViz) und Testwerkzeuge liegen im
Branch `verbesserungen`.

| Ordner | Inhalt |
|---|---|
| `src/mini_farmbot_description` | Robotermodell (URDF/xacro), Hardware-Parameter (`ros2_control.xacro`), Controller (`config/controllers.yaml`) |
| `src/mini_farmbot_hardware` | ros2_control-Plugin `MiniFarmbotSystem` (serielle Verbindung zum Arduino UNO), `hardware.launch.py` |
| `src/mini_farmbot_interfaces` | Eigene Schnittstellen: `MoveTo.action`, `FarmbotState.msg`, `Calibration.msg` |
| `src/mini_farmbot_tasks` | Task-Server: `/mini_farmbot/enable`, `stop`, `move_to`, `state`; S-Kurve; Grenzen aus der Kalibrierung |
| `src/mini_farmbot_web` | Web-Bedienung: rosbridge (gefiltert), Task-Server, HTTP-Server |
| `firmware/arduino_uno` | Firmware für den Arduino UNO (Arduino-IDE-Sketch `arduino_uno.ino`, Bibliothek AccelStepper ab 1.64); wird vom Laptop auf den UNO geladen |
| `rp4/ros_env.sh` | Umgebung: lädt ROS 2 und den Workspace, setzt `ROS_LOCALHOST_ONLY=1` |
| `rp4/install.sh` | Installation in einem Schritt: ROS 2 Humble (ros-base), Abhängigkeiten, Build, Gruppe `dialout`, Autostart |
| `rp4/systemd/` | Vorlagen der systemd-Dienste `minifarmbot-hardware` und `minifarmbot-web` (setzt `install.sh` ein) |

## Vorbereitung (am Entwicklungsrechner)

1. Firmware auf den UNO laden: `firmware/arduino_uno/arduino_uno.ino` in der Arduino IDE öffnen, Bibliothek AccelStepper (ab 1.64) installieren, Board «Arduino Uno» und Port wählen, Upload.
2. Mikroschritte der DM542 (DIP-Schalter SW5–SW8, bei ausgeschalteter Stromversorgung):

| Treiber | Schritte/Umdrehung | SW5 | SW6 | SW7 | SW8 |
|---|---|---|---|---|---|
| X1, X2, Y | 1600 | OFF | OFF | ON | ON |
| Z | 400 | OFF | ON | ON | ON |

Die Werte müssen zu `*_steps_per_meter` in `ros2_control.xacro` und `steps_per_meter` in
`task_server.yaml` passen.

## Installation (auf dem Raspberry Pi, Ubuntu Server 22.04 LTS, 64 bit)

Verbinden mit `ssh <benutzer>@<hostname>.lan` oder `ssh <benutzer>@<IP-Adresse>`
(`<hostname>.local` funktioniert erst, nachdem `install.sh` avahi installiert hat).

```bash
git clone -b ros2_humble_rp4 --single-branch --depth 1 \
  https://github.com/rafaelrohrer/ros2_ws_mini_farmbot_on_railways.git
cd ros2_ws_mini_farmbot_on_railways
./rp4/install.sh
sudo reboot
```

`install.sh` installiert ROS 2 Humble ohne grafische Werkzeuge und die benötigten Pakete, baut mit
`colcon build --packages-up-to …` nur die Pakete dieses Branches (mit `-j1`, damit der Speicher reicht),
fügt den Benutzer der Gruppe `dialout` hinzu und richtet zwei systemd-Dienste ein. Optionen:
`--skip-apt` (nur neu bauen und Dienste einrichten), `--skip-build`, `--no-autostart`.

Nach dem Neustart verbindet sich der Pi mit dem WLAN, startet die Dienste, führt die Referenzfahrt aus
und stellt die Web-Bedienung unter `http://<hostname>.local:8000` bzw. `http://<IP-Adresse>:8000` bereit.
**Achtung:** Beim Start der Dienste beginnt die Referenzfahrt. Arbeitsraum freihalten.

```bash
systemctl status minifarmbot-hardware.service       # Zustand
journalctl -u minifarmbot-hardware.service -f       # Log
sudo systemctl stop minifarmbot-web.service minifarmbot-hardware.service
sudo shutdown now                                   # vor dem Trennen der Stromversorgung
```

Nach einer Code-Änderung: `git pull`, `./rp4/install.sh --skip-apt`, dann
`sudo systemctl restart minifarmbot-hardware.service minifarmbot-web.service`.

## Manuell starten (ohne Autostart-Dienste)

```bash
# Terminal 1: Roboter (der UNO kalibriert beim Start: Z unten -> oben, Y rechts -> links)
source rp4/ros_env.sh
ros2 launch mini_farmbot_hardware hardware.launch.py device:=/dev/ttyACM0

# Terminal 2: Web-Bedienung, danach im Browser http://<RP4-Adresse>:8000
source rp4/ros_env.sh
ros2 launch mini_farmbot_web web_interface.launch.py
```

Die Firmware wird nicht auf dem Raspberry Pi gebaut, sondern vom Entwicklungsrechner aus geflasht
(Arduino IDE, Sketch `firmware/arduino_uno/arduino_uno.ino`).
