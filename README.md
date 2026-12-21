# Mini Farmbot – ROS 2 Humble für den Raspberry Pi 4

Dieser Branch (`ros2_h_für_RP4`) enthält nur die Software, die für den Betrieb des Mini Farmbot
auf dem Raspberry Pi 4 nötig ist. Simulation (Gazebo Fortress, RViz) und Testwerkzeuge liegen im
Branch `verbesserungen`.

| Ordner | Inhalt |
|---|---|
| `src/mini_farmbot_description` | Robotermodell (URDF/xacro), Hardware-Parameter (`ros2_control.xacro`), Controller (`config/controllers.yaml`) |
| `src/mini_farmbot_hardware` | ros2_control-Plugin `MiniFarmbotSystem` (serielle Verbindung zum Arduino UNO), `hardware.launch.py` |
| `src/mini_farmbot_interfaces` | Eigene Schnittstellen: `MoveTo.action`, `FarmbotState.msg`, `Calibration.msg` |
| `src/mini_farmbot_tasks` | Task-Server: `/mini_farmbot/enable`, `stop`, `move_to`, `state`; S-Kurve; Grenzen aus der Kalibrierung |
| `src/mini_farmbot_web` | Web-Bedienung: rosbridge (gefiltert), Task-Server, HTTP-Server |
| `firmware/arduino_mega` | Firmware für den Arduino UNO (PlatformIO, `env:uno`); wird einmal auf den UNO geflasht |
| `rp4/ros_env.sh` | Umgebung: lädt ROS 2 und den Workspace, setzt `ROS_LOCALHOST_ONLY=1` |

## Bauen (auf dem Raspberry Pi, Ubuntu 22.04, ROS 2 Humble)

```bash
cd ~/ros2_ws_mini_farmbot_on_railways
sudo apt install python3-rosdep python3-colcon-common-extensions
sudo rosdep init 2>/dev/null; rosdep update
rosdep install --from-paths src --ignore-src -y
colcon build
sudo usermod -aG dialout $USER   # Zugriff auf /dev/ttyACM0, danach neu anmelden
```

## Starten

```bash
# Terminal 1: Roboter (der UNO kalibriert beim Start: Z unten -> oben, Y rechts -> links)
source rp4/ros_env.sh
ros2 launch mini_farmbot_hardware hardware.launch.py device:=/dev/ttyACM0

# Terminal 2: Web-Bedienung, danach im Browser http://<RP4-Adresse>:8000
source rp4/ros_env.sh
ros2 launch mini_farmbot_web web_interface.launch.py
```

Die Firmware wird nicht auf dem Raspberry Pi gebaut, sondern vom Entwicklungsrechner aus geflasht
(`pio run -t upload` im Ordner `firmware/arduino_mega`).
