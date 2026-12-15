"""Startet die Web-Schnittstelle des Mini Farmbot.

- rosbridge_websocket (Port 9090): uebersetzt zwischen Browser (JSON/WebSocket) und ROS 2
- mini_farmbot_task_server: Services enable/stop, Action move_to, Topic state
- einfacher HTTP-Server (Port 8000), der die Webseite ausliefert

Der Roboter selbst (Gazebo, Mock oder Hardware) wird separat gestartet, z.B. mit
launch_sim_fortress.launch.py oder hardware.launch.py. Danach im Browser oeffnen:
http://<rechner>:8000  (lokal: http://localhost:8000)

Absicherung (vgl. Macenski et al. 2022, S. 3/6; Malavolta et al. 2021, I3):
- rosbridge gibt nur die Schnittstelle des Aufgaben-Nodes frei (/mini_farmbot/*):
  Topics nur abonnieren (nicht veroeffentlichen), Services und Actions nur unter
  /mini_farmbot/, keine Parameter. Controller, Controller Manager und Parameter der
  Nodes sind ueber das Web nicht erreichbar.
- rosapi (Hilfsdienste fuer Topic-/Service-Listen und Parameter) wird bewusst NICHT
  gestartet: Die Webseite braucht es nicht, und rosapi (Humble) stuerzt ab, wenn ein Client
  einen gesperrten Parameter abfragt.
- DDS-Verkehr auf den Rechner begrenzen: ROS_LOCALHOST_ONLY=1 (siehe rp4/ros_env.sh).
- Zugriff von aussen nur ueber Tailscale; optional rosbridge_address/http_address auf
  die Tailscale-Adresse bzw. 127.0.0.1 setzen.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# Freigegebene Namen fuer Web-Clients (fnmatch-Muster, Format von rosbridge: "[a, b]").
# "[]" bedeutet: nichts freigegeben. Ein leerer String "" hiesse dagegen: alles erlaubt.
WEB_NAMESPACE_GLOB = '[/mini_farmbot/*]'
NOTHING_GLOB = '[]'


def _glob(value: str) -> ParameterValue:
    # Als String uebergeben, sonst wuerde launch "[...]" als YAML-Liste interpretieren.
    return ParameterValue(value, value_type=str)


def _localhost_warning():
    if os.environ.get('ROS_LOCALHOST_ONLY') == '1':
        return []
    return [LogInfo(msg=(
        'HINWEIS: ROS_LOCALHOST_ONLY ist nicht 1. Der DDS-Verkehr ist im ganzen lokalen Netz '
        'sichtbar. Auf dem Raspberry Pi vor dem Start "source rp4/ros_env.sh" ausfuehren.'))]


def generate_launch_description():
    web_dir = os.path.join(get_package_share_directory('mini_farmbot_web'), 'web')
    task_config = os.path.join(
        get_package_share_directory('mini_farmbot_tasks'), 'config', 'task_server.yaml')

    # Freigaben fuer Web-Clients.
    filter_parameters = {
        'topics_glob': _glob(''),                        # alte Sammeleinstellung: ungenutzt
        'topics_sub_glob': _glob(WEB_NAMESPACE_GLOB),    # Zustand abonnieren
        'topics_pub_glob': _glob(NOTHING_GLOB),          # Browser veroeffentlicht nichts
        'services_glob': _glob(WEB_NAMESPACE_GLOB),      # enable, stop
        'params_glob': _glob(NOTHING_GLOB),              # keine Parameter lesen/aendern
    }

    # Kein use_sim_time: Der Aufgaben-Node arbeitet mit Echtzeit (Anzeige, Statusabfrage) und
    # relativen Trajektorienzeiten. Gleicher Aufruf fuer Simulation und Hardware.
    return LaunchDescription([
        DeclareLaunchArgument('rosbridge_port', default_value='9090',
                              description='WebSocket-Port von rosbridge (fest in der Webseite: 9090)'),
        DeclareLaunchArgument('rosbridge_address', default_value='',
                              description='Netzwerkadresse fuer rosbridge; leer = alle Schnittstellen, '
                                          'z.B. 127.0.0.1 oder die Tailscale-Adresse'),
        DeclareLaunchArgument('http_port', default_value='8000',
                              description='Port, unter dem die Webseite erreichbar ist'),
        DeclareLaunchArgument('http_address', default_value='0.0.0.0',
                              description='Netzwerkadresse fuer den Webserver; 0.0.0.0 = alle '
                                          'Schnittstellen, z.B. 127.0.0.1 oder die Tailscale-Adresse'),

        *_localhost_warning(),

        # rosbridge direkt als Node gestartet (nicht ueber dessen Launch-XML), weil die XML-Datei
        # den Filter fuer Actions (actions_glob) nicht weiterreicht.
        Node(
            package='rosbridge_server',
            executable='rosbridge_websocket',
            name='rosbridge_websocket',
            output='screen',
            parameters=[{
                'port': ParameterValue(LaunchConfiguration('rosbridge_port'), value_type=int),
                'address': ParameterValue(LaunchConfiguration('rosbridge_address'), value_type=str),
                # Ohne eigene Threads arbeitet rosbridge Action-Ziele und Service-Aufrufe
                # nacheinander ab: Waehrend einer Fahrt kaeme z.B. STOP erst nach deren Ende an.
                'send_action_goals_in_new_thread': True,
                'call_services_in_new_thread': True,
                'actions_glob': _glob(WEB_NAMESPACE_GLOB),  # move_to
                **filter_parameters,
            }],
        ),
        Node(
            package='mini_farmbot_tasks',
            executable='task_server',
            name='mini_farmbot_task_server',
            parameters=[task_config],
            output='screen',
        ),
        ExecuteProcess(
            cmd=['python3', '-m', 'http.server', LaunchConfiguration('http_port'),
                 '--bind', LaunchConfiguration('http_address'),
                 '--directory', web_dir],
            output='screen',
        ),
    ])
