"""Startet die Web-Schnittstelle des Mini Farmbot.

- rosbridge_websocket (Port 9090): uebersetzt zwischen Browser (JSON/WebSocket) und ROS 2
- mini_farmbot_task_server: Services enable/stop, Action move_to, Topic state
- einfacher HTTP-Server (Port 8000), der die Webseite ausliefert

Der Roboter selbst (Gazebo, Mock oder Hardware) wird separat gestartet, z.B. mit
launch_sim_fortress.launch.py oder hardware.launch.py. Danach im Browser oeffnen:
http://<rechner>:8000  (lokal: http://localhost:8000)
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    web_dir = os.path.join(get_package_share_directory('mini_farmbot_web'), 'web')
    task_config = os.path.join(
        get_package_share_directory('mini_farmbot_tasks'), 'config', 'task_server.yaml')
    rosbridge_launch = os.path.join(
        get_package_share_directory('rosbridge_server'), 'launch', 'rosbridge_websocket_launch.xml')

    # Kein use_sim_time: Der Aufgaben-Node arbeitet mit Echtzeit (Anzeige, Statusabfrage) und
    # relativen Trajektorienzeiten. Gleicher Aufruf fuer Simulation und Hardware.
    return LaunchDescription([
        DeclareLaunchArgument('rosbridge_port', default_value='9090',
                              description='WebSocket-Port von rosbridge (fest in der Webseite: 9090)'),
        DeclareLaunchArgument('http_port', default_value='8000',
                              description='Port, unter dem die Webseite erreichbar ist'),

        IncludeLaunchDescription(
            AnyLaunchDescriptionSource(rosbridge_launch),
            launch_arguments={
                'port': LaunchConfiguration('rosbridge_port'),
                # Ohne eigene Threads arbeitet rosbridge Action-Ziele und Service-Aufrufe
                # nacheinander ab: Waehrend einer Fahrt kaeme z.B. STOP erst nach deren Ende an.
                'send_action_goals_in_new_thread': 'true',
                'call_services_in_new_thread': 'true',
            }.items(),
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
                 '--directory', web_dir],
            output='screen',
        ),
    ])
