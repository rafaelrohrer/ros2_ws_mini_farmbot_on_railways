"""Aufgaben-Node des Mini Farmbot.

Bietet Bedienoberflaechen (Webseite ueber rosbridge, Terminal, Skripte) eine einfache, stabile
Schnittstelle an und uebersetzt sie in Befehle fuer ros2_control:

  Service  /mini_farmbot/enable   (std_srvs/SetBool)  Fahrbefehle freigeben / sperren
  Service  /mini_farmbot/stop     (std_srvs/Trigger)  laufenden Auftrag sofort abbrechen
  Action   /mini_farmbot/move_to  (mini_farmbot_interfaces/MoveTo)  zu Position x, y, z fahren
  Topic    /mini_farmbot/state    (mini_farmbot_interfaces/FarmbotState)  Zustand fuer die Anzeige

Verfahrgrenzen: lower_limits/upper_limits aus task_server.yaml. Am Prototyp meldet das
Hardware-Plugin nach der Kalibrierung den gemessenen Fahrweg auf /mini_farmbot/calibration; dann
gelten fuer Y oben und Z unten die gemessenen Werte abzueglich calibration_margin. In Simulation
und Attrappe gibt es keine Messung, dort bleiben die Werte aus der YAML-Datei (Ersatzwerte).

Neue Funktionen (z.B. "fahre zu xyz und mache ein Bild") werden als weitere Actions/Services in
diesem Node ergaenzt. Die Webseite bleibt dadurch ein duenner Client.
"""

from __future__ import annotations

import math
import threading
import time
from typing import List, Optional

import rclpy
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListControllers, SwitchController
from rcl_interfaces.msg import FloatingPointRange, ParameterDescriptor
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.clock import Clock, ClockType
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool, Trigger
from trajectory_msgs.msg import JointTrajectoryPoint

from mini_farmbot_interfaces.action import MoveTo
from mini_farmbot_interfaces.msg import Calibration, FarmbotState
from mini_farmbot_tasks.motion_profile import build_trajectory

AXES = ('x', 'y', 'z')
POLL_PERIOD_S = 0.05
WAITING_MESSAGE = 'Warte auf Roboter (Kalibrierung laeuft?)'


class TaskServer(Node):

    def __init__(self) -> None:
        super().__init__('mini_farmbot_task_server')

        self._declare_parameters()

        self._controller_name = str(self.get_parameter('controller_name').value)
        controller_manager = str(self.get_parameter('controller_manager').value).rstrip('/')
        self._joint_names: List[str] = list(self.get_parameter('joint_names').value)
        self._lower = [float(v) for v in self.get_parameter('lower_limits').value]
        self._upper = [float(v) for v in self.get_parameter('upper_limits').value]
        self._steps_per_meter = [float(v) for v in self.get_parameter('steps_per_meter').value]
        self._step_rate = float(self.get_parameter('step_rate').value)
        self._ramp_time = float(self.get_parameter('ramp_time').value)
        self._sample_period = float(self.get_parameter('sample_period').value)
        self._calibration_margin = float(self.get_parameter('calibration_margin').value)

        for name, values in (('joint_names', self._joint_names), ('lower_limits', self._lower),
                             ('upper_limits', self._upper), ('steps_per_meter', self._steps_per_meter)):
            if len(values) != len(AXES):
                raise ValueError(f'Parameter {name} muss genau {len(AXES)} Eintraege haben')
        if min(self._steps_per_meter) <= 0.0:
            raise ValueError('steps_per_meter muss fuer jede Achse > 0 sein')
        for axis, low, high in zip(AXES, self._lower, self._upper):
            if low >= high:
                raise ValueError(f'lower_limits muss kleiner als upper_limits sein (Achse {axis}: '
                                 f'{low} >= {high})')

        self._lock = threading.Lock()
        self._positions: List[float] = [math.nan] * len(AXES)
        self._enabled = False
        self._busy = False
        self._stop_requested = False
        self._message = 'Bereit'

        group = ReentrantCallbackGroup()
        self.create_subscription(JointState, '/joint_states', self._on_joint_states, 10,
                                 callback_group=group)
        self._state_pub = self.create_publisher(FarmbotState, '/mini_farmbot/state', 10)
        # transient local: Die Messung kommt auch an, wenn der Task-Server nach der Kalibrierung startet
        calibration_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Calibration, '/mini_farmbot/calibration', self._on_calibration,
                                 calibration_qos, callback_group=group)

        self._switch_client = self.create_client(
            SwitchController, f'{controller_manager}/switch_controller', callback_group=group)
        self._list_client = self.create_client(
            ListControllers, f'{controller_manager}/list_controllers', callback_group=group)
        self._jtc_client = ActionClient(
            self, FollowJointTrajectory,
            f'/{self._controller_name}/follow_joint_trajectory', callback_group=group)

        self.create_service(SetBool, '/mini_farmbot/enable', self._on_enable, callback_group=group)
        self.create_service(Trigger, '/mini_farmbot/stop', self._on_stop, callback_group=group)
        self._action_server = ActionServer(
            self, MoveTo, '/mini_farmbot/move_to',
            execute_callback=self._execute_move_to,
            goal_callback=lambda _goal: GoalResponse.ACCEPT,
            cancel_callback=lambda _goal: CancelResponse.ACCEPT,
            callback_group=group)

        # Timer bewusst mit Echtzeit (STEADY_TIME), nicht mit ROS-Zeit: Bei use_sim_time ohne
        # /clock-Publisher stuende die ROS-Zeit still, die Timer wuerden nie ausloesen und die
        # Webseite erhielte keinen Zustand. Anzeige und Statusabfrage brauchen keine Simulationszeit.
        wall_clock = Clock(clock_type=ClockType.STEADY_TIME)
        rate = float(self.get_parameter('state_publish_rate').value)  # > 0 durch Wertebereich
        self.create_timer(1.0 / rate, self._publish_state,
                          callback_group=group, clock=wall_clock)
        self.create_timer(float(self.get_parameter('controller_poll_period').value),
                          self._poll_controller_state, callback_group=group, clock=wall_clock)

        self.get_logger().info(
            f'Bereit. Grenzen [m] (Ersatzwerte bis zur Kalibrierung): unten {self._lower}, '
            f'oben {self._upper}')

    # ------------------------------------------------------------------ Parameter

    def _declare_parameters(self) -> None:
        """Deklariert alle Parameter mit Typ, Beschreibung und Wertebereich.

        Die Standardwerte entsprechen config/task_server.yaml. Alle Parameter werden nur beim
        Start gelesen und sind deshalb schreibgeschuetzt: "ros2 param set" schlaegt mit einer
        Meldung fehl, statt scheinbar zu wirken. Werte ausserhalb des Bereichs oder mit falschem
        Typ (z.B. 1000 statt 1000.0) brechen den Start mit einer Fehlermeldung ab.
        """
        def declare(name, default, description, constraints='', value_range=None):
            descriptor = ParameterDescriptor(
                description=description, additional_constraints=constraints, read_only=True)
            if value_range is not None:
                descriptor.floating_point_range = [
                    FloatingPointRange(from_value=value_range[0], to_value=value_range[1], step=0.0)]
            self.declare_parameter(name, default, descriptor)

        declare('controller_name', 'joint_trajectory_controller',
                'Name des joint_trajectory_controller in ros2_control')
        declare('controller_manager', '/controller_manager',
                'Namespace des Controller Managers')
        declare('joint_names', ['x_joint', 'y_joint', 'z_joint'],
                'Gelenknamen in der Reihenfolge X, Y, Z (wie im URDF)', '3 Eintraege')
        declare('lower_limits', [0.0, 0.0, -0.19],
                'Untere Verfahrgrenzen [m] X, Y, Z; Ziele darunter werden abgelehnt. '
                'Z wird am Prototyp durch die Kalibrierung ersetzt',
                '3 Eintraege, je kleiner als upper_limits')
        declare('upper_limits', [0.5, 0.26, 0.0],
                'Obere Verfahrgrenzen [m] X, Y, Z; Ziele darueber werden abgelehnt. '
                'Y wird am Prototyp durch die Kalibrierung ersetzt',
                '3 Eintraege, je groesser als lower_limits')
        declare('calibration_margin', 0.01,
                'Sicherheitsabstand [m] zum rechten Y- und unteren Z-Endschalter, wenn die Grenzen '
                'aus der Kalibrierung kommen', '', (0.0, 0.05))
        declare('steps_per_meter', [12126.1, 20371.8, 266666.7],
                'Schritte pro Meter X, Y, Z; muss mit ros2_control.xacro uebereinstimmen',
                '3 Eintraege, je > 0')
        declare('step_rate', 1000.0,
                'Schrittrate [Schritte/s] der fuehrenden Achse im konstanten Teil der S-Kurve',
                'hoechstens max_speed_steps_per_second des Hardware-Plugins (1200)',
                (1.0, 1200.0))
        declare('ramp_time', 0.3,
                'Dauer einer Rampe [s] (Anfahren bzw. Bremsen) der S-Kurve', '', (0.05, 5.0))
        declare('sample_period', 0.05,
                'Abstand der Trajektorien-Stuetzpunkte [s]', '', (0.01, 0.5))
        declare('state_publish_rate', 5.0,
                'Frequenz [Hz], mit der /mini_farmbot/state veroeffentlicht wird', '', (0.5, 50.0))
        declare('controller_poll_period', 1.0,
                'Abstand [s] der Abfragen, ob der Controller aktiv ist', '', (0.1, 10.0))

    # ------------------------------------------------------------------ Zustand

    def _on_joint_states(self, msg: JointState) -> None:
        with self._lock:
            for name, position in zip(msg.name, msg.position):
                if name in self._joint_names:
                    self._positions[self._joint_names.index(name)] = position

    def _on_calibration(self, msg: Calibration) -> None:
        """Uebernimmt Y oben und Z unten aus dem bei der Kalibrierung gemessenen Fahrweg."""
        y_upper = msg.y_travel - self._calibration_margin
        z_lower = -(msg.z_travel - self._calibration_margin)
        with self._lock:
            y_ok = math.isfinite(y_upper) and y_upper > self._lower[1]
            z_ok = math.isfinite(z_lower) and z_lower < self._upper[2]
            if y_ok:
                self._upper[1] = y_upper
            if z_ok:
                self._lower[2] = z_lower
            lower, upper = list(self._lower), list(self._upper)
        if not (y_ok and z_ok):
            self.get_logger().warn(
                f'Kalibrierung unplausibel (Fahrweg Y {msg.y_travel:.4f} m, Z {msg.z_travel:.4f} m, '
                f'Abstand {self._calibration_margin} m); betroffene Grenzen bleiben auf den Ersatzwerten')
        self.get_logger().info(
            f'Grenzen aus Kalibrierung [m]: Y {lower[1]:.4f} bis {upper[1]:.4f}, '
            f'Z {lower[2]:.4f} bis {upper[2]:.4f} (X {lower[0]:.3f} bis {upper[0]:.3f} aus YAML)')

    def _limits(self):
        with self._lock:
            return list(self._lower), list(self._upper)

    def _current_positions(self) -> List[float]:
        with self._lock:
            return list(self._positions)

    def _set_message(self, message: str) -> None:
        with self._lock:
            self._message = message
        self.get_logger().info(message)

    def _publish_state(self) -> None:
        with self._lock:
            msg = FarmbotState(enabled=self._enabled, busy=self._busy, message=self._message)
            x, y, z = (0.0 if math.isnan(p) else p for p in self._positions)
        msg.x, msg.y, msg.z = x, y, z
        self._state_pub.publish(msg)

    def _poll_controller_state(self) -> None:
        if not self._list_client.service_is_ready():
            # Controller Manager (noch) nicht da: Roboter startet oder kalibriert gerade
            with self._lock:
                self._enabled = False
                if not self._busy:
                    self._message = WAITING_MESSAGE
            return
        future = self._list_client.call_async(ListControllers.Request())
        future.add_done_callback(self._on_controller_list)

    def _on_controller_list(self, future) -> None:
        response = future.result()
        if response is None:
            return
        active = any(c.name == self._controller_name and c.state == 'active'
                     for c in response.controller)
        with self._lock:
            self._enabled = active
            if self._message == WAITING_MESSAGE:
                self._message = 'Bereit'

    # ------------------------------------------------------------------ Services

    def _on_enable(self, request: SetBool.Request, response: SetBool.Response) -> SetBool.Response:
        if not request.data:
            # Vor dem Sperren einen laufenden Auftrag sauber abbrechen
            self._request_stop()
        if not self._switch_client.wait_for_service(timeout_sec=2.0):
            response.success = False
            response.message = 'controller_manager ist nicht erreichbar'
            return response

        switch = SwitchController.Request()
        if request.data:
            switch.activate_controllers = [self._controller_name]
        else:
            switch.deactivate_controllers = [self._controller_name]
        switch.strictness = SwitchController.Request.BEST_EFFORT  # schon aktiv/inaktiv = kein Fehler
        switch.activate_asap = True
        switch.timeout = Duration(seconds=5.0).to_msg()

        result = self._wait_for(self._switch_client.call_async(switch), timeout_s=10.0)
        if result is None or not result.ok:
            response.success = False
            response.message = 'Umschalten des Controllers fehlgeschlagen'
        else:
            with self._lock:
                self._enabled = request.data
            response.success = True
            response.message = 'Fahrbefehle freigegeben' if request.data else 'Fahrbefehle gesperrt'
        self._set_message(response.message)
        return response

    def _on_stop(self, _request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        stopped = self._request_stop()
        response.success = True
        response.message = 'Auftrag wird abgebrochen' if stopped else 'Kein laufender Auftrag'
        return response

    def _request_stop(self) -> bool:
        with self._lock:
            if self._busy:
                self._stop_requested = True
                return True
        return False

    # ------------------------------------------------------------------ Action move_to

    def _validate(self, target: List[float]) -> Optional[str]:
        lower, upper = self._limits()
        for axis, value, low, high in zip(AXES, target, lower, upper):
            if not math.isfinite(value):
                return f'{axis} ist keine gueltige Zahl'
            if value < low or value > high:
                return (f'{axis} = {value:.3f} m liegt ausserhalb der Grenzen '
                        f'[{low:.3f}, {high:.3f}] m')
        return None

    def _execute_move_to(self, goal_handle):
        target = [goal_handle.request.x, goal_handle.request.y, goal_handle.request.z]

        error = self._validate(target)
        if error is None and not self._enabled:
            error = 'Fahrbefehle sind gesperrt (zuerst freigeben)'
        if error is None:
            with self._lock:
                if self._busy:
                    error = 'Es laeuft bereits ein Auftrag'
                else:
                    self._busy = True
                    self._stop_requested = False
        if error is not None:
            self._set_message(f'Abgelehnt: {error}')
            return self._finish(goal_handle, 'abort', False, f'Abgelehnt: {error}')

        try:
            return self._run_trajectory(goal_handle, target)
        finally:
            with self._lock:
                self._busy = False
                self._stop_requested = False

    def _run_trajectory(self, goal_handle, target: List[float]):
        start = self._current_positions()
        if any(math.isnan(p) for p in start):
            return self._finish(goal_handle, 'abort', False,
                                'Keine Gelenkzustaende empfangen (laeuft der Roboter/die Simulation?)')
        if not self._jtc_client.wait_for_server(timeout_sec=2.0):
            return self._finish(goal_handle, 'abort', False,
                                f'{self._controller_name} ist nicht erreichbar')

        # S-Kurve: weich anfahren, konstant mit step_rate (fuehrende Achse), weich bremsen.
        # Position, Geschwindigkeit und Beschleunigung je Stuetzpunkt -> der Controller verbindet
        # die Punkte mit Splines 5. Grades und gibt das Profil unverfaelscht weiter.
        sampled = build_trajectory(start, target, self._steps_per_meter, self._step_rate,
                                   self._ramp_time, self._sample_period,
                                   duration=goal_handle.request.duration)
        if sampled.profile.length <= 0.0:
            return self._finish(goal_handle, 'succeed', True, 'Bereits am Ziel')

        trajectory_goal = FollowJointTrajectory.Goal()
        trajectory_goal.trajectory.joint_names = list(self._joint_names)
        for t, pos, vel, acc in zip(sampled.times, sampled.positions, sampled.velocities,
                                    sampled.accelerations):
            point = JointTrajectoryPoint()
            point.positions = pos
            point.velocities = vel
            point.accelerations = acc
            point.time_from_start = Duration(seconds=t).to_msg()
            trajectory_goal.trajectory.points.append(point)

        profile = sampled.profile
        self._set_message(
            f'Fahre zu x={target[0]:.3f} y={target[1]:.3f} z={target[2]:.3f} m '
            f'(ca. {profile.total_time:.1f} s, Achse {AXES[sampled.leading_axis].upper()} '
            f'mit {profile.peak_rate:.0f} Schritten/s)')
        jtc_handle = self._wait_for(self._jtc_client.send_goal_async(trajectory_goal), timeout_s=5.0)
        if jtc_handle is None or not jtc_handle.accepted:
            return self._finish(goal_handle, 'abort', False, 'Controller hat das Ziel abgelehnt')

        result_future = jtc_handle.get_result_async()
        total = max(abs(t - s) for t, s in zip(target, start))
        while not result_future.done():
            with self._lock:
                stop = self._stop_requested
            if goal_handle.is_cancel_requested or stop or not rclpy.ok():
                self._wait_for(jtc_handle.cancel_goal_async(), timeout_s=2.0)
                self._wait_for(result_future, timeout_s=2.0)
                if goal_handle.is_cancel_requested:
                    return self._finish(goal_handle, 'cancel', False, 'Abgebrochen')
                return self._finish(goal_handle, 'abort', False, 'Gestoppt')

            current = self._current_positions()
            remaining = max(abs(t - c) for t, c in zip(target, current))
            feedback = MoveTo.Feedback()
            feedback.x, feedback.y, feedback.z = current
            feedback.progress = 1.0 if total <= 0.0 else min(1.0, max(0.0, 1.0 - remaining / total))
            goal_handle.publish_feedback(feedback)
            time.sleep(0.1)

        wrapped = result_future.result()
        code = wrapped.result.error_code
        if wrapped.status == GoalStatus.STATUS_SUCCEEDED and code == 0:
            return self._finish(goal_handle, 'succeed', True, 'Ziel erreicht')
        detail = wrapped.result.error_string or f'Status {wrapped.status}'
        return self._finish(goal_handle, 'abort', False,
                            f'Controller meldet Fehler (error_code {code}): {detail}')

    def _finish(self, goal_handle, outcome: str, success: bool, message: str) -> MoveTo.Result:
        getattr(goal_handle, {'succeed': 'succeed', 'abort': 'abort', 'cancel': 'canceled'}[outcome])()
        self._set_message(message)
        result = MoveTo.Result()
        result.success = success
        result.message = message
        result.x, result.y, result.z = (0.0 if math.isnan(p) else p for p in self._current_positions())
        return result

    # ------------------------------------------------------------------ Hilfsfunktion

    @staticmethod
    def _wait_for(future, timeout_s: float):
        """Wartet auf ein Future. Funktioniert, weil der Node mit MultiThreadedExecutor und
        ReentrantCallbackGroup laeuft: andere Callbacks erledigen das Future parallel."""
        deadline = time.monotonic() + timeout_s
        while not future.done():
            if time.monotonic() > deadline or not rclpy.ok():
                return None
            time.sleep(POLL_PERIOD_S)
        return future.result()


def main() -> None:
    rclpy.init()
    node = TaskServer()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
