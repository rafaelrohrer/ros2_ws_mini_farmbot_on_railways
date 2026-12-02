r"""S-Kurven-Bewegungsprofil fuer den Mini Farmbot (ohne ROS-Abhaengigkeit, separat testbar).

Geschwindigkeit der fuehrenden Achse (die Achse mit den meisten Schritten) ueber der Zeit:

    v ^      ________________
      |    /                  \        weich anfahren  -> konstant -> weich bremsen
      |  _/                    \_
      +---------------------------> t
         |<-Ta->|<---- Tc ---->|<-Ta->|

Die Rampen sind "Smoothstep"-Kurven 5. Grades: h(u) = 10u^3 - 15u^4 + 6u^5. Damit verlaeuft die
Beschleunigung glockenfoermig (Anfang und Ende = 0), der Ruck bleibt endlich -> kein ruckhaftes
Anfahren. Alle Achsen werden mit demselben Profil skaliert: Sie starten und enden gleichzeitig,
der Endeffektor faehrt auf einer Geraden, und die fuehrende Achse faehrt im konstanten Teil genau
mit der vorgegebenen Schrittrate.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Sequence, Tuple


def _smoothstep(u: float) -> float:
    """Geschwindigkeitsverlauf der Rampe (0 -> 1), Ableitungen an beiden Enden 0."""
    return u * u * u * (10.0 - 15.0 * u + 6.0 * u * u)


def _smoothstep_derivative(u: float) -> float:
    """Beschleunigungsverlauf der Rampe: glockenfoermig, 30 u^2 (1-u)^2."""
    return 30.0 * u * u * (1.0 - u) * (1.0 - u)


def _smoothstep_integral(u: float) -> float:
    """Zurueckgelegter Weg waehrend der Rampe; Integral von 0 bis 1 ergibt 0.5."""
    return u ** 4 * (2.5 - 3.0 * u + u * u)


@dataclass(frozen=True)
class SCurve:
    """Profil der fuehrenden Achse. Einheiten frei waehlbar (hier: Schritte und Sekunden)."""

    length: float       # Gesamtweg
    peak_rate: float    # Geschwindigkeit im konstanten Teil
    ramp_time: float    # Dauer einer Rampe (Anfahren bzw. Bremsen)
    cruise_time: float  # Dauer des konstanten Teils

    @property
    def total_time(self) -> float:
        return 2.0 * self.ramp_time + self.cruise_time

    def sample(self, t: float) -> Tuple[float, float, float]:
        """Weg, Geschwindigkeit und Beschleunigung zum Zeitpunkt t."""
        total = self.total_time
        if self.length <= 0.0 or total <= 0.0:
            return self.length, 0.0, 0.0
        t = min(max(t, 0.0), total)
        ramp, peak = self.ramp_time, self.peak_rate

        if t < ramp:                                  # weich anfahren
            u = t / ramp
            return (peak * ramp * _smoothstep_integral(u), peak * _smoothstep(u),
                    peak / ramp * _smoothstep_derivative(u))
        if t <= ramp + self.cruise_time:              # konstant
            return peak * ramp / 2.0 + peak * (t - ramp), peak, 0.0
        u = (total - t) / ramp                        # weich bremsen (gespiegelt)
        return (self.length - peak * ramp * _smoothstep_integral(u), peak * _smoothstep(u),
                -peak / ramp * _smoothstep_derivative(u))


def make_scurve(length: float, rate: float, ramp_time: float, duration: float = 0.0) -> SCurve:
    """Erzeugt das Profil fuer einen Weg `length` mit Reisegeschwindigkeit `rate`.

    - Normalfall: anfahren in `ramp_time`, dann konstant mit `rate`, dann bremsen.
    - Kurzer Weg (reicht nicht fuer den konstanten Teil): nur Anfahren und Bremsen, die
      Spitzengeschwindigkeit ist dann kleiner als `rate`.
    - `duration` > natuerliche Dauer: langsamer fahren, sodass die Fahrt genau so lange dauert.
      Kuerzer als die natuerliche Dauer geht nicht (die Schrittrate ist die Obergrenze).
    """
    if length <= 0.0:
        return SCurve(0.0, 0.0, 0.0, 0.0)
    if rate <= 0.0 or ramp_time <= 0.0:
        raise ValueError('rate und ramp_time muessen groesser als 0 sein')

    # Mit einer Rampe pro Seite gilt: Weg = Spitze * (Rampenzeit + konstante Zeit)
    if length <= rate * ramp_time:
        peak, cruise = length / ramp_time, 0.0
    else:
        peak, cruise = rate, length / rate - ramp_time

    natural = 2.0 * ramp_time + cruise
    if duration > natural:
        cruise = duration - 2.0 * ramp_time
        peak = length / (ramp_time + cruise)
    return SCurve(length, peak, ramp_time, cruise)


@dataclass(frozen=True)
class SampledTrajectory:
    times: List[float]
    positions: List[List[float]]
    velocities: List[List[float]]
    accelerations: List[List[float]]
    profile: SCurve
    leading_axis: int


def build_trajectory(start: Sequence[float], target: Sequence[float],
                     steps_per_meter: Sequence[float], step_rate: float, ramp_time: float,
                     sample_period: float, duration: float = 0.0) -> SampledTrajectory:
    """Tastet das S-Kurven-Profil ab und liefert Stuetzpunkte fuer alle Achsen (in Metern).

    Die fuehrende Achse ist die mit den meisten Schritten; sie faehrt im konstanten Teil mit
    `step_rate` Schritten/s. Die anderen Achsen werden proportional skaliert.
    """
    delta = [t - s for s, t in zip(start, target)]
    steps = [abs(d) * spm for d, spm in zip(delta, steps_per_meter)]
    leading = max(range(len(steps)), key=lambda i: steps[i])
    length = steps[leading]
    profile = make_scurve(length, step_rate, ramp_time, duration)

    total = profile.total_time
    count = max(1, math.ceil(total / sample_period)) if total > 0.0 else 1
    times, positions, velocities, accelerations = [], [], [], []
    for k in range(1, count + 1):
        t = total * k / count
        s, v, a = profile.sample(t)
        fraction = s / length if length > 0.0 else 1.0
        times.append(t)
        positions.append([p0 + d * fraction for p0, d in zip(start, delta)])
        velocities.append([d * v / length if length > 0.0 else 0.0 for d in delta])
        accelerations.append([d * a / length if length > 0.0 else 0.0 for d in delta])
    return SampledTrajectory(times, positions, velocities, accelerations, profile, leading)
