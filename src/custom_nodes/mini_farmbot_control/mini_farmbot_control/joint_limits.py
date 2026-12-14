"""Gelenkgrenzen aus dem Robotermodell (URDF) lesen und Zielpositionen pruefen.

Ohne ROS-Abhaengigkeit, damit es separat getestet werden kann. Die Grenzen stammen aus den
<limit lower=... upper=...>-Eintraegen der Gelenke im URDF (robot_description). So gibt es nur eine
Quelle fuer die Grenzen: Aendert sich das Robotermodell, gilt die Pruefung automatisch mit.
"""

from __future__ import annotations

import xml.etree.ElementTree as ET
from typing import Dict, List, Sequence, Tuple

# Gelenktypen mit Positionsgrenzen (continuous/fixed/floating haben keine)
_LIMITED_TYPES = ('prismatic', 'revolute')


def joint_limits_from_urdf(urdf_xml: str, joint_names: Sequence[str]) -> Dict[str, Tuple[float, float]]:
    """Liefert {Gelenkname: (untere Grenze, obere Grenze)} fuer die angefragten Gelenke.

    Wirft ValueError, wenn ein Gelenk fehlt oder keine Grenzen hat.
    """
    root = ET.fromstring(urdf_xml)
    joints = {joint.get('name'): joint for joint in root.findall('joint')}
    limits: Dict[str, Tuple[float, float]] = {}
    for name in joint_names:
        joint = joints.get(name)
        if joint is None:
            raise ValueError(f'Gelenk "{name}" gibt es im Robotermodell nicht')
        if joint.get('type') not in _LIMITED_TYPES:
            raise ValueError(f'Gelenk "{name}" (Typ {joint.get("type")}) hat keine Positionsgrenzen')
        limit = joint.find('limit')
        if limit is None or limit.get('lower') is None or limit.get('upper') is None:
            raise ValueError(f'Gelenk "{name}" hat im Robotermodell keine Grenzen (lower/upper)')
        limits[name] = (float(limit.get('lower')), float(limit.get('upper')))
    return limits


def find_violations(joint_names: Sequence[str], positions: Sequence[float],
                    limits: Dict[str, Tuple[float, float]], tolerance: float = 1e-9) -> List[str]:
    """Liefert eine Beschreibung je Zielposition ausserhalb der Grenzen (leer = alles in Ordnung)."""
    violations = []
    for name, position in zip(joint_names, positions):
        lower, upper = limits[name]
        if position < lower - tolerance or position > upper + tolerance:
            violations.append(f'{name} = {position:.4f} m liegt ausserhalb [{lower:.4f}, {upper:.4f}] m')
    return violations
