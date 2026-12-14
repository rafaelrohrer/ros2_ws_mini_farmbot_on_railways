"""Tests fuer die Grenzpruefung von send_test_trajectory (ohne ROS)."""

import pytest

from mini_farmbot_control.joint_limits import find_violations, joint_limits_from_urdf

URDF = """<robot name="test">
  <link name="a"/><link name="b"/><link name="c"/><link name="d"/>
  <joint name="x_joint" type="prismatic"><parent link="a"/><child link="b"/>
    <limit lower="-1.0" upper="1.0" effort="30" velocity="0.2"/></joint>
  <joint name="y_joint" type="prismatic"><parent link="b"/><child link="c"/>
    <limit lower="0.0" upper="0.27" effort="30" velocity="0.2"/></joint>
  <joint name="z_joint" type="prismatic"><parent link="c"/><child link="d"/>
    <limit lower="-0.2" upper="0.0" effort="30" velocity="0.2"/></joint>
  <joint name="fixed_joint" type="fixed"><parent link="a"/><child link="d"/></joint>
</robot>"""
NAMES = ['x_joint', 'y_joint', 'z_joint']


def test_reads_limits():
    limits = joint_limits_from_urdf(URDF, NAMES)
    assert limits == {'x_joint': (-1.0, 1.0), 'y_joint': (0.0, 0.27), 'z_joint': (-0.2, 0.0)}


def test_default_target_is_within_limits():
    assert find_violations(NAMES, [0.2, 0.05, -0.05], joint_limits_from_urdf(URDF, NAMES)) == []


def test_boundaries_are_allowed():
    assert find_violations(NAMES, [-1.0, 0.27, -0.2], joint_limits_from_urdf(URDF, NAMES)) == []


def test_old_default_is_rejected():
    violations = find_violations(NAMES, [0.2, 0.05, 0.05], joint_limits_from_urdf(URDF, NAMES))
    assert len(violations) == 1 and violations[0].startswith('z_joint')


def test_several_violations_reported():
    violations = find_violations(NAMES, [1.5, -0.01, -0.3], joint_limits_from_urdf(URDF, NAMES))
    assert [v.split(' ')[0] for v in violations] == ['x_joint', 'y_joint', 'z_joint']


def test_unknown_or_unlimited_joint_raises():
    with pytest.raises(ValueError):
        joint_limits_from_urdf(URDF, ['q_joint'])
    with pytest.raises(ValueError):
        joint_limits_from_urdf(URDF, ['fixed_joint'])
