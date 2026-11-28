# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
# Author: Vamsi Kalagaturu
"""Classes bound to coordinate grammar rules."""

from __future__ import annotations

import math
import operator

CONST_OPS = {"+": operator.add, "-": operator.sub, "*": operator.mul, "/": operator.truediv}


class ConstFactor:
    def __init__(self, parent, neg, atom) -> None:
        self.parent = parent
        self.neg = neg
        self.atom = atom


class ConstAtom:
    def __init__(self, parent, pi, value, group) -> None:
        self.parent = parent
        self.pi = pi
        self.value = value
        self.group = group


def const_value(node) -> float:
    """An authored constant expression as a number: literals and `pi` under `+ - * /`."""
    if isinstance(node, (int, float)):
        return float(node)
    if isinstance(node, ConstFactor):
        value = const_value(node.atom)
        return -value if node.neg else value
    if isinstance(node, ConstAtom):
        if node.group is not None:
            return const_value(node.group)
        return math.pi if node.pi else float(node.value)
    value = const_value(node.head)
    for step in node.tail:
        value = CONST_OPS[step.op](value, const_value(step.operand))
    return value


class CoordinateElement:
    def __init__(self, parent, value, ref) -> None:
        self.parent = parent
        self.value = const_value(value) if value is not None else None
        self.ref = ref


class EulerAngles:
    def __init__(self, parent, axes, extrinsic, angles, unit) -> None:
        self.parent = parent
        self.axes = axes
        self.extrinsic = extrinsic
        self.angles = angles
        # a referenced angle is read in SI from its own unit; a literal one states its unit here
        if unit is None and any(element.ref is None for element in angles.values):
            raise ValueError("Euler angles written as numbers state their unit, 'rad' or 'deg'")
        self.unit = unit or "rad"


class Quaternion:
    def __init__(self, parent, xyzw) -> None:
        self.parent = parent
        self.xyzw = xyzw


class DirectionCosineXYZ:
    def __init__(self, parent, x_axis, y_axis, z_axis) -> None:
        self.parent = parent
        self.x_axis = x_axis
        self.y_axis = y_axis
        self.z_axis = z_axis


class VelocityTwistCoordinate:
    def __init__(self, parent, angular, angular_unit, linear, linear_unit) -> None:
        self.parent = parent
        self.angular = angular
        self.angular_unit = angular_unit
        self.linear = linear
        self.linear_unit = linear_unit


class AccelerationTwistCoordinate:
    def __init__(self, parent, angular, angular_unit, linear, linear_unit) -> None:
        self.parent = parent
        self.angular = angular
        self.angular_unit = angular_unit
        self.linear = linear
        self.linear_unit = linear_unit


class WrenchCoordinate:
    def __init__(self, parent, torque, torque_unit, force, force_unit) -> None:
        self.parent = parent
        self.torque = torque
        self.torque_unit = torque_unit
        self.force = force
        self.force_unit = force_unit


class PoseCoordinate:
    def __init__(self, parent, position, orientation) -> None:
        self.parent = parent
        self.position = position
        self.orientation = orientation
