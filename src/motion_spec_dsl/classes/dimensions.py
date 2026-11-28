# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
"""Dimension algebra over quantity-expression trees, read by the RDF emission."""

from __future__ import annotations

from motion_spec_dsl.classes.context import (
    JOINT_SCALAR_TYPES,
    ContextDeclarationType,
    ContextQuantity,
    ContextRef,
    QOpNode,
    QuantityLeaf,
    QuantityType,
    ReferenceGeneratorType,
    WorldQuantity,
    WorldQuantityType,
    op_tree,
)
from motion_spec_dsl.classes.units import DSL_UNITS

Vector = tuple[int, int, int, int, int]  # (mass, length, time, angle, current)

DIMENSION_VECTOR: dict[QuantityType, Vector] = {
    QuantityType.Dimensionless: (0, 0, 0, 0, 0),
    QuantityType.PathParameter: (0, 0, 0, 0, 0),
    QuantityType.Duration: (0, 0, 1, 0, 0),
    QuantityType.Length: (0, 1, 0, 0, 0),
    QuantityType.Distance: (0, 1, 0, 0, 0),
    QuantityType.Position: (0, 1, 0, 0, 0),
    QuantityType.Angle: (0, 0, 0, 1, 0),
    QuantityType.PlaneAngle: (0, 0, 0, 1, 0),
    QuantityType.Orientation: (0, 0, 0, 1, 0),
    QuantityType.LinearVelocity: (0, 1, -1, 0, 0),
    QuantityType.AngularVelocity: (0, 0, -1, 1, 0),
    QuantityType.LinearAcceleration: (0, 1, -2, 0, 0),
    QuantityType.AngularAcceleration: (0, 0, -2, 1, 0),
    QuantityType.LinearJerk: (0, 1, -3, 0, 0),
    QuantityType.Force: (1, 1, -2, 0, 0),
    QuantityType.Torque: (1, 2, -2, 0, 0),
    QuantityType.Mass: (1, 0, 0, 0, 0),
}

# later entries win: a product names the plain scalar
VECTOR_PRIORITY = (
    QuantityType.Position,
    QuantityType.Distance,
    QuantityType.Length,
    QuantityType.Orientation,
    QuantityType.PlaneAngle,
    QuantityType.Angle,
    QuantityType.Dimensionless,
    QuantityType.Duration,
    QuantityType.LinearVelocity,
    QuantityType.AngularVelocity,
    QuantityType.LinearAcceleration,
    QuantityType.AngularAcceleration,
    QuantityType.LinearJerk,
    QuantityType.Force,
    QuantityType.Torque,
    QuantityType.Mass,
)
VECTOR_QUANTITY_TYPE: dict[tuple[int, ...], QuantityType] = {
    DIMENSION_VECTOR[quantity_type]: quantity_type for quantity_type in VECTOR_PRIORITY
}

GEOMETRY_TYPES = {QuantityType.Position, QuantityType.Pose, QuantityType.Orientation}

UNSUPPORTED_CONTEXT_TYPES = {
    QuantityType.VelocityTwist,
    QuantityType.AccelerationTwist,
    QuantityType.Wrench,
    QuantityType.Direction,
    QuantityType.Vector,
}

VECTOR_COMPONENT_TYPE: dict[ContextDeclarationType, QuantityType] = {
    QuantityType.Direction: QuantityType.Dimensionless,
    QuantityType.Vector: QuantityType.Dimensionless,
    QuantityType.Position: QuantityType.Distance,
    QuantityType.LinearVelocity: QuantityType.LinearVelocity,
    QuantityType.Force: QuantityType.Force,
    QuantityType.Torque: QuantityType.Torque,
}

SUBSPACE_TYPE: dict[str, QuantityType] = {
    "linvel": QuantityType.LinearVelocity,
    "angvel": QuantityType.AngularVelocity,
    "linacc": QuantityType.LinearAcceleration,
    "angacc": QuantityType.AngularAcceleration,
    "force": QuantityType.Force,
    "torque": QuantityType.Torque,
}


class DimensionError(ValueError):
    """Dimension inference failed for a quantity-expression subexpression."""

    def __init__(self, message: str, expr: object) -> None:
        super().__init__(message)
        self.expr = expr


def pose_subspace_type(subspace, axis, leaf) -> QuantityType:
    if subspace is None:
        return QuantityType.Pose
    if subspace == "position":
        return QuantityType.Distance if axis is not None else QuantityType.Position
    if subspace == "orientation":
        return QuantityType.Angle if axis is not None else QuantityType.Orientation
    raise DimensionError(f"a pose has no '{subspace}' subspace", leaf)


def selected_subspace_type(subspace, axis, leaf, whole_label: str) -> QuantityType:
    if subspace is None:
        raise DimensionError(
            f"a whole {whole_label} is not supported in a quantity expression -- "
            "select a scalar subspace axis",
            leaf,
        )
    if axis is None:
        raise DimensionError("select a scalar subspace axis", leaf)
    if subspace not in SUBSPACE_TYPE:
        raise DimensionError(f"a {whole_label} has no '{subspace}' subspace", leaf)
    return SUBSPACE_TYPE[subspace]


def leaf_type(leaf) -> QuantityType:
    """The kind of an expression leaf: a measure's unit, or a quantity's view or declared type."""
    bare = leaf.bare if isinstance(leaf, (QuantityLeaf, ContextRef)) else None
    if bare is not None:
        unit = DSL_UNITS.get(bare.unit)
        if unit is None or unit.vector is None:
            raise DimensionError(f"'{bare.unit}' has no known dimension", leaf)
        return VECTOR_QUANTITY_TYPE.get(unit.vector, QuantityType.Dimensionless)
    quantity, subspace, axis = leaf.quantity, leaf.subspace, leaf.axis
    if isinstance(quantity, WorldQuantity):
        if quantity.type in JOINT_SCALAR_TYPES:
            return JOINT_SCALAR_TYPES[quantity.type]
        if quantity.type == WorldQuantityType.Pose:
            return pose_subspace_type(subspace, axis, leaf)
        return selected_subspace_type(subspace, axis, leaf, str(quantity.type))
    if not isinstance(quantity, ContextQuantity):
        raise DimensionError("expression leaf resolves to no quantity", leaf)
    return context_leaf_type(leaf, quantity.resolved, subspace, axis)


def context_leaf_type(leaf, quantity, subspace, axis) -> QuantityType:
    """The kind of a leaf reading a context QUANTITY: an axis component, a pose part, a subspace, or its type."""
    quantity_type = quantity.type
    if isinstance(quantity_type, ReferenceGeneratorType):
        raise DimensionError(
            f"'{quantity.name}' is a {quantity_type} reference generator -- "
            "an expression combines quantities",
            leaf,
        )
    if subspace is None and axis is not None:
        if quantity_type not in VECTOR_COMPONENT_TYPE:
            raise DimensionError(f"a {quantity_type} has no axis components", leaf)
        return VECTOR_COMPONENT_TYPE[quantity_type]
    if quantity_type == QuantityType.Pose:
        return pose_subspace_type(subspace, axis, leaf)
    if quantity_type in UNSUPPORTED_CONTEXT_TYPES:
        return selected_subspace_type(subspace, axis, leaf, str(quantity_type))
    if subspace is not None:
        raise DimensionError(f"a {quantity_type} has no '{subspace}' subspace", leaf)
    return quantity_type


def infer(expr) -> QuantityType:
    """The kind an expression, op tree or leaf evaluates to under the typing rules."""
    node = op_tree(expr)
    if not isinstance(node, QOpNode):
        return leaf_type(node)
    operand_types = [infer(operand) for operand in node.operands]
    first = operand_types[0]
    if node.op in ("add", "subtract"):
        is_geometry = any(quantity_type in GEOMETRY_TYPES for quantity_type in operand_types)
        first_vector = DIMENSION_VECTOR.get(first)
        for other in operand_types[1:]:
            is_same_kind = other == first if is_geometry else DIMENSION_VECTOR[other] == first_vector
            if not is_same_kind:
                raise DimensionError(
                    f"'{first}' and '{other}' cannot be added or subtracted -- "
                    "they are different kinds of quantity",
                    node,
                )
        # a sum of one kind is that kind; of several, the kind their shared dimension names
        if is_geometry or all(other == first for other in operand_types[1:]):
            return first
        return VECTOR_QUANTITY_TYPE[DIMENSION_VECTOR[first]]
    divisor = node.operands[-1]
    if (
        node.op == "divide"
        and isinstance(divisor, QuantityLeaf)
        and divisor.bare is not None
        and divisor.bare.value == 0.0
    ):
        raise DimensionError("division by zero", node)
    for quantity_type in operand_types:
        if quantity_type in GEOMETRY_TYPES:
            raise DimensionError(
                f"'{quantity_type}' is a geometry kind -- multiply and divide need a scalar "
                "subspace axis on each operand",
                node,
            )
    vectors = [DIMENSION_VECTOR[quantity_type] for quantity_type in operand_types]
    if node.op == "multiply":
        vector = tuple(sum(exponents) for exponents in zip(*vectors))
    else:
        vector = tuple(a - b for a, b in zip(vectors[0], vectors[1]))
    if vector not in VECTOR_QUANTITY_TYPE:
        raise DimensionError(
            f"dimension {vector} from '{node.op}' of {operand_types} names no known quantity kind",
            node,
        )
    return VECTOR_QUANTITY_TYPE[vector]
