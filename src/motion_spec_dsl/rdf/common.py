# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
# Author: Vamsi Kalagaturu
"""Node ids shared by the motion-spec RDF emitters."""

from __future__ import annotations

from textx import get_parent_of_type

from motion_spec_dsl.classes.constraints import (
    ConstraintSpecification,
    ViewForm,
    expr_refs,
)
from motion_spec_dsl.classes.context import (
    ContextQuantity,
    WorldQuantity,
    WorldQuantityType,
)

AXIS_VECTORS = {"x": (1.0, 0.0, 0.0), "y": (0.0, 1.0, 0.0), "z": (0.0, 0.0, 1.0)}

JOINT_TYPES = {
    WorldQuantityType.JointPosition,
    WorldQuantityType.JointVelocity,
    WorldQuantityType.JointForce,
}


def scalar_id(quantity: WorldQuantity, subspace: str | None, axis: str | None) -> str:
    """The id stem of a scalar view: `<name>.<subspace>[.<axis>]`, the bare name for a joint."""
    if quantity.type in JOINT_TYPES:
        return quantity.name
    if axis is None:
        return f"{quantity.name}.{subspace}"
    return f"{quantity.name}.{subspace}.{axis}"


def motion_scoped_name(quantity: ContextQuantity) -> str:
    """QUANTITY's name, led by its motion's when a motion declares it: two motions may reuse one."""
    motion = get_parent_of_type("GuardedMotion", quantity)
    return quantity.name if motion is None else f"{motion.name}-{quantity.name}"


def alignment_id(quantity: WorldQuantity, constraint: ConstraintSpecification) -> str:
    """The scalar id of an angle view: its carrier pose, both operands, and what it is computed for.

    Two alignments can share a pose and mean different angles; a nonzero target or a cone gets
    its own op chain, and a bound and a target at one value drive different rows.
    """
    binary = constraint.view.binary
    left, right = (motion_scoped_name(side.resolved) for side in (binary.left, binary.right))
    stem = f"alignment-{left}-{right}"
    for ref in expr_refs(constraint.expr):
        # all zero targets are one geometry
        if ref.bare is not None:
            token = None if ref.bare.value == 0.0 else f"{ref.bare.value}{ref.bare.unit}"
        elif isinstance(ref.quantity, ContextQuantity):
            token = motion_scoped_name(ref.quantity.resolved)
        elif ref.expr is not None:
            # an expression target is the constraint's own, shared with no other
            token = f"{constraint.motion.name}-{constraint.name}"
        else:
            token = None
        if token is not None:
            stem = f"{stem}-{token}"
    if not constraint.alignment_is_pointwise:
        stem = f"{stem}-cone"
    return scalar_id(quantity, stem, None)


def norm_id(quantity: WorldQuantity, subspace: str | None) -> str:
    """The id of a norm scalar."""
    return f"{scalar_id(quantity, subspace, None)}.norm"


def constraint_scalar_id(quantity: WorldQuantity, constraint: ConstraintSpecification) -> str:
    """The id of the scalar a plain or norm view reads; angle views are the caller's."""
    subspace = constraint.view_subspace
    view = constraint.view
    if constraint.view_form == ViewForm.Norm:
        return norm_id(quantity, subspace)
    return scalar_id(quantity, subspace, str(view.axis) if view.axis is not None else None)
