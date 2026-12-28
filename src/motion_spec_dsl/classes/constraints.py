# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
# Author: Vamsi Kalagaturu
"""Classes bound to constraint and comparison grammar rules."""

from __future__ import annotations

from enum import StrEnum
from functools import cached_property

from textx import get_parent_of_type

from motion_spec_dsl.classes.common import NamedNamespaceObject
from motion_spec_dsl.classes.context import (
    BODY_LINE_DISTANCE_OP,
    GEOMETRIC_DISTANCE_OPS,
    GEOMETRIC_DISTANCE_SUBSPACE,
    GEOMETRIC_PROJECTION_OPS,
    AngleBetweenView,
    ContextQuantity,
    DistanceBetweenView,
    DistanceFromView,
    GeometricPropKey,
    ProjectionOnView,
    QuantityType,
    WorldQuantity,
    WorldQuantityType,
    geo_prop,
    geometric_operand_kind,
)

SUBSPACE_ALIAS: dict[str, str] = {
    "angacc": "angular-acceleration",
    "angvel": "angular",
    "linacc": "linear-acceleration",
    "linvel": "linear",
    "orientation": "rotation",
    "position": "distance",
    "force": "force",
    "torque": "torque",
}

WHOLE_QUANTITY_SUBSPACES = {
    WorldQuantityType.JointPosition: "joint-position",
    WorldQuantityType.JointVelocity: "joint-velocity",
    WorldQuantityType.JointForce: "joint-force",
    WorldQuantityType.Pose: "pose",
}


class ConstraintSpecification(NamedNamespaceObject):
    """A view compared against a reference, satisfied within its own band or the kind's default.

    A path driver and a geometry hold compare nothing; a progress guard is one-sided. A path
    constrains geometry, not timing: `moving ... along ... with` drives the motion and
    `keeping ... on` holds it on the geometry, while `progress ... along` only guards continuation.

    `alignment_is_pointwise` tells whether an angle target names the direction itself (two
    rotational DOF), not a cone (one): equality to a bare zero, a band opening at zero, and
    `less than` all name the direction.
    """

    def __init__(self, parent, disabled, name, view, expr, tolerance) -> None:
        super().__init__(parent=parent, name=name)
        self.disabled = disabled
        self.view = view
        self.expr = expr
        self.tolerance = tolerance
        self.constraint = self
        if isinstance(expr, EqualityConstraint):
            self.alignment_is_pointwise = expr.reference.bare is not None and expr.reference.bare.value == 0.0
        elif isinstance(expr, BilateralConstraint):
            self.alignment_is_pointwise = expr.lower.bare is not None and expr.lower.bare.value == 0.0
        else:
            self.alignment_is_pointwise = isinstance(expr, LessThanConstraint)
        driver, geometry, guard = view.moving, view.on, view.progress
        if driver is not None or geometry is not None:
            if expr is not None:
                raise ValueError(
                    f"'{self.name}' holds a path's geometry, which is its reference -- drop the "
                    "comparison"
                )
        elif guard is not None and not isinstance(expr, GreaterThanConstraint):
            raise ValueError(
                f"'{self.name}' guards progress along a path -- a guard is one-sided, use 'more "
                "than'"
            )
        if (
            geometry is not None
            and driver is None
            and guard is None
            and (str(view.subspace) not in ("position", "orientation") or view.axis is not None)
        ):
            raise ValueError(
                f"'{self.name}' holds neither '.position' nor '.orientation' on the path -- they "
                "are separate control laws, and the tangent belongs to the driver"
            )

    @cached_property
    def motion(self):
        """The motion whose section holds this constraint; for a derived scalar, the context declaring
        it; for a perturbation's gate, the motion its handler handles."""
        if isinstance(self.parent, ContextQuantity):
            return self.parent.parent
        section = get_parent_of_type("ConstraintSection", self)
        if section is not None:
            return section.parent
        return get_parent_of_type("ConstraintHandler", self).motion

    @cached_property
    def drives_to_zero(self) -> bool:
        """Whether this constraint's reference, or both its bounds, are a literal zero."""
        if not isinstance(self.expr, (EqualityConstraint, BilateralConstraint)):
            return False
        return all(ref.bare is not None and ref.bare.value == 0.0 for ref in expr_refs(self.expr))

    @cached_property
    def world_quantity(self) -> WorldQuantity | None:
        """The world quantity this constraint's view reads, aliases resolved, or None."""
        quantity = self.view.quantity
        return quantity.resolved if isinstance(quantity, WorldQuantity) else None

    @cached_property
    def view_form(self) -> ViewForm | None:
        """The form of this constraint's view; None for a plain quantity or expression view.

        An angle from a plane to a direction has no form: validation rejects that operand order.
        """
        view = self.view
        if view.norm is not None:
            return ViewForm.Norm
        binary = view.binary
        if not isinstance(binary, AngleBetweenView):
            return BINARY_VIEW_FORMS.get(type(binary))
        left_plane = binary.left.type == QuantityType.Plane
        right_plane = binary.right.type == QuantityType.Plane
        if left_plane and right_plane:
            return ViewForm.PlaneAngle
        if right_plane:
            return ViewForm.IncidentAngle
        if not left_plane:
            return ViewForm.Alignment
        return None

    @cached_property
    def view_subspace(self) -> str | None:
        """This constraint's canonical distance, angle, joint, or pose subspace."""
        view = self.view
        form = self.view_form
        if form in ANGLE_VIEW_FORMS:
            return str(form)
        if form == ViewForm.DistanceBetween:
            return "distance"
        if form in (ViewForm.DistanceFrom, ViewForm.ProjectionOn):
            binary = view.binary
            kinds = (geometric_operand_kind(binary.left), geometric_operand_kind(binary.right))
            table = GEOMETRIC_PROJECTION_OPS if form == ViewForm.ProjectionOn else GEOMETRIC_DISTANCE_OPS
            op_type = table.get(kinds)
            if op_type == "PointLineToLinearDistance":
                wrt = geo_prop(binary.left.props, GeometricPropKey.Wrt)
                if wrt is not None and wrt == str(binary.right.of.uri):
                    op_type = BODY_LINE_DISTANCE_OP
            return GEOMETRIC_DISTANCE_SUBSPACE.get(op_type)
        quantity = view.quantity
        if view.subspace is None:
            if isinstance(quantity, WorldQuantity):
                return WHOLE_QUANTITY_SUBSPACES.get(quantity.type)
            return None
        selected_subspace = str(view.subspace)
        whole_pose_part = (
            isinstance(quantity, WorldQuantity)
            and quantity.type == WorldQuantityType.Pose
            and selected_subspace in {"position", "orientation"}
            and view.axis is None
        )
        return selected_subspace if whole_pose_part else SUBSPACE_ALIAS.get(selected_subspace, selected_subspace)


class GoalStatusConstraint(NamedNamespaceObject):
    """An until item met when a detect act's goal reaches a status; it has no view or band."""

    def __init__(self, parent, name, act, status) -> None:
        super().__init__(parent=parent, name=name)
        self.act = act
        self.status = status
        self.status_constant = f"STATUS_{status.upper()}"
        self.constraint = self
        self.disabled = False
        self.view = None
        self.expr = None
        self.tolerance = None


class ConstraintGroup(NamedNamespaceObject):
    """Until constraints monitored as one condition, so a motion can have several transitions."""

    def __init__(self, parent, name, logic, constraints) -> None:
        super().__init__(parent=parent, name=name)
        self.logic = logic
        self.constraints = constraints


class ConstraintRef:
    """A reference to a constraint declared within a motion, through any aliases."""

    def __init__(self, parent, target) -> None:
        self.parent = parent
        self.target = target
        # textX may init the aliases after this ref
        self.constraint = resolve_constraint_alias(target)
        self.name = target.name or self.constraint.name

    @cached_property
    def motion(self):
        motion = get_parent_of_type("GuardedMotion", self.target)
        assert motion is not None
        return motion

    def __str__(self) -> str:
        return f"{self.motion.name}.{self.name}"


class ConstraintAlias(NamedNamespaceObject):
    """A local name in a section for a constraint of another motion."""

    def __init__(self, parent, name, ref) -> None:
        constraint = resolve_constraint_alias(ref.target)
        super().__init__(parent=parent, name=name or constraint.name)
        self.ref = ref
        self.constraint = constraint


def resolve_constraint_alias(target):
    """The constraint TARGET names, through any chain of aliases."""
    while isinstance(target, ConstraintAlias):
        target = target.ref.target
    return target


def flatten_constraint_items(items) -> list:
    """ITEMS with until groups expanded into their members."""
    members = []
    for item in items:
        if isinstance(item, ConstraintGroup):
            members.extend(item.constraints)
        else:
            members.append(item)
    return members


class ViewForm(StrEnum):
    DistanceBetween = "distance-between"
    DistanceFrom = "distance-from"
    ProjectionOn = "projection-on"
    Alignment = "alignment"
    IncidentAngle = "incident-angle"
    PlaneAngle = "plane-angle"
    Norm = "norm"


BINARY_VIEW_FORMS = {
    DistanceBetweenView: ViewForm.DistanceBetween,
    DistanceFromView: ViewForm.DistanceFrom,
    ProjectionOnView: ViewForm.ProjectionOn,
}

ANGLE_VIEW_FORMS = {ViewForm.Alignment, ViewForm.IncidentAngle, ViewForm.PlaneAngle}


class EqualityConstraint:
    def __init__(self, parent, reference) -> None:
        self.parent = parent
        self.reference = reference


class GreaterThanConstraint:
    def __init__(self, parent, threshold) -> None:
        self.parent = parent
        self.threshold = threshold


class LessThanConstraint:
    def __init__(self, parent, threshold) -> None:
        self.parent = parent
        self.threshold = threshold


class BilateralConstraint:
    """Satisfied within [lower, upper]."""

    def __init__(self, parent, lower, upper) -> None:
        self.parent = parent
        self.lower = lower
        self.upper = upper


class OutsideConstraint:
    """Satisfied outside [lower, upper]: a value leaving a band."""

    def __init__(self, parent, lower, upper) -> None:
        self.parent = parent
        self.lower = lower
        self.upper = upper


def expr_refs(expr) -> list:
    """The context refs a constraint expression compares against: reference, threshold, or both bounds."""
    if isinstance(expr, EqualityConstraint):
        return [expr.reference]
    if isinstance(expr, (GreaterThanConstraint, LessThanConstraint)):
        return [expr.threshold]
    if isinstance(expr, (BilateralConstraint, OutsideConstraint)):
        return [expr.lower, expr.upper]
    return []
