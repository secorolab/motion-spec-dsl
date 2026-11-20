# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
# Author: Vamsi Kalagaturu
"""What a constraint's view resolves to: its scalar kind, its carrier quantity, and the frames it is in.

Validation and RDF emission both read these, so a check and the graph it guards agree.
"""

from __future__ import annotations

from typing import Any

from textx import get_location
from textx.exceptions import TextXSemanticError

from motion_spec_dsl.classes.constraints import (
    ANGLE_VIEW_FORMS,
    ConstraintSpecification,
    EqualityConstraint,
    ViewForm,
)
from motion_spec_dsl.classes.context import (
    GEOMETRIC_DISTANCE_OPS,
    GEOMETRIC_PROJECTION_OPS,
    JOINT_SCALAR_TYPES,
    NORM_SCALAR_TYPES,
    POSE_SUBSPACE_SCALAR_TYPES,
    ContextDeclarationType,
    ContextQuantity,
    ContextRef,
    DerivedScalarValue,
    GeometricPropKey,
    GeometricProps,
    GeoPropPair,
    QuantityLeaf,
    QuantityType,
    ReferenceGeneratorType,
    View,
    WorldQuantity,
    WorldQuantityType,
    geo_prop,
    geometric_operand_kind,
    op_tree,
    path_pose_endpoints,
    pose_frame_names,
    quantity_axis_frame,
    scalar_type,
    seen_by_frame,
    stated_pose_frames,
)
from motion_spec_dsl.classes.dimensions import VECTOR_COMPONENT_TYPE, infer
from motion_spec_dsl.classes.path import PathValue

# an axis of a position and a distance are both metres
TOLERANCE_DEFAULT_KIND = {
    QuantityType.Distance: QuantityType.Position,
    QuantityType.Angle: QuantityType.Orientation,
    QuantityType.PlaneAngle: QuantityType.Orientation,
}
POSE_PART_KINDS = {
    "position": (QuantityType.Position, QuantityType.Distance),
    "orientation": (QuantityType.Orientation, QuantityType.Angle),
}
POSE_KINDS = {QuantityType.Pose, ReferenceGeneratorType.Path}
LINEAR_PARTS = {"position", "linvel", "linacc", "force"}
ANGULAR_PARTS = {"orientation", "angvel", "angacc", "torque"}
COMPOSITE_PART_KINDS: dict[tuple[ContextDeclarationType, str], QuantityType] = {
    (QuantityType.VelocityTwist, "linvel"): QuantityType.LinearVelocity,
    (QuantityType.VelocityTwist, "angvel"): QuantityType.AngularVelocity,
    (QuantityType.AccelerationTwist, "linacc"): QuantityType.LinearAcceleration,
    (QuantityType.AccelerationTwist, "angacc"): QuantityType.AngularAcceleration,
    (QuantityType.Wrench, "force"): QuantityType.Force,
    (QuantityType.Wrench, "torque"): QuantityType.Torque,
}
LINE_LINE_OPS = {"LineLineToLinearDistance", "LineOnLineProjection"}


def context_subspace_kind(quantity: ContextQuantity, subspace: str | None, axis: str | None) -> Any:
    """The kind a reference to SUBSPACE (and AXIS) of a context quantity reads, or None.

    With no subspace it is a 3-vector's component kind: only the axis tells the reference apart.
    """
    if subspace is None:
        return VECTOR_COMPONENT_TYPE.get(quantity.type)
    if quantity.type in POSE_KINDS and subspace in POSE_PART_KINDS:
        whole, component = POSE_PART_KINDS[subspace]
        return whole if axis is None else component
    return COMPOSITE_PART_KINDS.get((quantity.type, subspace))


def constraint_kind(constraint: ConstraintSpecification) -> Any:
    """The scalar kind a constraint's error is measured in; None for a goal status, which has no view.

    A path driver or guard measures a speed, a binary view a length or an angle, a world view the
    subspace it selects (a norm its length), a context view its subspace or its own kind, and an
    expression what it infers to.
    """
    view = constraint.view
    if view is None:
        return None
    if view.elapsed is not None:
        return QuantityType.Duration
    if view.moving is not None or view.progress is not None:
        return QuantityType.LinearVelocity
    form = constraint.view_form
    subspace = constraint.view_subspace
    axis = str(view.axis) if view.axis is not None else None
    if form is not None and form != ViewForm.Norm:
        return POSE_SUBSPACE_SCALAR_TYPES.get(subspace, subspace)
    quantity = view.quantity
    if isinstance(quantity, WorldQuantity):
        if form == ViewForm.Norm:
            return NORM_SCALAR_TYPES[scalar_type(quantity.resolved, subspace, None)]
        return scalar_type(quantity.resolved, subspace, axis)
    if isinstance(quantity, ContextQuantity):
        quantity = quantity.resolved
        selected_subspace = str(view.subspace) if view.subspace is not None else None
        kind = context_subspace_kind(quantity, selected_subspace, axis)
        return kind if kind is not None and selected_subspace is not None else quantity.type
    return infer(op_tree(view.expr))


def resolve_world_quantity(
    ref: WorldQuantity | ContextQuantity, world_quantities: dict[str, WorldQuantity]
) -> WorldQuantity | None:
    """REF itself when it is a world quantity, else the one in scope by its name."""
    if isinstance(ref, WorldQuantity):
        return ref
    return world_quantities.get(ref.name)


def distance_operand(
    ref: WorldQuantity | ContextQuantity, world_quantities: dict
) -> WorldQuantity | ContextQuantity:
    """A distance endpoint: a world pose, or a context pose such as a snapshot, compared by value."""
    return resolve_world_quantity(ref, world_quantities) or ref


def existing_world_pose(world_quantities: dict, of_frame: str, wrt_frame: str) -> WorldQuantity | None:
    """The declared world pose of OF_FRAME wrt WRT_FRAME, or None.

    A view reads an already-computed pose: relating two frames is the world model's work.
    """
    return next(
        (
            quantity
            for quantity in world_quantities.values()
            if quantity.type == WorldQuantityType.Pose
            and geo_prop(quantity.props, "of") == of_frame
            and geo_prop(quantity.props, "wrt") == wrt_frame
        ),
        None,
    )


def derived_view_constraint(quantity: ContextQuantity) -> ConstraintSpecification:
    """A spec scalar's binary view, held by a constraint so it resolves as a constraint's view does."""
    view = View(None, quantity.value.view, None, None, None, None, None, None, None, None)
    return ConstraintSpecification(quantity, False, quantity.name, view, None, None)


def leaf_gradient(leaf, world_quantities: dict) -> tuple[str, str] | None:
    """The (frame, half) a controlled expression's leaf moves along; None for one the motion does not move.

    A world quantity's component moves along its own axis, in the frame it is seen in; a derived
    scalar along the gradient its view publishes, in the frame its carrier is stated against. A
    constant, a snapshot or a configured value has no gradient. Raises ValueError for a moved leaf
    with no direction to state: a whole subspace, a joint, or a scalar whose view publishes none;
    TextXSemanticError for one whose quantity states no frame to move in.
    """
    if isinstance(leaf, (QuantityLeaf, ContextRef)) and leaf.bare is not None:
        return None
    quantity = leaf.quantity
    if isinstance(quantity, ContextQuantity):
        quantity = quantity.resolved
        if not isinstance(quantity.value, DerivedScalarValue):
            return None
        derived = derived_view_constraint(quantity)
        form = derived.view_form
        has_direction = form in (ViewForm.DistanceFrom, ViewForm.ProjectionOn) or (
            form in ANGLE_VIEW_FORMS and not derived.alignment_is_pointwise
        )
        carrier = constraint_carrier(derived, world_quantities) if has_direction else None
        if carrier is None:
            raise ValueError(f"'{quantity.name}' is a scalar whose view publishes no direction")
        frame = geo_prop(carrier.props, "wrt")
        half = "angular" if form in ANGLE_VIEW_FORMS else "linear"
    else:
        if quantity.type in JOINT_SCALAR_TYPES:
            raise ValueError(f"'{quantity.name}' is a joint, which moves in no Cartesian direction")
        subspace = str(leaf.subspace) if leaf.subspace is not None else None
        if leaf.axis is None or subspace not in LINEAR_PARTS | ANGULAR_PARTS:
            raise ValueError(f"'{quantity.name}' names a whole subspace; select one axis of it")
        frame = quantity_axis_frame(quantity)
        half = "linear" if subspace in LINEAR_PARTS else "angular"
    if frame is None:
        raise TextXSemanticError(
            f"'{quantity.name}' states no frame it moves in -- a controlled expression's gradient "
            "is one vector in one frame",
            **get_location(leaf),
        )
    return frame, half


def constraint_carrier(constraint: ConstraintSpecification, world_quantities: dict) -> WorldQuantity | None:
    """The world quantity a constraint acts on: the view's own, or the pose a binary view is stated as.

    None for a clock, or an operand nothing in scope declares.
    """
    view = constraint.view
    if view.elapsed is not None:
        return None
    form = constraint.view_form
    if form is None or form == ViewForm.Norm:
        return resolve_world_quantity(view.quantity, world_quantities) if view.quantity is not None else None
    return binary_view_carrier(constraint, world_quantities)


def binary_view_carrier(constraint: ConstraintSpecification, world_quantities: dict) -> WorldQuantity:
    """The pose a binary view is stated as: named after its motion and constraint, in the frames
    its error and command resolve in.

    Raises:
        TextXSemanticError: when an angle or a distance from a primitive reads a world pose
            nothing in scope declares
    """
    form = constraint.view_form
    binary = constraint.view.binary
    motion = constraint.motion
    if form == ViewForm.DistanceBetween:
        start = distance_operand(binary.left, world_quantities)
        end = distance_operand(binary.right, world_quantities)
        start_frame, end_frame = stated_pose_frames(start)[0], stated_pose_frames(end)[0]
        pairs = [
            GeoPropPair(None, GeometricPropKey.Of, frame=end_frame),
            GeoPropPair(None, GeometricPropKey.Wrt, frame=start_frame),
            GeoPropPair(None, GeometricPropKey.AsSeenBy, frame=start_frame),
        ]
        return WorldQuantity(motion, WorldQuantityType.Pose, f"distance-{motion.name}-{constraint.name}", GeometricProps(None, pairs))
    if form in ANGLE_VIEW_FORMS:
        frames = []
        for ref, is_plane in (
            (binary.left, form == ViewForm.PlaneAngle),
            (binary.right, form != ViewForm.Alignment),
        ):
            operand = ref.resolved
            direction = operand.direction.resolved if is_plane else operand
            frames.append(seen_by_frame(direction))
        pose = existing_world_pose(world_quantities, frames[0], frames[1])
        if pose is None:
            raise TextXSemanticError(
                f"'{constraint.name}' relates directions seen by '{frames[0]}' and '{frames[1]}' -- "
                "no world pose of the one wrt the other is declared, and the angle reads it at runtime",
                **get_location(binary),
            )
        return pose
    table = GEOMETRIC_DISTANCE_OPS if form == ViewForm.DistanceFrom else GEOMETRIC_PROJECTION_OPS
    op_type = table[(geometric_operand_kind(binary.left), geometric_operand_kind(binary.right))]
    stem = f"geo-distance-{motion.name}-{constraint.name}"
    primitive = binary.right.resolved
    if op_type in LINE_LINE_OPS:
        frame = geo_prop(binary.left.resolved.direction.resolved.props, "as-seen-by")
        pairs = [
            GeoPropPair(None, GeometricPropKey.Of, frame=str(primitive.of.uri)),
            GeoPropPair(None, GeometricPropKey.Wrt, frame=frame),
            GeoPropPair(None, GeometricPropKey.AsSeenBy, frame=frame),
        ]
        return WorldQuantity(motion, WorldQuantityType.Pose, stem, GeometricProps(None, pairs))
    point = distance_operand(binary.left, world_quantities)
    point_wrt = stated_pose_frames(point)[1]
    primitive_frame = str(primitive.of.uri)
    if op_type == "PointLineToLinearDistance" and primitive_frame == point_wrt:
        return WorldQuantity(motion, WorldQuantityType.Pose, stem, point.props)
    origin = existing_world_pose(world_quantities, primitive_frame, point_wrt)
    if origin is None:
        raise TextXSemanticError(
            f"'{constraint.name}' measures from '{primitive.name}' -- no world pose of "
            f"'{primitive_frame}' wrt '{point_wrt}' is declared, and the operator reads it at runtime",
            **get_location(binary),
        )
    return WorldQuantity(motion, WorldQuantityType.Pose, stem, origin.props)


def compared_world_pose(quantity: ContextQuantity, constraints: list, world_quantities: dict) -> WorldQuantity | None:
    """The carrier of the first equality constraint holding a world pose to QUANTITY, if any."""
    for constraint in constraints:
        reference = constraint.expr.reference if isinstance(constraint.expr, EqualityConstraint) else None
        if reference is None or reference.quantity is None or reference.quantity.name != quantity.name:
            continue
        target = constraint_carrier(constraint, world_quantities)
        if target is not None:
            return target
    return None


def pose_frame_source(
    quantity: ContextQuantity, constraints: list, world_quantities: dict
) -> tuple[tuple[str, str, str], WorldQuantity | ContextQuantity] | None:
    """The (of, wrt, as-seen-by) names a literal pose stating none takes, and the quantity naming them.

    In this order: a path it ends, its relative base, a component reference, or the world pose an
    equality constraint compares it with. None when nothing states them.
    """
    value = quantity.value
    sources = []
    for sibling in quantity.parent.declaration:
        if not isinstance(sibling, ContextQuantity) or not isinstance(sibling.value, PathValue):
            continue
        endpoints = path_pose_endpoints(sibling)
        if quantity in endpoints:
            sources += endpoints
    relative = value.orientation.relative
    if relative is not None and relative.base.quantity is not None:
        sources.append(relative.base.quantity)
    sources += [
        ref.quantity
        for ref in (value.position.ref, value.orientation.ref)
        if ref is not None and ref.quantity is not None
    ]
    compared = compared_world_pose(quantity, constraints, world_quantities)
    if compared is not None:
        sources.append(compared)
    for source in sources:
        names = pose_frame_names(source)
        if names is not None:
            return names, source
    return None
