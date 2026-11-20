# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
# Author: Vamsi Kalagaturu
"""The operands a constraint's view operator reads, and the nodes they need, built once per constraint.

The carrier each plan holds is `classes.views.constraint_carrier`'s.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any

from rdf_utils.models.vocab import URI_QUDT_QK_LENGTH
from rdf_utils.namespace import NS_MM_QUDT_UNIT as QUDT_UNIT
from rdflib.namespace import RDF
from rdflib.term import URIRef
from textx import get_location
from textx.exceptions import TextXSemanticError

from motion_spec_dsl.classes.constraints import (
    ANGLE_VIEW_FORMS,
    BilateralConstraint,
    ConstraintSpecification,
    EqualityConstraint,
    GreaterThanConstraint,
    LessThanConstraint,
    OutsideConstraint,
    ViewForm,
)
from motion_spec_dsl.classes.context import (
    GEOMETRIC_DISTANCE_OPS,
    GEOMETRIC_PROJECTION_OPS,
    UNSIGNED_GEOMETRIC_DISTANCE_OPS,
    ContextQuantity,
    Measure,
    QuantityType,
    WorldQuantity,
    geo_prop,
    geometric_operand_kind,
    literal_xyz,
    seen_by_frame,
    stated_pose_frames,
)
from motion_spec_dsl.classes.views import (
    LINE_LINE_OPS,
    binary_view_carrier,
    constraint_carrier,
    derived_view_constraint,
    distance_operand,
    existing_world_pose,
)
from motion_spec_dsl.rdf.emission import (
    Emission,
    declared_uri,
    owned_uri,
)
from motion_spec_dsl.rdf.geometry import frame_origin
from motion_spec_dsl.vocab import (
    GEOM_COORD,
    GEOM_ENT,
    GEOM_OP,
    GEOM_OP_EXT,
    GEOM_REL,
    QUDT_QKIND,
    QUDT_SCHEMA,
)


@dataclass(frozen=True)
class DistancePlan:
    """A distance relation's pose endpoints, carrier, and the origin Points it is between."""

    start: WorldQuantity | ContextQuantity
    end: WorldQuantity | ContextQuantity
    target: WorldQuantity
    relation_a: str
    relation_b: str


@dataclass(frozen=True)
class AnglePlan:
    """An angle's directions (a plane by its normal), carrier pose, and the operands it is between."""

    moving: ContextQuantity
    reference: ContextQuantity
    target: WorldQuantity
    relation_a: str
    relation_b: str


@dataclass(frozen=True)
class GeometricDistancePlan:
    """A Table II expression's operator, operands and carrier.

    A point operator carries a `direction`; a line-line one a `pose` difference of its two
    origin poses `diff_in1`/`diff_in2`.
    """

    op_type: str
    in1: str
    in2: str
    direction: str | None
    pose: str | None
    diff_in1: str | None
    diff_in2: str | None
    # point origin (ops 1-3) or the two lines (ops 4-5)
    relation_a: str
    relation_b: str
    # point frame (ops 1-3) or shared direction frame (ops 4-5)
    gradient_frame: str
    target: WorldQuantity


@dataclass(frozen=True)
class ReferencePlan:
    """The reference a constraint is held to, and what writes it while the motion runs.

    The constraint emitter records one per constraint as it decides the reference, and anything
    emitted later (a handler's controllers) reads it here instead of from the graph.

    - `stated`: the node the model writes down: a literal, a quantity or a view of one, a
      duration, or a goal status. Its value is fixed for the run, or read from the deployment
      config or a snapshot when the quantity says so. None when only a generator writes it.
    - `path`: the view of a path evaluator's output, for a constraint held `on` a path.
    - `profile`: a velocity profile's output, shaping the reference toward `stated` (or toward
      the profile's own top speed along a path).
    - `admittance`: an admittance filter's output, yielding the reference to the measured
      force. It supersedes a profile.
    - `reference`: what the constraint's `cstr:reference-value` holds: the last of the
      generators above that applies, else `stated`.
    """

    stated: URIRef | None
    path: URIRef | None
    profile: URIRef | None
    admittance: URIRef | None
    reference: URIRef


def derived_scalar_spec(em: Emission, quantity: ContextQuantity) -> ConstraintSpecification:
    """A spec scalar's view as a constraint, one per quantity so its plan is built once."""
    if quantity not in em.derived_scalar_specs:
        em.derived_scalar_specs[quantity] = derived_view_constraint(quantity)
    return em.derived_scalar_specs[quantity]


def derived_scalar_quantity(em: Emission, quantity: ContextQuantity, world_quantities) -> WorldQuantity:
    """The carrier a spec scalar defined by a binary view resolves to, its ops emitted once.

    Raises:
        TextXSemanticError: when its view resolves to no world quantity, as a plane-to-direction angle
    """
    if quantity not in em.derived_scalar_carriers:
        target = resolve_constraint_quantity(em, derived_scalar_spec(em, quantity), world_quantities)
        if target is None:
            raise TextXSemanticError(
                f"'{quantity.name}' derives its value from no world quantity", **get_location(quantity)
            )
        em.derived_scalar_carriers[quantity] = target
    return em.derived_scalar_carriers[quantity]


def resolve_constraint_quantity(em: Emission, spec: ConstraintSpecification, world_quantities) -> WorldQuantity | None:
    """The world quantity a constraint acts on: a plan's carrier, the view's quantity, or None for a clock."""
    if spec.view.elapsed is not None:
        return None
    form = spec.view_form
    if form == ViewForm.DistanceBetween:
        return distance_plan(em, spec, world_quantities).target
    if form in ANGLE_VIEW_FORMS:
        return angle_plan(em, spec, world_quantities).target
    if form in (ViewForm.DistanceFrom, ViewForm.ProjectionOn):
        return geometric_distance_plan(em, spec, world_quantities).target
    return constraint_carrier(spec, world_quantities)


def distance_plan(em: Emission, spec: ConstraintSpecification, world_quantities) -> DistancePlan:
    """A `distance between` relation's pose endpoints, their origin Points, and its motion-qualified carrier."""
    if spec in em.view_plans:
        return em.view_plans[spec]
    start = distance_operand(spec.view.binary.left, world_quantities)
    end = distance_operand(spec.view.binary.right, world_quantities)
    start_frame = stated_pose_frames(start)[0]
    end_frame = stated_pose_frames(end)[0]
    target = binary_view_carrier(spec, world_quantities)
    relation_a = str(frame_origin(em, owned_uri(em, start_frame, start)))
    relation_b = str(frame_origin(em, owned_uri(em, end_frame, end)))
    plan = DistancePlan(start, end, target, relation_a, relation_b)
    em.view_plans[spec] = plan
    return plan


def check_pointwise_alignment(spec: ConstraintSpecification, right: Any) -> None:
    """Reject a point-target alignment off a signed unit frame axis, or a cone bound that is not positive."""
    expr = spec.expr
    if spec.view_form == ViewForm.Alignment:
        literal = literal_xyz(right.value.coords)
        nonzero = [v for v in literal if abs(v) > 1e-9] if literal is not None else []
        if len(nonzero) != 1 or abs(abs(nonzero[0]) - 1.0) > 1e-6:
            raise TextXSemanticError(
                f"'{spec.name}' reference operand is no signed unit frame axis -- a point "
                "target aligns with exactly one axis, +-1",
                **get_location(spec),
            )
    cone = expr.threshold if isinstance(expr, LessThanConstraint) else None
    cone = expr.upper if isinstance(expr, BilateralConstraint) else cone
    if cone is not None and cone.bare is not None and cone.bare.value <= 0.0:
        raise TextXSemanticError(
            f"'{spec.name}' bounds its band at {cone.bare.value} -- the bound is positive",
            **get_location(spec),
        )


def bound_radians(spec: ConstraintSpecification, ref: Any, role: str) -> float | None:
    """An angle bound in radians, None when it states no measure; rejects a non-angle or one outside [0, pi]."""
    measure = ref.bare
    if measure is None and isinstance(ref.quantity, ContextQuantity) and isinstance(ref.quantity.resolved.value, Measure):
        measure = ref.quantity.resolved.value
    if measure is None:
        return None
    if measure.unit not in ("rad", "deg", ""):
        raise TextXSemanticError(f"'{spec.name}' states its {role} as no angle", **get_location(spec))
    value = measure.value * (math.pi / 180.0 if measure.unit == "deg" else 1.0)
    if not 0.0 <= value <= math.pi:
        raise TextXSemanticError(
            f"'{spec.name}' {role} is {value} rad -- the angle between two directions lies in [0, pi]",
            **get_location(spec),
        )
    return value


def check_angle_bounds(spec: ConstraintSpecification) -> None:
    """Reject an angle constraint whose bounds are no angles in [0, pi], or whose lower bound is not below its upper."""
    expr = spec.expr
    if isinstance(expr, EqualityConstraint):
        bounds = [(expr.reference, "target")]
    elif isinstance(expr, GreaterThanConstraint):
        bounds = [(expr.threshold, "threshold")]
    elif isinstance(expr, (BilateralConstraint, OutsideConstraint)):
        bounds = [(expr.lower, "lower bound"), (expr.upper, "upper bound")]
    else:
        bounds = []
    radians = [bound_radians(spec, ref, role) for ref, role in bounds]
    stated = [value for value in radians if value is not None]
    if len(stated) == 2 and not stated[0] < stated[1]:
        raise TextXSemanticError(f"'{spec.name}' lower bound is not below its upper bound", **get_location(spec))


def angle_plan(em: Emission, spec: ConstraintSpecification, world_quantities) -> AnglePlan:
    """An angle's directions, a plane standing in by its normal, and the declared pose relating them.

    Only the first operand moves; the pose is read at runtime, so it must be a declared world pose.
    """
    if spec in em.view_plans:
        return em.view_plans[spec]
    form = spec.view_form
    binary = spec.view.binary
    left = binary.left.resolved
    right = binary.right.resolved
    moving = left.direction.resolved if form == ViewForm.PlaneAngle else left
    reference = right.direction.resolved if form != ViewForm.Alignment else right
    if spec.alignment_is_pointwise:
        check_pointwise_alignment(spec, right)
    else:
        check_angle_bounds(spec)
    target = binary_view_carrier(spec, world_quantities)
    seen_by = seen_by_frame(reference)
    pose_seen_by = geo_prop(target.props, "as-seen-by") or geo_prop(target.props, "wrt")
    if pose_seen_by != seen_by:
        raise TextXSemanticError(
            f"'{spec.name}' reads '{target.name}', seen by '{pose_seen_by}', from "
            f"'{seen_by}' -- an angle answers in the frame the pose is seen by",
            **get_location(spec),
        )
    plan = AnglePlan(
        moving,
        reference,
        target,
        str(left.uri),
        str(right.uri),
    )
    em.view_plans[spec] = plan
    return plan


def geometric_distance_plan(em: Emission, spec: ConstraintSpecification, world_quantities) -> GeometricDistancePlan:
    """A Table II expression's operator, operands and carrier, over declared world poses."""
    if spec in em.view_plans:
        return em.view_plans[spec]
    binary = spec.view.binary
    a_ref, b_ref = binary.left, binary.right
    table = GEOMETRIC_DISTANCE_OPS if spec.view_form == ViewForm.DistanceFrom else GEOMETRIC_PROJECTION_OPS
    op_type = table[(geometric_operand_kind(a_ref), geometric_operand_kind(b_ref))]
    expr = spec.expr
    drives_to_zero = (
        isinstance(expr, EqualityConstraint) and expr.reference.bare is not None and expr.reference.bare.value == 0.0
    ) or (
        isinstance(expr, BilateralConstraint)
        and expr.lower.bare is not None
        and expr.upper.bare is not None
        and expr.lower.bare.value == 0.0
        and expr.upper.bare.value == 0.0
    )
    if spec.view_form == ViewForm.DistanceFrom and op_type in UNSIGNED_GEOMETRIC_DISTANCE_OPS and drives_to_zero:
        raise TextXSemanticError(
            f"'{spec.name}' drives an unsigned distance to zero, where its derivative is "
            "undefined -- state the coincidence as signed projections",
            **get_location(spec),
        )
    motion = spec.motion
    primitive = b_ref.resolved
    primitive_direction = primitive.direction.resolved
    if op_type in LINE_LINE_OPS:
        target = binary_view_carrier(spec, world_quantities)
        stem = target.name
        line_a = a_ref.resolved
        direction_a = line_a.direction.resolved
        frame = geo_prop(direction_a.props, "as-seen-by")
        if frame is None:
            raise TextXSemanticError(
                f"direction '{direction_a.name}' of line '{line_a.name}' states no 'as-seen-by' -- the "
                "line-line operator reads both lines in it",
                **get_location(direction_a),
            )
        origin_a = existing_world_pose(world_quantities, str(line_a.of.uri), frame)
        origin_b = existing_world_pose(world_quantities, str(primitive.of.uri), frame)
        if origin_a is None or origin_b is None:
            raise TextXSemanticError(
                f"'{spec.name}' relates lines of '{line_a.of.name}' and '{primitive.of.name}' -- a "
                f"world pose of each wrt '{frame}' must be declared, the operator differences them",
                **get_location(spec),
            )
        pose_diff = owned_uri(em, f"{stem}-pose-diff", motion)
        diff_op = owned_uri(em, f"compute-{stem}-pose-diff", motion)
        em.graph.add((diff_op, RDF.type, GEOM_OP_EXT.PoseDiffEvaluator))
        em.graph.add((diff_op, GEOM_OP.in1, URIRef(origin_a.uri)))
        em.graph.add((diff_op, GEOM_OP.in2, URIRef(origin_b.uri)))
        em.graph.add((diff_op, GEOM_OP.out, pose_diff))
        point_node = declared_uri(f"point-{stem}-origin", motion)
        em.graph.add((point_node, RDF.type, GEOM_ENT.Point))
        em.graph.add((pose_diff, RDF.type, GEOM_COORD.PoseDifferenceCoordinate))
        em.graph.add((pose_diff, RDF.type, GEOM_COORD.VectorXYZ))
        em.graph.add((pose_diff, QUDT_SCHEMA.hasQuantityKind, QUDT_QKIND.PlaneAngle))
        em.graph.add((pose_diff, QUDT_SCHEMA.hasQuantityKind, URI_QUDT_QK_LENGTH))
        em.graph.add((pose_diff, GEOM_REL["reference-point"], point_node))
        em.graph.add((pose_diff, GEOM_COORD["as-seen-by"], owned_uri(em, frame, motion)))
        em.graph.add((pose_diff, QUDT_SCHEMA.unit, QUDT_UNIT.M))
        em.graph.add((pose_diff, QUDT_SCHEMA.unit, QUDT_UNIT.RAD))
        plan = GeometricDistancePlan(
            op_type=op_type,
            in1=str(direction_a.uri),
            in2=str(primitive_direction.uri),
            direction=None,
            pose=str(pose_diff),
            diff_in1=str(origin_a.uri),
            diff_in2=str(origin_b.uri),
            relation_a=str(line_a.uri),
            relation_b=str(primitive.uri),
            gradient_frame=frame,
            target=target,
        )
        em.view_plans[spec] = plan
        return plan
    point = distance_operand(a_ref, world_quantities)
    point_of, point_wrt, _ = stated_pose_frames(point)
    primitive_seen_by = geo_prop(primitive_direction.props, "as-seen-by")
    if primitive_seen_by != point_wrt:
        role = "normal" if primitive.type == QuantityType.Plane else "direction"
        raise TextXSemanticError(
            f"constraint '{spec.name}' states '{primitive.name}' {role} as seen by "
            f"'{primitive_seen_by}' -- it is seen by '{point_wrt}', the point's reference frame",
            **get_location(spec),
        )
    primitive_frame = str(primitive.of.uri)
    is_body_line = op_type == "PointLineToLinearDistance" and primitive_frame == point_wrt
    origin = point if is_body_line else existing_world_pose(world_quantities, primitive_frame, point_wrt)
    if origin is None:
        raise TextXSemanticError(
            f"'{spec.name}' measures from '{primitive.name}' -- no world pose of "
            f"'{primitive_frame}' wrt '{point_wrt}' is declared, and the operator reads it at runtime",
            **get_location(spec),
        )
    target = binary_view_carrier(spec, world_quantities)
    plan = GeometricDistancePlan(
        op_type="PointBodyLineToLinearDistance" if is_body_line else op_type,
        in1=str(point.uri),
        in2=str(origin.uri),
        direction=str(primitive_direction.uri),
        pose=None,
        diff_in1=None,
        diff_in2=None,
        relation_a=str(frame_origin(em, owned_uri(em, point_of, motion))),
        relation_b=str(primitive.uri),
        gradient_frame=point_wrt,
        target=target,
    )
    em.view_plans[spec] = plan
    return plan
