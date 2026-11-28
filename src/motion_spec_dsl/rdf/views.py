# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
# Author: Vamsi Kalagaturu
"""The scalars constraints read, the map:Views exposing them, and the operators computing them."""

from __future__ import annotations

from typing import Any
from uuid import NAMESPACE_URL, uuid5

from rdf_utils.namespace import NS_MM_GEOM_REL, NS_MM_QUDT_QTY
from rdf_utils.namespace import NS_MM_QUDT_UNIT as QUDT_UNIT
from rdflib.namespace import RDF
from rdflib.term import URIRef
from textx import get_location
from textx.exceptions import TextXSemanticError

from motion_spec_dsl.classes.constraints import (
    ANGLE_VIEW_FORMS,
    ConstraintSpecification,
    EqualityConstraint,
    ViewForm,
)
from motion_spec_dsl.classes.context import (
    GEOMETRIC_DISTANCE_RELATION,
    QuantityType,
    WorldQuantityType,
    geo_prop,
    scalar_type,
    seen_by_frame,
    stated_pose_frames,
)
from motion_spec_dsl.classes.motion_spec import GuardedMotion
from motion_spec_dsl.rdf.common import (
    alignment_id,
    scalar_id,
)
from motion_spec_dsl.rdf.emission import (
    CoordSelection,
    Emission,
    add_quantity,
    emit_quantity_kind,
)
from motion_spec_dsl.rdf.geometry import (
    emit_direction_coordinate,
    map_view,
    view_node,
)
from motion_spec_dsl.rdf.model import WORLD_SPECS
from motion_spec_dsl.rdf.plans import (
    angle_plan,
    distance_plan,
    geometric_distance_plan,
    resolve_constraint_quantity,
)
from motion_spec_dsl.rdf.quantities import path_geometry_node
from motion_spec_dsl.vocab import (
    CSTR_HDL_EXT,
    GEOM_COORD,
    GEOM_OP,
    GEOM_OP_EXT,
    GEOM_REL,
    GEOM_REL_EXT,
    MAP,
    MAP_EXT,
    QUDT_QKIND,
    QUDT_SCHEMA,
)

ANGLE_RELATION_TYPES: dict[ViewForm | None, URIRef] = {
    ViewForm.Alignment: GEOM_REL_EXT.DirectionDirectionAngularDistance,
    ViewForm.IncidentAngle: GEOM_REL_EXT.DirectionPlaneAngularDistance,
    ViewForm.PlaneAngle: GEOM_REL_EXT.PlanePlaneAngularDistance,
}


def emit_pose_scalar(em: Emission, motion: GuardedMotion, quantity: Any) -> None:
    """A pose quantity's whole-pose scalar, framed by its of and wrt frames when it states both."""
    pose_scalar = quantity.derived_uri(scalar_id(quantity, "pose", None))
    add_quantity(em, pose_scalar, QuantityType.Pose)
    of_name = geo_prop(quantity.props, "of")
    wrt_name = geo_prop(quantity.props, "wrt")
    seen_by = geo_prop(quantity.props, "as-seen-by") or wrt_name
    if of_name and wrt_name:
        em.graph.add((pose_scalar, GEOM_REL.of, URIRef(of_name)))
        em.graph.add((pose_scalar, GEOM_REL["with-respect-to"], URIRef(wrt_name)))
        em.graph.add((pose_scalar, GEOM_COORD["as-seen-by"], URIRef(seen_by)))


def emit_axis_view(em: Emission, motion: GuardedMotion, quantity: Any, subspace: str | None, axis: str, seen: set) -> None:
    """The scalar one axis of QUANTITY's subspace reads and the map:View exposing it, unless SEEN holds it."""
    if subspace is None or (quantity.name, subspace, axis) in seen:
        return
    world_view = WORLD_SPECS[quantity.type].views.get(subspace)
    if world_view is None:
        raise TextXSemanticError(
            f"'{quantity.name}' is a {quantity.type}, which has no '{subspace}' to view",
            **get_location(quantity),
        )
    seen.add((quantity.name, subspace, axis))
    axis_scalar_id = scalar_id(quantity, subspace, axis)
    scalar_node = quantity.derived_uri(axis_scalar_id)
    add_quantity(em, scalar_node, scalar_type(quantity, subspace, axis))
    view = quantity.derived_uri(f"view-{axis_scalar_id}")
    if quantity.type == WorldQuantityType.Pose:
        map_subspace = MAP_EXT.orientation if subspace == "rotation" else MAP_EXT.position
        map_view(em, view, None, URIRef(quantity.uri), scalar_node, map_subspace, axis)
    else:
        map_view(em, view, world_view.view_type, URIRef(quantity.uri), scalar_node, MAP[world_view.subspace], axis)


def emit_constraint_view(em: Emission, motion: GuardedMotion, spec: ConstraintSpecification, quantity: Any, seen: set) -> None:
    """The scalar and map:View of the subspace SPEC views on QUANTITY, unless SEEN already holds them.

    An unaxed pose rotation has none here: the constraint reads the pose's orientation view.
    """
    subspace = spec.view_subspace
    axis = str(spec.view.axis) if spec.view.axis is not None else None
    is_pose = quantity.type == WorldQuantityType.Pose
    # a norm names no axis: the sweep below skips it
    if spec.view_form == ViewForm.Norm:
        # a speed driven along its controller's direction reads that velocity, not the norm
        if spec in em.gradient_nodes:
            return
        # view_node emits a norm once; only a pose position's distance has a direction
        direction = em.norm_directions.get(view_node(em, spec.view, motion))
        if direction is not None:
            em.gradient_nodes[spec] = direction
        return
    if is_pose and subspace == "rotation" and axis is None:
        return
    if is_pose and subspace == "pose":
        if (quantity.name, "pose", None) not in seen:
            seen.add((quantity.name, "pose", None))
            emit_pose_scalar(em, motion, quantity)
        return
    if is_pose and subspace in {"position", "orientation"} and axis is None:
        if (quantity.name, subspace, None) not in seen:
            seen.add((quantity.name, subspace, None))
            view_node(em, spec.view, motion)
        return
    if axis is not None:
        emit_axis_view(em, motion, quantity, subspace, axis, seen)


def emit_scalar_views(
    em: Emission, motion: GuardedMotion, constraints: list[ConstraintSpecification], world_quantities: dict
) -> None:
    """The scalar and map:View of each subspace a constraint views, once per motion."""
    seen = set()
    for spec in constraints:
        quantity = resolve_constraint_quantity(em, spec, world_quantities)
        if quantity is not None:
            emit_constraint_view(em, motion, spec, quantity, seen)
    for spec in constraints:
        quantity = resolve_constraint_quantity(em, spec, world_quantities)
        if quantity is None:
            continue
        subspace = spec.view_subspace
        axis = str(spec.view.axis) if spec.view.axis is not None else None
        if scalar_type(quantity, subspace, None) in (QuantityType.Angle, QuantityType.PlaneAngle):
            add_quantity(em, quantity.derived_uri(scalar_id(quantity, subspace, axis)), scalar_type(quantity, subspace, axis))


def distance_relation(
    em: Emission, relations: dict, kind: str, a_uri: str, b_uri: str, relation_type: URIRef
) -> URIRef:
    """The relation two entities stand in, minted once per pair and shared by every motion measuring it.

    No declaration owns it, so it is named under its first entity by the second's UUIDv5, as rdf-utils
    names a derived location: the same pair is the same relation, whatever measures it.
    """
    key = (str(a_uri), str(b_uri))
    if key not in relations:
        node = URIRef(f"{a_uri}/{kind}/{uuid5(NAMESPACE_URL, str(b_uri))}")
        em.graph.add((node, RDF.type, relation_type))
        em.graph.add((node, GEOM_REL["between-entities"], URIRef(a_uri)))
        em.graph.add((node, GEOM_REL["between-entities"], URIRef(b_uri)))
        relations[key] = node
    return relations[key]


def emit_map_operations(
    em: Emission, motion, constraints: list[ConstraintSpecification], world_quantities: dict
) -> None:
    """The geometry operators computing each constraint's scalar from the poses and directions it reads."""
    angle_ops = set()
    for spec in constraints:
        quantity = resolve_constraint_quantity(em, spec, world_quantities)
        if quantity is None or quantity.type != WorldQuantityType.Pose:
            continue
        subspace = spec.view_subspace
        if subspace != "rotation" or spec.view.axis is None:
            continue
        axis = str(spec.view.axis)
        angle_id = scalar_id(quantity, subspace, axis)
        if angle_id in angle_ops:
            continue
        angle_ops.add(angle_id)
        op_node = motion.derived_uri(f"compute-{angle_id}")
        em.graph.add((op_node, RDF.type, GEOM_OP.PoseToAngleAroundAxis))
        em.graph.add((op_node, GEOM_OP.pose, URIRef(quantity.uri)))
        em.graph.add((op_node, GEOM_OP.angle, quantity.derived_uri(angle_id)))
        em.graph.add((op_node, GEOM_OP.axis, GEOM_OP[axis]))
    for forms, emit_operation in MAP_OPERATION_PASSES:
        for spec in constraints:
            if spec.view_form in forms:
                emit_operation(em, motion, spec, world_quantities)


def emit_distance_between_op(em: Emission, motion, spec: ConstraintSpecification, world_quantities: dict) -> None:
    """The distance between two poses' origins, and which coordinate of each pose it reads."""
    plan = distance_plan(em, spec, world_quantities)
    distance_id = scalar_id(plan.target, "distance", None)
    if distance_id in em.emitted_distance_ops:
        return
    em.emitted_distance_ops.add(distance_id)
    distance_node = plan.target.derived_uri(distance_id)
    add_quantity(em, distance_node, QuantityType.Distance)
    em.graph.add((distance_node, RDF.type, GEOM_COORD.DistanceReference))
    relation = distance_relation(
        em,
        em.linear_distance_relations,
        "linear-distance",
        plan.relation_a,
        plan.relation_b,
        GEOM_REL.PointToPointDistance,
    )
    em.graph.add((distance_node, GEOM_COORD.of, relation))
    # origin Points cannot tell a live pose from its snapshot
    policy = URIRef(f"{distance_node}-selection-policy")
    for index, operand in enumerate((plan.start, plan.end)):
        operand_pose = URIRef(operand.uri)
        pose_relation = em.component_relations.get((operand_pose, "pose"))
        if pose_relation is None:
            continue
        em.coord_selections[
            CoordSelection(
                distance_node,
                URIRef(f"{distance_node}-operand-{index}-selection"),
                pose_relation,
                operand_pose,
                policy,
                "distance operand: the coordinate the constraint names",
            )
        ] = None


def emit_angle_op(em: Emission, motion, spec: ConstraintSpecification, world_quantities: dict) -> None:
    """An angle between directions or planes: the rotated operand, the angle, and its gradient or error."""
    plan = angle_plan(em, spec, world_quantities)
    angle_id = alignment_id(plan.target, spec)
    if angle_id not in em.emitted_angle_ops:
        em.emitted_angle_ops[angle_id] = emit_angle_operators(em, motion, spec, plan, angle_id)
    gradient_node = em.emitted_angle_ops[angle_id]
    if gradient_node is not None:
        em.gradient_nodes[spec] = gradient_node


def emit_angle_operators(em: Emission, motion, spec: ConstraintSpecification, plan, angle_id: str) -> URIRef | None:
    """The operators of one angle: the rotated operand, the angle, and its gradient or pointwise
    error; returns the gradient node, None for a pointwise alignment."""
    form = spec.view_form
    reference_frame = URIRef(stated_pose_frames(plan.target)[1])
    reference = URIRef(plan.reference.uri)
    rotated_node = motion.derived_uri(f"{angle_id}-rotated")
    emit_direction_coordinate(em, rotated_node, reference_frame)
    rotate_op = motion.derived_uri(f"compute-{angle_id}-rotated")
    em.graph.add((rotate_op, RDF.type, GEOM_OP.RotateDirectionDistalToProximalWithPose))
    em.graph.add((rotate_op, GEOM_OP.pose, URIRef(plan.target.uri)))
    em.graph.add((rotate_op, GEOM_OP["from"], URIRef(plan.moving.uri)))
    em.graph.add((rotate_op, GEOM_OP.to, rotated_node))
    theta_node = plan.target.derived_uri(angle_id)
    add_quantity(em, theta_node, QuantityType.Angle)
    em.graph.add((theta_node, GEOM_COORD["as-seen-by"], reference_frame))
    relation = distance_relation(
        em,
        em.angular_distance_relations,
        "angular-distance",
        plan.relation_a,
        plan.relation_b,
        ANGLE_RELATION_TYPES[form],
    )
    em.graph.add((theta_node, GEOM_COORD.of, relation))
    angle_op = motion.derived_uri(f"compute-{angle_id}")
    em.graph.add((angle_op, GEOM_OP.angle, theta_node))
    if form == ViewForm.IncidentAngle:
        gradient_node = motion.derived_uri(f"{angle_id}-gradient")
        emit_direction_coordinate(em, gradient_node, reference_frame)
        em.graph.add((angle_op, RDF.type, GEOM_OP_EXT.DirectionPlaneToAngularDistance))
        em.graph.add((angle_op, GEOM_OP.in1, rotated_node))
        em.graph.add((angle_op, GEOM_OP.in2, reference))
        em.graph.add((angle_op, GEOM_OP_EXT.gradient, gradient_node))
        return gradient_node
    em.graph.add((angle_op, RDF.type, GEOM_OP.PlanarAngleFromDirections))
    em.graph.add((angle_op, GEOM_OP["from-directions"], rotated_node))
    em.graph.add((angle_op, GEOM_OP["from-directions"], reference))
    if form == ViewForm.Alignment and spec.alignment_is_pointwise:
        vector_node = motion.derived_uri(f"{angle_id}-error")
        add_quantity(em, vector_node, QuantityType.Vector, QUDT_QKIND.PlaneAngle)
        em.graph.add((vector_node, RDF.type, GEOM_COORD.VectorXYZ))
        em.graph.set((vector_node, QUDT_SCHEMA.unit, QUDT_UNIT.RAD))
        em.graph.add((vector_node, GEOM_COORD["as-seen-by"], reference_frame))
        vector_op = motion.derived_uri(f"compute-{angle_id}-error")
        em.graph.add((vector_op, RDF.type, GEOM_OP_EXT.RotationVectorFromDirections))
        em.graph.add((vector_op, GEOM_OP.in1, rotated_node))
        em.graph.add((vector_op, GEOM_OP.in2, reference))
        em.graph.add((vector_op, GEOM_OP.out, vector_node))
        return None
    gradient_node = motion.derived_uri(f"{angle_id}-gradient")
    emit_direction_coordinate(em, gradient_node, reference_frame)
    gradient_op = motion.derived_uri(f"compute-{angle_id}-gradient")
    em.graph.add((gradient_op, RDF.type, GEOM_OP_EXT.AngleGradientFromDirections))
    em.graph.add((gradient_op, GEOM_OP.in1, rotated_node))
    em.graph.add((gradient_op, GEOM_OP.in2, reference))
    em.graph.add((gradient_op, GEOM_OP_EXT.gradient, gradient_node))
    return gradient_node


def emit_geometric_distance_op(em: Emission, motion, spec: ConstraintSpecification, world_quantities: dict) -> None:
    """A distance from or projection on a line or plane, with its gradient and a body line's moment."""
    plan = geometric_distance_plan(em, spec, world_quantities)
    distance_id = scalar_id(plan.target, spec.view_subspace, None)
    if distance_id in em.emitted_geometric_distance_ops:
        em.gradient_nodes[spec] = em.emitted_geometric_distance_ops[distance_id]
        return
    is_body_line = plan.op_type == "PointBodyLineToLinearDistance"
    distance_node = plan.target.derived_uri(distance_id)
    add_quantity(em, distance_node, QuantityType.Distance)
    relation_name = GEOMETRIC_DISTANCE_RELATION[plan.op_type]
    relation_type = NS_MM_GEOM_REL[relation_name] if is_body_line else GEOM_REL_EXT[relation_name]
    relation = distance_relation(
        em, em.linear_distance_relations, "linear-distance", plan.relation_a, plan.relation_b, relation_type
    )
    em.graph.add((distance_node, GEOM_COORD.of, relation))
    gradient_frame = URIRef(plan.gradient_frame)
    gradient_id = f"{distance_id}-gradient"
    gradient_node = motion.derived_uri(gradient_id)
    em.emitted_geometric_distance_ops[distance_id] = gradient_node
    em.gradient_nodes[spec] = gradient_node
    emit_direction_coordinate(em, gradient_node, gradient_frame)
    op_node = motion.derived_uri(f"compute-{distance_id}")
    em.graph.add((op_node, RDF.type, GEOM_OP_EXT[plan.op_type]))
    em.graph.add((op_node, GEOM_OP.in1, URIRef(plan.in1)))
    em.graph.add((op_node, GEOM_OP.in2, URIRef(plan.in2)))
    if plan.direction is not None:
        em.graph.add((op_node, GEOM_OP.direction, URIRef(plan.direction)))
    if plan.pose is not None:
        em.graph.add((op_node, GEOM_OP.pose, URIRef(plan.pose)))
    em.graph.add((op_node, GEOM_OP.distance, distance_node))
    em.graph.add((op_node, GEOM_OP_EXT.gradient, gradient_node))
    if is_body_line:
        moment_node = motion.derived_uri(f"{gradient_id}-moment")
        emit_direction_coordinate(em, moment_node, gradient_frame)
        em.graph.add((op_node, GEOM_OP_EXT["gradient-moment"], moment_node))


# one pass per form group, in order: the two distance passes share one relation pool
MAP_OPERATION_PASSES = (
    ({ViewForm.DistanceBetween}, emit_distance_between_op),
    (ANGLE_VIEW_FORMS, emit_angle_op),
    ({ViewForm.DistanceFrom, ViewForm.ProjectionOn}, emit_geometric_distance_op),
)


def emit_path_following(em: Emission, constraints: list[ConstraintSpecification], world_quantities: dict) -> None:
    """One projection per path a motion's constraints follow: where on it the frame already is.

    It replaces a commanded path parameter: nothing upstream writes the parameter, so nothing
    can outrun the robot.
    """
    followed = {}
    for spec in constraints:
        operand = spec.view.moving or spec.view.on
        if operand is not None:
            followed[operand.path.quantity.resolved] = spec
    for spec in constraints:
        if not isinstance(spec.expr, EqualityConstraint) or spec.expr.reference.quantity is None:
            continue
        reference = spec.expr.reference.quantity.resolved
        if reference in followed:
            raise TextXSemanticError(
                f"'{spec.name}' pins '{spec.motion.name}' to a setpoint on the path "
                f"'{followed[reference].name}' it already follows -- a path constrains "
                "geometry, not timing; drop the equality",
                **get_location(spec),
            )
    for spec in constraints:
        operand = spec.view.moving or spec.view.on or spec.view.progress
        if operand is None:
            continue
        path = operand.path.quantity.resolved
        if path in em.followed_paths:
            continue
        projection_node = path.derived_uri(f"projection-{path.name}")
        moved_pose = operand.moved
        path_node = path_geometry_node(path)
        as_seen_by = URIRef(seen_by_frame(moved_pose))
        parameter_node = path.derived_uri(f"{path.name}-s")
        em.graph.add((parameter_node, RDF.type, QUDT_SCHEMA.Quantity))
        emit_quantity_kind(em, parameter_node, NS_MM_QUDT_QTY["Dimensionless"])
        em.graph.add((parameter_node, QUDT_SCHEMA.unit, QUDT_UNIT.UNITLESS))
        speed_node = path.derived_uri(f"{path.name}-along-speed")
        add_quantity(em, speed_node, QuantityType.LinearVelocity)
        em.followed_paths[path] = (parameter_node, speed_node)
        em.graph.add((projection_node, RDF.type, GEOM_OP_EXT.PathProjection))
        em.graph.add((projection_node, GEOM_OP_EXT.path, path_node))
        em.graph.add((projection_node, GEOM_OP.pose, URIRef(moved_pose.uri)))
        em.graph.add((projection_node, GEOM_OP_EXT["path-parameter"], parameter_node))
        frame_node = path.derived_uri(f"frame-{path.name}")
        em.graph.add((frame_node, RDF.type, GEOM_OP_EXT.PathTangentFrame))
        em.graph.add((frame_node, GEOM_OP_EXT.path, path_node))
        em.graph.add((frame_node, GEOM_OP_EXT["path-parameter"], parameter_node))
        directions = {term: path.derived_uri(f"{path.name}-{term}") for term in ("tangent", "normal-a", "normal-b")}
        for term, direction_node in directions.items():
            em.graph.add((direction_node, RDF.type, QUDT_SCHEMA.Quantity))
            emit_direction_coordinate(em, direction_node, as_seen_by)
            em.graph.add((frame_node, GEOM_OP_EXT[term], direction_node))
        of_frame, wrt_frame, _ = stated_pose_frames(moved_pose)
        # the twist seen in the frame the tangent is: the speed along it is their dot product
        twists = [
            quantity
            for quantity in world_quantities.by_frames.get(
                (WorldQuantityType.VelocityTwist, of_frame, wrt_frame), []
            )
            if seen_by_frame(quantity) == str(as_seen_by)
        ]
        if len(twists) != 1:
            raise TextXSemanticError(
                f"'{path.name}' moves '{moved_pose.name}' along a path, so it reads its speed from "
                f"the world velocity twist of '{of_frame}' wrt '{wrt_frame}' seen by "
                f"'{as_seen_by}'; {len(twists) or 'none'} of them are declared",
                **get_location(path),
            )
        twist = twists[0]
        along_node = path.derived_uri(f"along-{path.name}")
        em.graph.add((along_node, RDF.type, GEOM_OP_EXT.TwistToLinearVelocityAlong))
        em.graph.add((along_node, GEOM_OP["in"], URIRef(twist.uri)))
        em.graph.add((along_node, GEOM_OP.direction, directions["tangent"]))
        em.graph.add((along_node, GEOM_OP_EXT["along-speed"], speed_node))
        evaluator_node = path.derived_uri(f"evaluator-{path.name}")
        em.graph.add((evaluator_node, RDF.type, GEOM_OP_EXT.PathEvaluator))
        em.graph.add((evaluator_node, RDF.type, CSTR_HDL_EXT.SetpointGenerator))
        em.graph.add((evaluator_node, GEOM_OP_EXT.path, path_node))
        em.graph.add((evaluator_node, GEOM_OP_EXT["path-parameter"], parameter_node))
        em.graph.add((evaluator_node, GEOM_OP.out, em.path_references[path]))
