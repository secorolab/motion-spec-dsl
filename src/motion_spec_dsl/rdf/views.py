# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
# Author: Vamsi Kalagaturu
"""The scalars constraints read, the map:Views exposing them, and the operators computing them."""

from __future__ import annotations

from typing import Any

from rdf_utils.models.geom_rel import PoseModel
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
    constraint_scalar_id,
    scalar_id,
)
from motion_spec_dsl.rdf.emission import (
    Emission,
    add_quantity,
    declared_uri,
    emit_quantity_kind,
    model_local_path,
    owned_uri,
)
from motion_spec_dsl.rdf.geometry import (
    emit_direction_coordinate,
    map_view,
    record_coord_selection,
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
    QUDT_SCHEMA,
)

ANGLE_RELATION_TYPES: dict[ViewForm | None, URIRef] = {
    ViewForm.Alignment: GEOM_REL_EXT.DirectionDirectionAngularDistance,
    ViewForm.IncidentAngle: GEOM_REL_EXT.DirectionPlaneAngularDistance,
    ViewForm.PlaneAngle: GEOM_REL_EXT.PlanePlaneAngularDistance,
}


def emit_pose_scalar(em: Emission, motion: GuardedMotion, quantity: Any) -> None:
    """A pose quantity's whole-pose scalar, framed by its of and wrt frames when it states both."""
    pose_scalar = owned_uri(em, scalar_id(quantity, "pose", None), motion)
    add_quantity(em, pose_scalar, QuantityType.Pose)
    of_name = geo_prop(quantity.props, "of")
    wrt_name = geo_prop(quantity.props, "wrt")
    if of_name and wrt_name:
        em.graph.add((pose_scalar, GEOM_REL.of, owned_uri(em, of_name, quantity)))
        em.graph.add((pose_scalar, GEOM_REL["with-respect-to"], owned_uri(em, wrt_name, quantity)))
        em.graph.add((pose_scalar, GEOM_COORD["as-seen-by"], owned_uri(em, wrt_name, quantity)))


def emit_axis_view(em: Emission, motion: GuardedMotion, quantity: Any, subspace: str | None, axis: str, seen: set) -> None:
    """The scalar one axis of QUANTITY's subspace reads and the map:View exposing it, unless SEEN holds it."""
    if subspace is None or (quantity.name, subspace, axis) in seen:
        return
    world_view = WORLD_SPECS[quantity.type].views.get(subspace)
    if world_view is None:
        return
    seen.add((quantity.name, subspace, axis))
    axis_scalar_id = scalar_id(quantity, subspace, axis)
    scalar_node = owned_uri(em, axis_scalar_id, motion)
    add_quantity(em, scalar_node, scalar_type(quantity, subspace, axis))
    view = owned_uri(em, f"view-{axis_scalar_id}", motion)
    if quantity.type == WorldQuantityType.Pose:
        map_subspace = MAP_EXT.orientation if subspace == "rotation" else MAP_EXT.position
        map_view(em, view, None, URIRef(quantity.uri), scalar_node, map_subspace, axis)
    else:
        map_view(em, view, world_view.view_type, URIRef(quantity.uri), scalar_node, MAP[world_view.subspace], axis)


def emit_constraint_view(em: Emission, motion: GuardedMotion, spec: ConstraintSpecification, quantity: Any, seen: set) -> bool:
    """The scalar and map:View of the subspace SPEC views on QUANTITY, unless SEEN already holds them.

    Returns True for an unaxed pose rotation, which the motion's one rotation angle carries.
    """
    subspace = spec.view_subspace
    axis = str(spec.view.axis) if spec.view.axis is not None else None
    is_pose = quantity.type == WorldQuantityType.Pose
    # a norm names no axis: the sweep below skips it
    if spec.view_form == ViewForm.Norm:
        key = (constraint_scalar_id(quantity, spec),)
        if key not in seen:
            seen.add(key)
            view_node(em, spec.view, motion)
        return False
    if quantity.type not in WORLD_SPECS:
        return False
    if is_pose and subspace == "rotation" and axis is None:
        return True
    if is_pose and subspace == "pose":
        if (quantity.name, "pose", None) not in seen:
            seen.add((quantity.name, "pose", None))
            emit_pose_scalar(em, motion, quantity)
        return False
    if is_pose and subspace in {"position", "orientation"} and axis is None:
        if (quantity.name, subspace, None) not in seen:
            seen.add((quantity.name, subspace, None))
            view_node(em, spec.view, motion)
        return False
    if axis is not None:
        emit_axis_view(em, motion, quantity, subspace, axis, seen)
    return False


def emit_scalar_views(
    em: Emission, motion: GuardedMotion, constraints: list[ConstraintSpecification], world_quantities: dict
) -> None:
    """The scalar and map:View of each subspace a constraint views, once per motion."""
    seen = set()
    has_rotation = False
    for spec in constraints:
        quantity = resolve_constraint_quantity(em, spec, world_quantities)
        if quantity is not None and emit_constraint_view(em, motion, spec, quantity, seen):
            has_rotation = True
    for spec in constraints:
        quantity = resolve_constraint_quantity(em, spec, world_quantities)
        if quantity is None:
            continue
        subspace = spec.view_subspace
        axis = str(spec.view.axis) if spec.view.axis is not None else None
        if scalar_type(quantity, subspace, None) in (QuantityType.Angle, QuantityType.PlaneAngle):
            add_quantity(em, owned_uri(em, scalar_id(quantity, subspace, axis), motion), scalar_type(quantity, subspace, axis))
    if has_rotation:
        add_quantity(em, owned_uri(em, f"rotation-{motion.name}", motion), QuantityType.Angle)


def distance_relation(
    em: Emission, relations: dict, kind: str, a_uri: str, b_uri: str, relation_type: URIRef
) -> URIRef:
    """The relation two entities stand in, minted once per pair and shared by every motion measuring it."""
    key = (str(a_uri), str(b_uri))
    if key not in relations:
        name = "-".join([kind, model_local_path(em, a_uri), model_local_path(em, b_uri)])
        node = owned_uri(em, name, None)
        em.graph.add((node, RDF.type, relation_type))
        em.graph.add((node, GEOM_REL["between-entities"], URIRef(a_uri)))
        em.graph.add((node, GEOM_REL["between-entities"], URIRef(b_uri)))
        relations[key] = node
    return relations[key]


def emit_map_operations(
    em: Emission, motion, constraints: list[ConstraintSpecification], world_quantities: dict
) -> None:
    """The geometry operators computing each constraint's scalar from the poses and directions it reads."""
    rotation_pose = next(
        (
            spec.view.quantity.name
            for spec in constraints
            if resolve_constraint_quantity(em, spec, world_quantities) is not None
            and spec.view_subspace == "rotation"
            and spec.view.axis is None
        ),
        None,
    )
    if rotation_pose is not None:
        rotation_id = f"rotation-{motion.name}"
        op_node = owned_uri(em, f"compute-{rotation_id}", motion)
        em.graph.add((op_node, RDF.type, GEOM_OP_EXT.PoseToAngularDistance))
        em.graph.add((op_node, GEOM_OP.pose, owned_uri(em, rotation_pose, motion)))
        em.graph.add((op_node, GEOM_OP_EXT["angular-distance"], owned_uri(em, rotation_id, motion)))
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
        op_node = owned_uri(em, f"compute-{angle_id}", motion)
        em.graph.add((op_node, RDF.type, GEOM_OP.PoseToAngleAroundAxis))
        em.graph.add((op_node, GEOM_OP.pose, owned_uri(em, quantity.name, motion)))
        em.graph.add((op_node, GEOM_OP.angle, owned_uri(em, angle_id, motion)))
        em.graph.add((op_node, GEOM_OP.axis, GEOM_OP[axis]))
    for forms, emit_operation in MAP_OPERATION_PASSES:
        for spec in constraints:
            if spec.view_form in forms:
                emit_operation(em, motion, spec, world_quantities)


def emit_distance_between_op(em: Emission, motion, spec: ConstraintSpecification, world_quantities: dict) -> None:
    """The distance between two poses' origins, and which coordinate of each pose it reads."""
    if spec.view.axis is not None:
        return
    plan = distance_plan(em, spec, world_quantities)
    if spec.view_subspace != "distance":
        return
    distance_id = scalar_id(plan.target, "distance", None)
    if distance_id in em.emitted_distance_ops:
        return
    em.emitted_distance_ops.add(distance_id)
    distance_node = owned_uri(em, distance_id, motion)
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
    policy = owned_uri(em, "coord-policy/distance-operand", None)
    for role, operand in (("start", plan.start), ("end", plan.end)):
        operand_pose = URIRef(operand.uri)
        pose_relation = em.component_relations.get((operand_pose, "pose"))
        if pose_relation is None:
            continue
        record_coord_selection(
            em,
            URIRef(f"{distance_node}-{role}-selection"),
            pose_relation,
            PoseModel(pose_relation, em.graph).coordinate_ids,
            operand_pose,
            policy,
            "distance operand: the coordinate the constraint names",
        )


def emit_angle_op(em: Emission, motion, spec: ConstraintSpecification, world_quantities: dict) -> None:
    """An angle between directions or planes: the rotated operand, the angle, and its gradient or error."""
    form = spec.view_form
    plan = angle_plan(em, spec, world_quantities)
    angle_id = alignment_id(plan.target, spec)
    if angle_id in em.emitted_angle_ops:
        return
    em.emitted_angle_ops.add(angle_id)
    reference_frame = owned_uri(em, stated_pose_frames(plan.target)[1], motion)
    reference = URIRef(plan.reference.uri)
    rotated_node = owned_uri(em, f"{angle_id}-rotated", motion)
    emit_direction_coordinate(em, rotated_node, reference_frame)
    rotate_op = owned_uri(em, f"compute-{angle_id}-rotated", motion)
    em.graph.add((rotate_op, RDF.type, GEOM_OP.RotateDirectionDistalToProximalWithPose))
    em.graph.add((rotate_op, GEOM_OP.pose, URIRef(plan.target.uri)))
    em.graph.add((rotate_op, GEOM_OP["from"], URIRef(plan.moving.uri)))
    em.graph.add((rotate_op, GEOM_OP.to, rotated_node))
    theta_node = owned_uri(em, angle_id, motion)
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
    angle_op = owned_uri(em, f"compute-{angle_id}", motion)
    em.graph.add((angle_op, GEOM_OP.angle, theta_node))
    if form == ViewForm.IncidentAngle:
        gradient_node = owned_uri(em, f"{angle_id}-gradient", motion)
        emit_direction_coordinate(em, gradient_node, reference_frame)
        em.graph.add((angle_op, RDF.type, GEOM_OP_EXT.DirectionPlaneToAngularDistance))
        em.graph.add((angle_op, GEOM_OP.in1, rotated_node))
        em.graph.add((angle_op, GEOM_OP.in2, reference))
        em.graph.add((angle_op, GEOM_OP_EXT.gradient, gradient_node))
        return
    em.graph.add((angle_op, RDF.type, GEOM_OP.PlanarAngleFromDirections))
    em.graph.add((angle_op, GEOM_OP["from-directions"], rotated_node))
    em.graph.add((angle_op, GEOM_OP["from-directions"], reference))
    if form == ViewForm.Alignment and spec.alignment_is_pointwise:
        vector_node = owned_uri(em, f"{angle_id}-error", motion)
        add_quantity(em, vector_node, QuantityType.FreeVector)
        em.graph.add((vector_node, RDF.type, GEOM_COORD.VectorXYZ))
        em.graph.set((vector_node, QUDT_SCHEMA.unit, QUDT_UNIT.RAD))
        em.graph.add((vector_node, GEOM_COORD["as-seen-by"], reference_frame))
        vector_op = owned_uri(em, f"compute-{angle_id}-error", motion)
        em.graph.add((vector_op, RDF.type, GEOM_OP_EXT.RotationVectorFromDirections))
        em.graph.add((vector_op, GEOM_OP.in1, rotated_node))
        em.graph.add((vector_op, GEOM_OP.in2, reference))
        em.graph.add((vector_op, GEOM_OP.out, vector_node))
        return
    gradient_node = owned_uri(em, f"{angle_id}-gradient", motion)
    emit_direction_coordinate(em, gradient_node, reference_frame)
    gradient_op = owned_uri(em, f"compute-{angle_id}-gradient", motion)
    em.graph.add((gradient_op, RDF.type, GEOM_OP_EXT.AngleGradientFromDirections))
    em.graph.add((gradient_op, GEOM_OP.in1, rotated_node))
    em.graph.add((gradient_op, GEOM_OP.in2, reference))
    em.graph.add((gradient_op, GEOM_OP_EXT.gradient, gradient_node))


def emit_geometric_distance_op(em: Emission, motion, spec: ConstraintSpecification, world_quantities: dict) -> None:
    """A distance from or projection on a line or plane, with its gradient and a body line's moment."""
    plan = geometric_distance_plan(em, spec, world_quantities)
    distance_id = scalar_id(plan.target, spec.view_subspace, None)
    if distance_id in em.emitted_geometric_distance_ops:
        return
    em.emitted_geometric_distance_ops.add(distance_id)
    is_body_line = plan.op_type == "PointBodyLineToLinearDistance"
    distance_node = owned_uri(em, distance_id, motion)
    add_quantity(em, distance_node, QuantityType.Distance)
    relation_name = GEOMETRIC_DISTANCE_RELATION[plan.op_type]
    relation_type = NS_MM_GEOM_REL[relation_name] if is_body_line else GEOM_REL_EXT[relation_name]
    relation = distance_relation(
        em, em.linear_distance_relations, "linear-distance", plan.relation_a, plan.relation_b, relation_type
    )
    em.graph.add((distance_node, GEOM_COORD.of, relation))
    gradient_frame = owned_uri(em, plan.gradient_frame, motion)
    gradient_id = f"{distance_id}-gradient"
    gradient_node = owned_uri(em, gradient_id, motion)
    emit_direction_coordinate(em, gradient_node, gradient_frame)
    op_node = owned_uri(em, f"compute-{distance_id}", motion)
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
        moment_node = owned_uri(em, f"{gradient_id}-moment", motion)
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
        projection_node = declared_uri(f"projection-{path.name}", path)
        moved_pose = operand.moved
        path_node = path_geometry_node(path)
        as_seen_by = owned_uri(em, seen_by_frame(moved_pose), moved_pose)
        parameter_node = declared_uri(f"{path.name}-s", path)
        em.graph.add((parameter_node, RDF.type, QUDT_SCHEMA.Quantity))
        emit_quantity_kind(em, parameter_node, NS_MM_QUDT_QTY["Dimensionless"])
        em.graph.add((parameter_node, QUDT_SCHEMA.unit, QUDT_UNIT.UNITLESS))
        speed_node = declared_uri(f"{path.name}-along-speed", path)
        add_quantity(em, speed_node, QuantityType.LinearVelocity)
        em.followed_paths[path] = (parameter_node, speed_node)
        em.graph.add((projection_node, RDF.type, GEOM_OP_EXT.PathProjection))
        em.graph.add((projection_node, GEOM_OP_EXT.path, path_node))
        em.graph.add((projection_node, GEOM_OP.pose, URIRef(moved_pose.uri)))
        em.graph.add((projection_node, GEOM_OP_EXT["path-parameter"], parameter_node))
        frame_node = declared_uri(f"frame-{path.name}", path)
        em.graph.add((frame_node, RDF.type, GEOM_OP_EXT.PathTangentFrame))
        em.graph.add((frame_node, GEOM_OP_EXT.path, path_node))
        em.graph.add((frame_node, GEOM_OP_EXT["path-parameter"], parameter_node))
        directions = {term: declared_uri(f"{path.name}-{term}", path) for term in ("tangent", "normal-a", "normal-b")}
        for term, direction_node in directions.items():
            em.graph.add((direction_node, RDF.type, QUDT_SCHEMA.Quantity))
            emit_direction_coordinate(em, direction_node, as_seen_by)
            em.graph.add((frame_node, GEOM_OP_EXT[term], direction_node))
        of_frame, wrt_frame, _ = stated_pose_frames(moved_pose)
        twist = next(
            quantity
            for quantity in world_quantities.values()
            if quantity.type == WorldQuantityType.VelocityTwist
            and geo_prop(quantity.props, "of") == of_frame
            and geo_prop(quantity.props, "wrt") == wrt_frame
        )
        along_node = declared_uri(f"along-{path.name}", path)
        em.graph.add((along_node, RDF.type, GEOM_OP_EXT.TwistToLinearVelocityAlong))
        em.graph.add((along_node, GEOM_OP["in"], URIRef(twist.uri)))
        em.graph.add((along_node, GEOM_OP.direction, directions["tangent"]))
        em.graph.add((along_node, GEOM_OP_EXT["along-speed"], speed_node))
        evaluator_node = declared_uri(f"evaluator-{path.name}", path)
        em.graph.add((evaluator_node, RDF.type, GEOM_OP_EXT.PathEvaluator))
        em.graph.add((evaluator_node, RDF.type, CSTR_HDL_EXT.SetpointGenerator))
        em.graph.add((evaluator_node, GEOM_OP_EXT.path, path_node))
        em.graph.add((evaluator_node, GEOM_OP_EXT["path-parameter"], parameter_node))
        em.graph.add((evaluator_node, GEOM_OP.out, em.path_references[path]))
