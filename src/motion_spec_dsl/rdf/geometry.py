# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
# Author: Vamsi Kalagaturu
"""Geometric relations, coordinates and the map views that name their components."""

from __future__ import annotations

import math
from typing import Any

from rdf_utils.models.vocab import (
    URI_GEOM_PRED_AXES_SEQ,
    URI_GEOM_PRED_OF,
    URI_GEOM_PRED_OF_ORIENT,
    URI_GEOM_PRED_OF_POSITION,
    URI_GEOM_PRED_SEEN_BY,
    URI_GEOM_PRED_WRT,
    URI_GEOM_TYPE_ANGLES_ABG,
    URI_GEOM_TYPE_DIRECTION_COSINE_XYZ,
    URI_GEOM_TYPE_EULER_ANGLES,
    URI_GEOM_TYPE_EXTRINSIC,
    URI_GEOM_TYPE_INTRINSIC,
    URI_GEOM_TYPE_ORIENT_REF,
    URI_GEOM_TYPE_POSITION_REF,
    URI_GEOM_TYPE_QUATERNION,
    URI_GEOM_TYPE_VECTOR_XYZ,
    URI_QUDT_QK_LENGTH,
)
from rdf_utils.namespace import NS_MM_GEOM_REL, NS_MM_QUDT_QTY
from rdf_utils.namespace import NS_MM_QUDT_UNIT as QUDT_UNIT
from rdflib.namespace import PROV, RDF, RDFS, XSD
from rdflib.term import BNode, Literal, Node, URIRef
from textx import get_location
from textx.exceptions import TextXSemanticError

from motion_spec_dsl.classes.constraints import SUBSPACE_ALIAS
from motion_spec_dsl.classes.context import (
    NORM_SCALAR_TYPES,
    ContextQuantity,
    DistanceBetweenView,
    QuantityType,
    View,
    WorldQuantity,
    WorldQuantityType,
    geo_prop,
    pose_frame_names,
    quantity_axis_frame,
    scalar_type,
)
from motion_spec_dsl.classes.coordinates import const_value
from motion_spec_dsl.classes.units import DSL_UNITS
from motion_spec_dsl.rdf.common import norm_id, scalar_id
from motion_spec_dsl.rdf.emission import (
    CoordSelection,
    Emission,
    add_quantity,
    emit_scalar_quantity,
)
from motion_spec_dsl.rdf.model import GEOM_DOMAIN_SPLIT, WORLD_SPECS
from motion_spec_dsl.vocab import (
    ALGO_EXT,
    GEOM_COORD,
    GEOM_ENT,
    GEOM_OP,
    GEOM_OP_EXT,
    MAP,
    MAP_EXT,
    QUDT_QKIND,
    QUDT_SCHEMA,
    RBDYN_COORD,
    RBDYN_ENT,
)

WHOLE_VIEW_TYPES = {
    WorldQuantityType.Pose,
    WorldQuantityType.VelocityTwist,
    WorldQuantityType.Wrench,
    WorldQuantityType.JointPosition,
    WorldQuantityType.JointVelocity,
    WorldQuantityType.JointForce,
}
POSE_PART_OF_SUBSPACE = {
    "distance": "position",
    "position": "position",
    "orientation": "orientation",
    "rotation": "orientation",
}


def emit_geom_relation(
    em: Emission,
    coord_node: URIRef,
    domain: str,
    of_node: URIRef | None,
    wrt_node: URIRef | None,
    as_seen_by: URIRef | None = None,
    qkinds: tuple[URIRef, ...] = (),
) -> URIRef:
    """Split a geometric quantity into comp-rob2b's relation and coordinate.

    The relation is a fact about a frame pair, so every coordinate over one (domain, of, wrt)
    shares it; one missing `of` or `wrt` keeps a relation of its own.
    """
    ref_type, coord_type, of_pred, rel_type = GEOM_DOMAIN_SPLIT[domain]
    rel_node = (
        URIRef(f"{of_node}-{wrt_node}-{domain}-rel")
        if of_node is not None and wrt_node is not None
        else URIRef(f"{coord_node}-{domain}-rel")
    )
    em.graph.add((rel_node, RDF.type, rel_type))
    em.graph.add((rel_node, RDF.type, QUDT_SCHEMA.Quantity))
    if of_node is not None:
        em.graph.add((rel_node, URI_GEOM_PRED_OF, of_node))
    if wrt_node is not None:
        em.graph.add((rel_node, URI_GEOM_PRED_WRT, wrt_node))
    for qkind in qkinds:
        em.graph.add((rel_node, QUDT_SCHEMA.hasQuantityKind, qkind))
    em.graph.add((coord_node, RDF.type, ref_type))
    em.graph.add((coord_node, RDF.type, coord_type))
    em.graph.add((coord_node, of_pred, rel_node))
    em.relation_coordinates.setdefault(rel_node, {})[coord_node] = None
    if as_seen_by is not None:
        em.graph.add((coord_node, URI_GEOM_PRED_SEEN_BY, as_seen_by))
    em.component_relations[(coord_node, domain)] = rel_node
    return rel_node


def emit_orientation_type(em: Emission, node: URIRef, orientation) -> None:
    """Type an orientation by the representation authored, with the angle kind and unit it implies.

    Euler angles are angles in their authored unit, quaternion and direction-cosine components
    dimensionless; no authored orientation means extrinsic xyz Euler, the KDL backend's RPY.
    """
    quat = orientation.quat if orientation is not None else None
    direction_cosine = orientation.direction_cosine if orientation is not None else None
    euler = orientation.euler if orientation is not None else None
    if quat is not None:
        em.graph.add((node, RDF.type, URI_GEOM_TYPE_QUATERNION))
    elif direction_cosine is not None:
        em.graph.add((node, RDF.type, URI_GEOM_TYPE_DIRECTION_COSINE_XYZ))
    else:
        em.graph.add((node, RDF.type, URI_GEOM_TYPE_EULER_ANGLES))
        if euler is not None and all(element.ref is None for element in euler.angles.values):
            em.graph.add((node, RDF.type, URI_GEOM_TYPE_ANGLES_ABG))
        extrinsic = euler.extrinsic if euler is not None else True
        em.graph.add((node, RDF.type, URI_GEOM_TYPE_EXTRINSIC if extrinsic else URI_GEOM_TYPE_INTRINSIC))
        em.graph.add((node, URI_GEOM_PRED_AXES_SEQ, Literal(euler.axes if euler else "xyz")))
    if quat is None and direction_cosine is None:
        em.graph.add((node, QUDT_SCHEMA.hasQuantityKind, QUDT_QKIND.PlaneAngle))
        em.graph.add((node, QUDT_SCHEMA.unit, DSL_UNITS[euler.unit if euler else "rad"].iri))


def emit_combined_pose_coordinate(em: Emission, node: URIRef, pose_relation: URIRef) -> None:
    """Complete a pose coordinate whose position and orientation share one node."""
    pose_of, pose_wrt, pose_seen_by = em.pose_frames[node]
    position_relation = emit_geom_relation(
        em,
        node,
        "position",
        em.scene_frames[str(pose_of)].origin_uri,
        em.scene_frames[str(pose_wrt)].origin_uri,
        pose_seen_by,
        (URI_QUDT_QK_LENGTH,),
    )
    orientation_relation = emit_geom_relation(
        em, node, "orientation", pose_of, pose_wrt, pose_seen_by, (QUDT_QKIND.PlaneAngle,)
    )
    em.graph.add((node, RDF.type, URI_GEOM_TYPE_VECTOR_XYZ))
    em.graph.add((pose_relation, RDF.type, URI_GEOM_TYPE_POSITION_REF))
    em.graph.add((pose_relation, RDF.type, URI_GEOM_TYPE_ORIENT_REF))
    em.graph.add((pose_relation, URI_GEOM_PRED_OF_POSITION, position_relation))
    em.graph.add((pose_relation, URI_GEOM_PRED_OF_ORIENT, orientation_relation))


def emit_pose_frames(em: Emission, node: URIRef, frames: tuple[str, str, str], owner) -> URIRef:
    """Attach a pose's (of, wrt, as-seen-by) FRAMES, named in OWNER's namespace; returns its relation."""
    of_node, wrt_node, seen_by_node = (URIRef(name) for name in frames)
    relation = emit_geom_relation(
        em, node, "pose", of_node, wrt_node, seen_by_node, (QUDT_QKIND.PlaneAngle, URI_QUDT_QK_LENGTH)
    )
    em.pose_frames[node] = (of_node, wrt_node, seen_by_node)
    return relation


def emit_snapshot_geometry_metadata(em: Emission, node: URIRef, quantity: ContextQuantity) -> None:
    """Give a snapshot-with-offset result the frames of the quantity it is stated as.

    The offset's output carries no frames of its own; a derived goal authored `of` the gripper is
    a goal for the gripper, and a path joins only endpoints that are poses of one body.
    """
    frames = pose_frame_names(quantity)
    if quantity.type == QuantityType.Pose:
        em.graph.add((node, QUDT_SCHEMA.unit, QUDT_UNIT.M))
        em.graph.add((node, QUDT_SCHEMA.unit, QUDT_UNIT.RAD))
        if frames is not None:
            emit_combined_pose_coordinate(em, node, emit_pose_frames(em, node, frames, quantity))
        return
    if frames is None:
        return
    of_frame, wrt_frame, as_seen_by = frames
    em.graph.add((node, RDF.type, URI_GEOM_TYPE_VECTOR_XYZ))
    # a position relates the frames' origin points, as every other position does
    emit_geom_relation(
        em,
        node,
        "position",
        em.scene_frames[str(of_frame)].origin_uri,
        em.scene_frames[str(wrt_frame)].origin_uri,
        URIRef(as_seen_by),
        (URI_QUDT_QK_LENGTH,),
    )


def emit_direction_coordinate(
    em: Emission, node: URIRef, as_seen_by: Node, vector: tuple[float, float, float] | None = None
) -> None:
    """A unit direction coordinate, dimensionless, optionally with its components.

    A quantity too, so arithmetic over directions -- an expression's gradient -- takes it as one.
    """
    em.graph.add((node, RDF.type, QUDT_SCHEMA.Quantity))
    em.graph.add((node, RDF.type, NS_MM_GEOM_REL["Direction"]))
    em.graph.add((node, RDF.type, GEOM_COORD.DirectionCoordinate))
    em.graph.add((node, RDF.type, GEOM_COORD.VectorXYZ))
    em.graph.add((node, QUDT_SCHEMA.hasQuantityKind, NS_MM_QUDT_QTY["Dimensionless"]))
    em.graph.add((node, QUDT_SCHEMA.unit, QUDT_UNIT.UNITLESS))
    em.graph.add((node, GEOM_COORD["as-seen-by"], as_seen_by))
    if vector is not None:
        for predicate, component in zip((GEOM_COORD.x, GEOM_COORD.y, GEOM_COORD.z), vector):
            em.graph.add((node, predicate, Literal(float(component), datatype=XSD.double)))


def emit_zero_position_coordinate(
    em: Emission, node: URIRef, point_node: URIRef, as_seen_by: URIRef
) -> None:
    """A zero position at POINT_NODE: where a commanded force acts."""
    em.graph.add((point_node, RDF.type, GEOM_ENT.Point))
    em.graph.add((node, RDF.type, GEOM_COORD.VectorXYZ))
    em.graph.add((node, QUDT_SCHEMA.unit, QUDT_UNIT.M))
    emit_geom_relation(em, node, "position", point_node, point_node, as_seen_by, (URI_QUDT_QK_LENGTH,))
    for predicate in (GEOM_COORD.x, GEOM_COORD.y, GEOM_COORD.z):
        em.graph.add((node, predicate, Literal(0.0, datatype=XSD.double)))


WRENCH_UNITS = (QUDT_UNIT["N-M"], QUDT_UNIT.N)


def emit_wrench_coordinate(
    em: Emission,
    node: URIRef,
    reference_point: URIRef,
    as_seen_by: URIRef,
    acts_on: URIRef | None = None,
    units: tuple[URIRef, URIRef] = WRENCH_UNITS,
) -> URIRef:
    """A wrench relation and its coordinate, in UNITS (torque, force): a literal wrench's own."""
    relation = URIRef(f"{node}-wrench-rel")
    em.graph.add((relation, RDF.type, QUDT_SCHEMA.Quantity))
    em.graph.add((relation, RDF.type, RBDYN_ENT.Wrench))
    em.graph.add((relation, QUDT_SCHEMA.hasQuantityKind, QUDT_QKIND.Torque))
    em.graph.add((relation, QUDT_SCHEMA.hasQuantityKind, QUDT_QKIND.Force))
    em.graph.add((relation, RBDYN_ENT["reference-point"], reference_point))
    if acts_on is not None:
        em.graph.add((relation, RBDYN_ENT["acts-on"], acts_on))
    em.graph.add((node, RDF.type, QUDT_SCHEMA.Quantity))
    em.graph.add((node, RDF.type, RBDYN_COORD.WrenchReference))
    em.graph.add((node, RDF.type, RBDYN_COORD.WrenchCoordinate))
    em.graph.add((node, RDF.type, GEOM_COORD.VectorXYZ))
    for unit in units:
        em.graph.add((node, QUDT_SCHEMA.unit, unit))
    em.graph.add((node, RBDYN_COORD["of-wrench"], relation))
    em.graph.add((node, RBDYN_COORD["as-seen-by"], as_seen_by))
    return relation


def emit_coord_selections(em: Emission) -> None:
    """Every recorded coordinate choice as PROV, once all coordinates are emitted: the activity
    used the relation and every coordinate over it; the chosen one is its qualified usage, a
    selection generates nothing, and the node it chose for was influenced by it."""
    graph = em.graph
    for selected_for, activity, relation, chosen, policy, policy_label in em.coord_selections:
        graph.add((selected_for, PROV.wasInfluencedBy, activity))
        graph.add((activity, RDF.type, PROV.Activity))
        graph.add((relation, RDF.type, PROV.Entity))
        graph.add((activity, PROV.used, relation))
        for candidate in em.relation_coordinates[relation]:
            graph.add((candidate, RDF.type, PROV.Entity))
            graph.add((activity, PROV.used, candidate))
        graph.add((activity, PROV.wasAssociatedWith, policy))
        graph.add((policy, RDF.type, PROV.SoftwareAgent))
        graph.add((policy, RDF.type, PROV.Agent))
        graph.add((policy, RDFS.label, Literal(policy_label)))
        usage = BNode()
        graph.add((activity, PROV.qualifiedUsage, usage))
        graph.add((usage, RDF.type, PROV.Usage))
        graph.add((usage, PROV.entity, chosen))


def record_pose_component(em: Emission, pose_node: URIRef, component: str, coordinate: URIRef) -> None:
    """Record which position or orientation coordinate a pose is built from.

    The pooled relation is shared by every pose over the same frames; the DSL knows which
    coordinate is this pose's, so it records it rather than leaving it to be guessed by name.
    """
    em.coord_selections[
        CoordSelection(
            pose_node,
            URIRef(f"{pose_node}-{component}-selection"),
            em.component_relations[(coordinate, component)],
            coordinate,
            URIRef(f"{pose_node}-{component}-selection-policy"),
            "authored pose component",
        )
    ] = None


def emit_angle_normalization(em: Emission, owner_node: URIRef, angle_range, owner, name: str) -> None:
    """The interval an angle is moved onto by whole turns: not a clamp to its nearest edge."""
    node = owner.derived_uri(name)
    em.graph.add((node, RDF.type, ALGO_EXT.AngularNormalization))
    scale = math.pi / 180.0 if angle_range.unit == "deg" else 1.0
    for edge, bound_expr in (("lower", angle_range.lower), ("upper", angle_range.upper)):
        bound = emit_scalar_quantity(
            em, owner.derived_uri(f"{name}-{edge}"), const_value(bound_expr.value) * scale, QUDT_QKIND.Angle, QUDT_UNIT.RAD
        )
        em.graph.add((node, ALGO_EXT[f"{edge}-bound"], bound))
    em.graph.add((owner_node, ALGO_EXT.normalization, node))


def map_view(
    em: Emission,
    view_uri: URIRef,
    view_type: URIRef | None,
    superobject: URIRef,
    subobject: URIRef,
    subspace: URIRef | None,
    axis: str | None = None,
) -> None:
    """The map:View exposing SUPEROBJECT's SUBSPACE (and AXIS) as SUBOBJECT."""
    em.graph.add((view_uri, RDF.type, MAP.View))
    # remembered, so no emitter queries the graph for it
    em.emitted_views.add(view_uri)
    if view_type is not None:
        em.graph.add((view_uri, RDF.type, view_type))
    em.graph.add((view_uri, MAP.superobject, superobject))
    em.graph.add((view_uri, MAP.subobject, subobject))
    if subspace is not None:
        em.graph.add((view_uri, MAP.subspace, subspace))
    if axis is not None:
        em.graph.add((view_uri, MAP.axis, MAP[axis]))


def register_pose_part_view(
    em: Emission, scalar_uri: URIRef, quantity: WorldQuantity, part: str, owner
) -> URIRef:
    """Expose a pose's whole position or orientation through its coordinate view, and return that view."""
    pose_node = URIRef(quantity.uri)
    if scalar_uri not in em.emitted_pose_parts:
        em.emitted_pose_parts.add(scalar_uri)
        view_uri = quantity.derived_uri(f"view-{scalar_id(quantity, part, None)}")
        if view_uri not in em.emitted_views:
            map_view(
                em,
                view_uri,
                MAP_EXT.PoseCoordinateView,
                pose_node,
                em.component_relations[(pose_node, part)],
                MAP_EXT[part],
            )
        em.component_views.setdefault((pose_node, part), view_uri)
    # the view a constraint operand names, never the pooled relation
    return em.component_views[(pose_node, part)]


def register_world_component_view(
    em: Emission,
    scalar_uri: URIRef,
    quantity: WorldQuantity,
    mapped_subspace: str,
    axis: str | None,
    owner,
) -> None:
    """One subspace of a twist or wrench: one axis, or the whole 3-vector."""
    world_view = WORLD_SPECS[quantity.type].views.get(mapped_subspace)
    if world_view is None:
        raise TextXSemanticError(
            f"'{quantity.name}' is a {quantity.type}, which has no '{mapped_subspace}' to view",
            **get_location(quantity),
        )
    add_quantity(em, scalar_uri, scalar_type(quantity, mapped_subspace, axis))
    view_uri = quantity.derived_uri(f"view-{scalar_id(quantity, mapped_subspace, axis)}")
    if view_uri not in em.emitted_views:
        map_view(em, view_uri, world_view.view_type, URIRef(quantity.uri), scalar_uri, MAP[world_view.subspace], axis)


def norm_view_node(em: Emission, view: View, owner) -> URIRef:
    """A norm view's scalar and the op computing it.

    The norm of a pose's position, taken across no direction, is the distance of the pose's `of`
    from its `wrt`: a `PoseToLinearDistance` writes it, and a `PoseToDirection` writes the unit
    direction it grows along, seen by the `wrt`; a controller of the distance pushes along that
    direction. Any other norm is a `VectorNorm` over the 3-vector, across a direction when named.
    """
    quantity = view.quantity
    vector = quantity.resolved if isinstance(quantity, WorldQuantity) else quantity
    if not isinstance(vector, WorldQuantity) or view.subspace is None or view.axis is not None:
        raise TextXSemanticError(f"norm of '{vector.name}' is no 3-vector view", **get_location(view))
    selected_subspace = str(view.subspace)
    mapped_subspace = selected_subspace if quantity.type == WorldQuantityType.Pose and selected_subspace == "position" else SUBSPACE_ALIAS.get(selected_subspace, selected_subspace)
    if quantity.type == WorldQuantityType.Pose and view.norm.across is None:
        norm_scalar_id = norm_id(quantity, mapped_subspace, None)
        norm_uri = quantity.derived_uri(norm_scalar_id)
        add_quantity(em, norm_uri, NORM_SCALAR_TYPES[scalar_type(quantity, mapped_subspace, None)])
        distance_op = quantity.derived_uri(f"compute-{norm_scalar_id}")
        if distance_op not in em.emitted_norm_ops:
            em.emitted_norm_ops.add(distance_op)
            pose_node = URIRef(quantity.uri)
            em.graph.add((distance_op, RDF.type, GEOM_OP.PoseToLinearDistance))
            em.graph.add((distance_op, GEOM_OP.pose, pose_node))
            em.graph.add((distance_op, GEOM_OP.distance, norm_uri))
            direction_node = quantity.derived_uri(f"{norm_scalar_id}-direction")
            emit_direction_coordinate(em, direction_node, URIRef(geo_prop(quantity.props, "wrt")))
            direction_op = quantity.derived_uri(f"compute-{norm_scalar_id}-direction")
            em.graph.add((direction_op, RDF.type, GEOM_OP.PoseToDirection))
            em.graph.add((direction_op, GEOM_OP.pose, pose_node))
            em.graph.add((direction_op, GEOM_OP.direction, direction_node))
            em.norm_directions[norm_uri] = direction_node
        return norm_uri
    vector_uri = quantity.derived_uri(scalar_id(quantity, mapped_subspace, None))
    if quantity.type == WorldQuantityType.Pose:
        in_node = register_pose_part_view(em, vector_uri, quantity, "position", owner)
    else:
        register_world_component_view(em, vector_uri, quantity, mapped_subspace, None, owner)
        in_node = vector_uri
    across = view.norm.across.quantity if view.norm.across is not None else None
    if isinstance(across, ContextQuantity):
        across = across.resolved
    if view.norm.across is not None:
        if not isinstance(across, ContextQuantity) or across.type != QuantityType.Direction:
            raise TextXSemanticError(
                f"norm of '{vector.name}.{selected_subspace}' is taken across no direction", **get_location(view)
            )
        vector_frame = quantity_axis_frame(vector)
        direction_frame = geo_prop(across.props, "as-seen-by")
        if vector_frame != direction_frame:
            raise TextXSemanticError(
                f"norm of '{vector.name}.{selected_subspace}' across '{across.name}' -- the direction is "
                f"seen by '{direction_frame}', the vector by '{vector_frame}'",
                **get_location(view),
            )
    norm_scalar_id = norm_id(quantity, mapped_subspace, across.name if across is not None else None)
    norm_uri = quantity.derived_uri(norm_scalar_id)
    add_quantity(em, norm_uri, NORM_SCALAR_TYPES[scalar_type(quantity, mapped_subspace, None)])
    op_node = quantity.derived_uri(f"compute-{norm_scalar_id}")
    if op_node not in em.emitted_norm_ops:
        em.emitted_norm_ops.add(op_node)
        em.graph.add((op_node, RDF.type, GEOM_OP_EXT.VectorNorm))
        em.graph.add((op_node, GEOM_OP["in"], in_node))
        if across is not None:
            em.graph.add((op_node, GEOM_OP.direction, URIRef(across.uri)))
        em.graph.add((op_node, GEOM_OP_EXT.norm, norm_uri))
    return norm_uri


def view_node(em: Emission, view: Any, owner) -> URIRef:
    """The node a view, expression leaf or message field reads: the quantity, a component view, or a scalar."""
    if isinstance(view, View) and isinstance(view.binary, DistanceBetweenView):
        raise TextXSemanticError(
            f"'distance between {view.binary.left.name} and {view.binary.right.name}' is read "
            "outside a constraint, where nothing computes it -- constrain it, or snapshot the "
            "constraint's distance",
            **get_location(view),
        )
    if isinstance(view, View) and view.norm is not None:
        return norm_view_node(em, view, owner)
    quantity = view.quantity
    if not isinstance(quantity, WorldQuantity):
        if view.subspace is None and view.axis is None:
            return URIRef(quantity.uri)
        # expressions reads geometry, so its context-view emitter is imported here
        from motion_spec_dsl.rdf.expressions import emit_context_ref_view_node

        return emit_context_ref_view_node(
            em,
            quantity.resolved,
            str(view.subspace) if view.subspace is not None else None,
            str(view.axis) if view.axis is not None else None,
        )
    if view.subspace is None and view.axis is not None:
        raise TextXSemanticError(
            f"'{quantity.name}' names no subspace before '.{view.axis}' -- as in "
            f"'.linvel.{view.axis}'; a bare axis belongs on a 3-vector context quantity",
            **get_location(view),
        )
    if view.subspace is None and quantity.type in WHOLE_VIEW_TYPES:
        return URIRef(quantity.uri)
    subspace = str(view.subspace)
    axis = str(view.axis) if view.axis is not None else None
    is_pose = quantity.type == WorldQuantityType.Pose
    if is_pose and subspace in {"position", "orientation"} and axis is None:
        mapped_subspace = subspace
    else:
        mapped_subspace = SUBSPACE_ALIAS.get(subspace, subspace)
    scalar_uri = quantity.derived_uri(scalar_id(quantity, mapped_subspace, axis))
    if is_pose and mapped_subspace in {"distance", "rotation"} and axis is not None:
        view_uri = quantity.derived_uri(f"view-{scalar_id(quantity, mapped_subspace, axis)}")
        pose_view = WORLD_SPECS[WorldQuantityType.Pose].views.get(mapped_subspace)
        if view_uri not in em.emitted_views and pose_view is not None:
            add_quantity(em, scalar_uri, scalar_type(quantity, mapped_subspace, axis))
            map_subspace = MAP_EXT.orientation if pose_view.subspace == "rotation" else MAP_EXT.position
            map_view(em, view_uri, None, URIRef(quantity.uri), scalar_uri, map_subspace, axis)
    elif is_pose and axis is None and mapped_subspace in POSE_PART_OF_SUBSPACE:
        return register_pose_part_view(em, scalar_uri, quantity, POSE_PART_OF_SUBSPACE[mapped_subspace], owner)
    elif axis is not None or (quantity.type == WorldQuantityType.Wrench and mapped_subspace in {"force", "torque"}):
        register_world_component_view(em, scalar_uri, quantity, mapped_subspace, axis, owner)
    return scalar_uri


def emit_profile_view_node(em: Emission, view: View, owner) -> URIRef:
    """A profile or admittance input's node, with the view of the one axis it selects."""
    node = view_node(em, view, owner)
    quantity = view.quantity
    if not isinstance(quantity, WorldQuantity) or view.axis is None:
        return node
    subspace = SUBSPACE_ALIAS.get(str(view.subspace), str(view.subspace))
    axis = str(view.axis)
    if subspace not in WORLD_SPECS[quantity.type].views:
        raise TextXSemanticError(
            f"'{quantity.name}' is a {quantity.type}, which has no '{subspace}' to view",
            **get_location(view),
        )
    # the constraint's own view of this axis already emitted it
    add_quantity(em, node, scalar_type(quantity, subspace, axis))
    return node
