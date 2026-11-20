# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
# Author: Vamsi Kalagaturu
"""World and context quantities: their kinds, units, frames, coordinates and values."""

from __future__ import annotations

from typing import Any

from rdf_utils.collection import add_literal_list_pred
from rdf_utils.models.vocab import (
    URI_GEOM_PRED_ALPHA,
    URI_GEOM_PRED_BETA,
    URI_GEOM_PRED_DIRECTION_COSINE_X,
    URI_GEOM_PRED_DIRECTION_COSINE_Y,
    URI_GEOM_PRED_DIRECTION_COSINE_Z,
    URI_GEOM_PRED_GAMMA,
    URI_GEOM_PRED_OF_ORIENT,
    URI_GEOM_PRED_OF_POSITION,
    URI_GEOM_PRED_ORIGIN,
    URI_GEOM_PRED_W,
    URI_GEOM_PRED_X,
    URI_GEOM_PRED_Y,
    URI_GEOM_PRED_Z,
    URI_GEOM_TYPE_ORIENT_REF,
    URI_GEOM_TYPE_POSE,
    URI_GEOM_TYPE_POSITION_REF,
    URI_GEOM_TYPE_VECTOR_XYZ,
    URI_QUDT_QK_LENGTH,
    URI_TIME_PRED_AFTER_EVT,
    URI_TIME_PRED_OF_CONSTRAINT,
    URI_TIME_TYPE_AFTER_EVT,
    URI_TIME_TYPE_TC,
)
from rdf_utils.namespace import NS_MM_QUDT_QTY
from rdf_utils.namespace import NS_MM_QUDT_UNIT as QUDT_UNIT
from rdflib.namespace import PROV, RDF, SDO, XSD
from rdflib.term import Literal, URIRef
from scene_dsl.classes.distrib import DistributionRef
from scene_dsl.rdf.distrib import add_sampled_quantity
from textx import get_location
from textx.exceptions import TextXSemanticError

from motion_spec_dsl.classes.context import (
    ConfigValue,
    ContextQuantity,
    ContextQuantityAlias,
    DerivedScalarValue,
    DirectionBetween,
    Measure,
    QOpNode,
    QuantityType,
    ReferenceGeneratorType,
    ReferenceValue,
    SampledValue,
    SnapshotValue,
    VectorXYZ,
    WorldQuantity,
    WorldQuantityType,
    geo_prop,
    geo_prop_events,
    geo_prop_value,
    op_tree,
    path_pose_endpoints,
    pose_frame_names,
    seen_by_frame,
    stated_pose_frames,
)
from motion_spec_dsl.classes.coordinates import (
    AccelerationTwistCoordinate,
    PoseCoordinate,
    VelocityTwistCoordinate,
    WrenchCoordinate,
)
from motion_spec_dsl.classes.dimensions import DimensionError, infer
from motion_spec_dsl.classes.motion_spec import ContextDeclReference
from motion_spec_dsl.classes.path import AdmittanceSpec, ProfileSpec
from motion_spec_dsl.classes.units import DSL_UNITS, QUDT_KIND_BY_QUANTITY_TYPE
from motion_spec_dsl.classes.views import existing_world_pose, pose_frame_source
from motion_spec_dsl.rdf.common import JOINT_TYPES
from motion_spec_dsl.rdf.emission import (
    Emission,
    add_quantity,
    declared_uri,
    emit_quantity_kind,
    emit_scalar_quantity,
    owned_uri,
)
from motion_spec_dsl.rdf.expressions import (
    emit_context_ref_node,
    emit_expression_gradient,
    emit_op_tree,
)
from motion_spec_dsl.rdf.geometry import (
    emit_angle_normalization,
    emit_combined_pose_coordinate,
    emit_direction_coordinate,
    emit_geom_relation,
    emit_orientation_type,
    emit_pose_frames,
    emit_snapshot_geometry_metadata,
    emit_wrench_coordinate,
    frame_origin,
    map_view,
    record_pose_component,
    view_node,
)
from motion_spec_dsl.rdf.model import CONTEXT_COMPOSITE_WORLD_TYPE, SCALAR_UNIT, WORLD_SPECS
from motion_spec_dsl.vocab import (
    AGN,
    CSTR,
    EST,
    GEOM_COORD,
    GEOM_ENT,
    GEOM_EXT,
    GEOM_OP,
    GEOM_OP_EXT,
    GEOM_PATH,
    GEOM_REL,
    KC_STAT,
    MAP,
    MAP_EXT,
    QUDT_QKIND,
    QUDT_SCHEMA,
    RBDYN_COORD,
    SOSA,
    TIME,
)

COORDINATE_PREDICATES = {
    "x": URI_GEOM_PRED_X,
    "y": URI_GEOM_PRED_Y,
    "z": URI_GEOM_PRED_Z,
    "w": URI_GEOM_PRED_W,
    "alpha": URI_GEOM_PRED_ALPHA,
    "beta": URI_GEOM_PRED_BETA,
    "gamma": URI_GEOM_PRED_GAMMA,
}
DIRECTION_COSINE_PREDICATES = (
    URI_GEOM_PRED_DIRECTION_COSINE_X,
    URI_GEOM_PRED_DIRECTION_COSINE_Y,
    URI_GEOM_PRED_DIRECTION_COSINE_Z,
)


def path_geometry_node(path: ContextQuantity) -> URIRef:
    """The node carrying a path's shape and that shape's inputs."""
    value = path.value
    if value.lerp is not None:
        shape = "lerp"
    elif value.circle is not None:
        shape = "circle"
    elif value.arc is not None:
        shape = "arc"
    elif value.helix is not None:
        shape = "helix"
    else:
        shape = "figure8"
    return declared_uri(f"{shape}-{path.name}", path)


def add_literal_list_once(em: Emission, node: URIRef, predicate: URIRef, values: tuple) -> None:
    """An RDF list mints fresh blank nodes, so a shared context emitted per motion lists it once."""
    if (node, predicate, None) not in em.graph:
        add_literal_list_pred(em.graph, node, predicate, values)


def emit_direction_cosines(em: Emission, node: URIRef, cosine) -> None:
    """A direction-cosine orientation's three axis columns, each a literal list."""
    for coords, predicate in zip((cosine.x_axis, cosine.y_axis, cosine.z_axis), DIRECTION_COSINE_PREDICATES):
        add_literal_list_once(em, node, predicate, tuple(float(e.value) for e in coords.values))


def emit_after_event_schedule(em: Emission, schedule_node: URIRef, node: URIRef, event: Any) -> None:
    """A temporal constraint scheduling NODE after EVENT."""
    em.graph.add((schedule_node, RDF.type, URI_TIME_TYPE_AFTER_EVT))
    em.graph.add((schedule_node, RDF.type, URI_TIME_TYPE_TC))
    em.graph.add((schedule_node, URI_TIME_PRED_OF_CONSTRAINT, node))
    em.graph.add((schedule_node, URI_TIME_PRED_AFTER_EVT, URIRef(event.uri)))


def emit_duration_measure(em: Emission, node: URIRef, value: Measure) -> None:
    """A time:Duration whose magnitude qudt carries, in the unit it was written in.

    time:unitType bottoms out at seconds, so `10 ms` would have to be rescaled to be said there.
    """
    em.graph.add((node, RDF.type, TIME.Duration))
    emit_scalar_quantity(em, node, value.value, NS_MM_QUDT_QTY["Time"], DSL_UNITS[value.unit].iri)


def emit_context_members(em: Emission, block_node: URIRef, block: Any) -> None:
    """A block's own declared quantities as members of it; references and aliases declare none."""
    em.graph.add((block_node, RDF.type, PROV.Collection))
    for ctx in block.context:
        if isinstance(ctx, ContextDeclReference):
            continue
        for item in ctx.declaration:
            if not isinstance(item, ContextQuantityAlias):
                em.graph.add((block_node, PROV.hadMember, URIRef(item.uri)))


def emit_world_quantities(em: Emission, world_qtys: dict[str, WorldQuantity]) -> None:
    """Each world quantity's typing, frames, and how it is observed."""
    for qty in world_qtys.values():
        spec = WORLD_SPECS.get(qty.type)
        if spec is None:
            continue
        node = URIRef(qty.uri)
        props = qty.props
        em.graph.add((node, RDF.type, SOSA.ObservableProperty))
        if qty.type == WorldQuantityType.Pose:
            em.graph.add((node, RDF.type, QUDT_SCHEMA.Quantity))
            em.graph.add((node, QUDT_SCHEMA.unit, QUDT_UNIT.M))
            em.graph.add((node, QUDT_SCHEMA.unit, QUDT_UNIT.RAD))
            emit_combined_pose_coordinate(em, node, emit_pose_frames(em, node, stated_pose_frames(qty), qty))
            continue
        if qty.type == WorldQuantityType.Wrench:
            ft_sensor = geo_prop_value(props, "ft-sensor")
            estimated = next(
                (pair for pair in props.pairs if pair.key == "estimated-from" and pair.agent is not None),
                None,
            ) if props is not None else None
            sensor_frame = str(ft_sensor.frame.uri) if ft_sensor is not None else None
            reference_name = geo_prop(props, "ref-point") or sensor_frame
            reference_point = (
                owned_uri(em, reference_name, qty)
                if reference_name
                else declared_uri(f"point-{qty.name}-origin", qty)
            )
            em.graph.add((reference_point, RDF.type, GEOM_ENT.Point))
            acts_on = geo_prop(props, "of")
            seen_by = geo_prop(props, "as-seen-by") or sensor_frame
            if seen_by is None:
                raise TextXSemanticError(
                    f"wrench '{qty.name}' states no 'as-seen-by' and no 'ft-sensor' -- its "
                    "coordinates need a frame",
                    **get_location(qty),
                )
            emit_wrench_coordinate(
                em,
                node,
                reference_point,
                owned_uri(em, seen_by, qty),
                owned_uri(em, acts_on, qty) if acts_on else None,
            )
            if ft_sensor is not None:
                observation = URIRef(f"{node}-observation")
                em.graph.add((observation, RDF.type, SOSA.Observation))
                em.graph.add((observation, SOSA.observedProperty, node))
                em.graph.add((observation, SOSA.madeBySensor, URIRef(str(ft_sensor.uri))))
            if estimated is not None:
                observer = URIRef(f"{node}-observer")
                em.graph.add((observer, RDF.type, EST.MomentumObserver))
                em.graph.add((observer, AGN["of-agent"], URIRef(str(estimated.agent.uri))))
                em.graph.add((node, EST["estimated-by"], observer))
                gain = emit_scalar_quantity(
                    em, URIRef(f"{observer}-gain"), estimated.observer.gain, QUDT_QKIND.Frequency, QUDT_UNIT.HZ
                )
                em.graph.add((observer, EST["estimation-gain"], gain))
                filter_constant = emit_scalar_quantity(
                    em,
                    URIRef(f"{observer}-filter"),
                    estimated.observer.filter,
                    QUDT_QKIND.Dimensionless,
                    QUDT_UNIT.UNITLESS,
                )
                em.graph.add((observer, EST["filter-constant"], filter_constant))
            for event in geo_prop_events(props, "re-tare-on"):
                emit_after_event_schedule(em, URIRef(f"{node}-retare-{event.name}-schedule"), node, event)
            continue
        for rdf_type in spec.rdf_types:
            em.graph.add((node, RDF.type, rdf_type))
        for qkind in spec.kinds:
            emit_quantity_kind(em, node, qkind)
        for unit in spec.units:
            em.graph.add((node, QUDT_SCHEMA.unit, unit))
        of_v = geo_prop(props, "of")
        wrt_v = geo_prop(props, "wrt")
        rp_v = geo_prop(props, "ref-point")
        asb_v = geo_prop(props, "as-seen-by")
        joint = geo_prop(props, "joint")
        if qty.type in JOINT_TYPES and joint:
            em.graph.add((node, KC_STAT["of-joint"], owned_uri(em, joint, qty)))
        normalization = geo_prop_value(props, "normalization")
        if qty.type == WorldQuantityType.JointPosition and normalization is not None:
            emit_angle_normalization(em, node, normalization, qty, f"norm-{qty.name}")
        if of_v:
            em.graph.add((node, GEOM_REL.of, owned_uri(em, of_v, qty)))
        if wrt_v:
            em.graph.add((node, GEOM_REL["with-respect-to"], owned_uri(em, wrt_v, qty)))
        if rp_v:
            em.graph.add((node, GEOM_REL["reference-point"], owned_uri(em, rp_v, qty)))
        elif qty.type == WorldQuantityType.VelocityTwist:
            point_node = declared_uri(f"point-{qty.name}-origin", qty)
            em.graph.add((point_node, RDF.type, GEOM_ENT.Point))
            em.graph.add((node, GEOM_REL["reference-point"], point_node))
        seen_by = asb_v or (wrt_v if qty.type == WorldQuantityType.VelocityTwist else None)
        if seen_by:
            em.graph.add((node, GEOM_COORD["as-seen-by"], owned_uri(em, seen_by, qty)))


def emit_context_composite_metadata(em: Emission, node: URIRef, quantity: ContextQuantity) -> None:
    """The typing, kinds, units and frames of a twist, wrench, pose or acceleration context value."""
    world_type = CONTEXT_COMPOSITE_WORLD_TYPE.get(quantity.type)
    if world_type is None and quantity.type != QuantityType.AccelerationTwist:
        return
    if quantity.type == QuantityType.Pose:
        em.graph.add((node, RDF.type, QUDT_SCHEMA.Quantity))
        em.graph.add((node, QUDT_SCHEMA.unit, QUDT_UNIT.M))
        em.graph.add((node, QUDT_SCHEMA.unit, QUDT_UNIT.RAD))
        emit_combined_pose_coordinate(em, node, emit_pose_frames(em, node, stated_pose_frames(quantity), quantity))
        return
    props, owner = quantity.props, quantity
    if props is None and isinstance(quantity.value, (SnapshotValue, ReferenceValue)):
        source = quantity.value.source.quantity
        if isinstance(source, WorldQuantity):
            props, owner = source.props, source
    if quantity.type == QuantityType.Wrench:
        reference_name = geo_prop(props, "ref-point")
        reference_point = (
            owned_uri(em, reference_name, owner)
            if reference_name
            else declared_uri(f"point-{quantity.name}-origin", quantity)
        )
        em.graph.add((reference_point, RDF.type, GEOM_ENT.Point))
        acts_on = geo_prop(props, "of")
        seen_by = geo_prop(props, "as-seen-by")
        if seen_by is None:
            raise TextXSemanticError(
                f"wrench '{quantity.name}' states no 'as-seen-by', itself or through its source -- "
                "its coordinates need a frame",
                **get_location(quantity),
            )
        emit_wrench_coordinate(
            em,
            node,
            reference_point,
            owned_uri(em, seen_by, owner),
            owned_uri(em, acts_on, owner) if acts_on else None,
        )
        return
    if world_type is not None:
        spec = WORLD_SPECS[world_type]
        for rdf_type in spec.rdf_types:
            em.graph.add((node, RDF.type, rdf_type))
        for qkind in spec.kinds:
            em.graph.add((node, QUDT_SCHEMA.hasQuantityKind, qkind))
        for unit in spec.units:
            em.graph.add((node, QUDT_SCHEMA.unit, unit))
    else:
        em.graph.add((node, RDF.type, GEOM_REL.AccelerationTwist))
        em.graph.add((node, RDF.type, GEOM_COORD.AccelerationTwistCoordinate))
        em.graph.add((node, RDF.type, GEOM_COORD.VectorXYZ))
        em.graph.add((node, QUDT_SCHEMA.hasQuantityKind, QUDT_QKIND.AngularAcceleration))
        em.graph.add((node, QUDT_SCHEMA.hasQuantityKind, QUDT_QKIND.LinearAcceleration))
        em.graph.add((node, QUDT_SCHEMA.unit, QUDT_UNIT["RAD-PER-SEC2"]))
        em.graph.add((node, QUDT_SCHEMA.unit, QUDT_UNIT["M-PER-SEC2"]))
    of_v = geo_prop(props, "of")
    wrt_v = geo_prop(props, "wrt")
    rp_v = geo_prop(props, "ref-point")
    asb_v = geo_prop(props, "as-seen-by") or wrt_v
    if of_v:
        em.graph.add((node, GEOM_REL.of, owned_uri(em, of_v, owner)))
    if wrt_v:
        em.graph.add((node, GEOM_REL["with-respect-to"], owned_uri(em, wrt_v, owner)))
    point_node = (
        owned_uri(em, rp_v, owner) if rp_v else declared_uri(f"point-{quantity.name}-origin", quantity)
    )
    em.graph.add((point_node, RDF.type, GEOM_ENT.Point))
    em.graph.add((node, GEOM_REL["reference-point"], point_node))
    if asb_v:
        em.graph.add((node, GEOM_COORD["as-seen-by"], owned_uri(em, asb_v, owner)))


def emit_coordinate_components(
    em: Emission,
    container_node: URIRef,
    superobject: URIRef,
    coords,
    labels: list[str],
    component_kind: Any,
    subspace: URIRef,
    unit: str | None,
    quantity: ContextQuantity,
    name_prefix: str,
) -> None:
    """Literal components on the coordinate, or, when any references a quantity, one view per axis.

    UNIT is the authored one, never rescaled; None means dimensionless, as a quaternion's.
    """
    if unit is not None and container_node != superobject:
        em.graph.set((container_node, QUDT_SCHEMA.unit, DSL_UNITS[unit].iri))
    elements = list(zip(labels, coords.values))
    if all(element.ref is None for _, element in elements):
        for label, element in elements:
            em.graph.add(
                (container_node, COORDINATE_PREDICATES[label], Literal(float(element.value), datatype=XSD.double))
            )
        return
    for label, element in elements:
        if element.ref is not None:
            subobject = emit_context_ref_node(em, element.ref, quantity, label)
        else:
            subobject = URIRef(f"{name_prefix}.{label}")
            if unit is None:
                em.graph.add((subobject, RDF.type, QUDT_SCHEMA.Quantity))
                emit_quantity_kind(em, subobject, QUDT_KIND_BY_QUANTITY_TYPE[component_kind])
            else:
                add_quantity(em, subobject, component_kind)
                em.graph.set((subobject, QUDT_SCHEMA.unit, DSL_UNITS[unit].iri))
            em.graph.add((subobject, QUDT_SCHEMA.value, Literal(float(element.value), datatype=XSD.double)))
        map_view(em, URIRef(f"{name_prefix}.{label}-view"), None, superobject, subobject, subspace, label)


def emit_pose_parts(
    em: Emission, node: URIRef, quantity: ContextQuantity, pose_relation: URIRef | None, orientation
) -> tuple[URIRef, URIRef]:
    """A stated pose's position and orientation coordinates, their relations, and their views."""
    position_node = URIRef(f"{quantity.uri}.position")
    orientation_node = URIRef(f"{quantity.uri}.orientation")
    em.pose_parts[(node, "position")] = position_node
    em.pose_parts[(node, "orientation")] = orientation_node
    em.graph.add((position_node, RDF.type, QUDT_SCHEMA.Quantity))
    em.graph.add((position_node, RDF.type, URI_GEOM_TYPE_VECTOR_XYZ))
    em.graph.add((position_node, QUDT_SCHEMA.unit, QUDT_UNIT.M))
    em.graph.add((orientation_node, RDF.type, QUDT_SCHEMA.Quantity))
    if orientation is None or orientation.relative is None:
        emit_orientation_type(em, orientation_node, orientation)
    pose_of, pose_wrt, pose_asb = em.frame_coords.get(node, (None, None, None))
    position_relation = emit_geom_relation(
        em,
        position_node,
        "position",
        frame_origin(em, pose_of) if pose_of is not None else None,
        frame_origin(em, pose_wrt) if pose_wrt is not None else None,
        pose_asb or pose_wrt,
        (URI_QUDT_QK_LENGTH,),
    )
    orientation_relation = emit_geom_relation(
        em, orientation_node, "orientation", pose_of, pose_wrt, pose_asb or pose_wrt
    )
    record_pose_component(em, node, "position", position_node)
    record_pose_component(em, node, "orientation", orientation_node)
    if pose_relation is not None:
        em.graph.add((pose_relation, RDF.type, URI_GEOM_TYPE_POSITION_REF))
        em.graph.add((pose_relation, RDF.type, URI_GEOM_TYPE_ORIENT_REF))
        em.graph.add((pose_relation, URI_GEOM_PRED_OF_POSITION, position_relation))
        em.graph.add((pose_relation, URI_GEOM_PRED_OF_ORIENT, orientation_relation))
    # relations pool by frame pair: each pose needs its own view
    position_view = URIRef(f"{node}-position-view")
    map_view(em, position_view, MAP_EXT.PoseCoordinateView, node, position_relation, MAP_EXT.position)
    em.component_views.setdefault((position_node, "position"), position_view)
    orientation_view = URIRef(f"{node}-orientation-view")
    map_view(em, orientation_view, MAP_EXT.PoseCoordinateView, node, orientation_relation, MAP_EXT.orientation)
    em.component_views.setdefault((orientation_node, "orientation"), orientation_view)
    return position_node, orientation_node


def emit_context_quantities(
    em: Emission, context_quantities: dict[str, ContextQuantity], constraints: list, world_qtys: dict
) -> None:
    """Every context quantity: its kind, unit, frames, and value or how it is computed."""
    for quantity in context_quantities.values():
        node = URIRef(quantity.uri)
        value = quantity.value
        if quantity.type == ReferenceGeneratorType.Path:
            if value.lerp is not None:
                path_type = GEOM_PATH.LinearPath
                inputs = [("start", GEOM_PATH.start, value.lerp.start), ("goal", GEOM_PATH.goal, value.lerp.goal)]
                start = value.lerp.start.quantity
                value_kind = QUDT_KIND_BY_QUANTITY_TYPE.get(start.type) if start is not None else None
            elif value.circle is not None:
                path_type, value_kind = GEOM_PATH.Circle, URI_GEOM_TYPE_POSE
                inputs = [
                    ("start", GEOM_PATH.start, value.circle.start),
                    ("center", GEOM_PATH.center, value.circle.center),
                    ("plane-normal", GEOM_PATH["plane-normal"], value.circle.plane_normal),
                ]
            elif value.arc is not None:
                path_type, value_kind = GEOM_PATH.Arc, URI_GEOM_TYPE_POSE
                inputs = [
                    ("start", GEOM_PATH.start, value.arc.start),
                    ("end", GEOM_PATH.end, value.arc.end),
                    ("amplitude", GEOM_PATH.amplitude, value.arc.amplitude),
                    ("plane-normal", GEOM_PATH["plane-normal"], value.arc.plane_normal),
                ]
            elif value.helix is not None:
                path_type, value_kind = GEOM_PATH.Helix, URI_GEOM_TYPE_POSE
                inputs = [
                    ("start", GEOM_PATH.start, value.helix.start),
                    ("center", GEOM_PATH.center, value.helix.center),
                    ("axis", GEOM_PATH.axis, value.helix.axis),
                    ("pitch", GEOM_PATH.pitch, value.helix.pitch),
                    ("revolutions", GEOM_PATH.revolutions, value.helix.revolutions),
                ]
            else:
                path_type, value_kind = GEOM_PATH.Figure8, URI_GEOM_TYPE_POSE
                inputs = [
                    ("anchor", GEOM_PATH.anchor, value.figure8.anchor),
                    ("radius", GEOM_PATH.radius, value.figure8.radius),
                    ("plane-normal", GEOM_PATH["plane-normal"], value.figure8.plane_normal),
                ]
            reference = URIRef(f"{quantity.uri}/reference")
            em.path_references[quantity] = reference
            em.graph.add((reference, RDF.type, QUDT_SCHEMA.Quantity))
            if value_kind is not None and value_kind != URI_GEOM_TYPE_POSE:
                em.graph.add((reference, QUDT_SCHEMA.hasQuantityKind, value_kind))
            elif value_kind == URI_GEOM_TYPE_POSE:
                em.graph.add((reference, QUDT_SCHEMA.unit, QUDT_UNIT.RAD))
                em.graph.add((reference, QUDT_SCHEMA.unit, QUDT_UNIT.M))
                frames, owner = pose_frame_names(quantity), quantity
                if frames is None:
                    frames, owner = next(
                        (endpoint_frames, endpoint)
                        for endpoint in path_pose_endpoints(quantity)
                        if (endpoint_frames := pose_frame_names(endpoint)) is not None
                    )
                emit_combined_pose_coordinate(em, reference, emit_pose_frames(em, reference, frames, owner))
            path_node = path_geometry_node(quantity)
            em.graph.add((path_node, RDF.type, GEOM_PATH.Path))
            em.graph.add((path_node, RDF.type, path_type))
            for suffix, predicate, ref in inputs:
                em.graph.add((path_node, predicate, emit_context_ref_node(em, ref, quantity, suffix)))
            if value.figure8 is not None:
                em.graph.add((path_node, GEOM_PATH.form, GEOM_PATH[value.figure8.form]))
            continue
        if quantity.type == QuantityType.Direction:
            as_seen_by = owned_uri(em, seen_by_frame(quantity), quantity)
            em.graph.add((node, RDF.type, QUDT_SCHEMA.Quantity))
            em.graph.add((node, RDF.type, GEOM_ENT.UnitVector))
            if not isinstance(value, DirectionBetween):
                vector = None
                if isinstance(value, VectorXYZ):
                    x, y, z = (float(element.value) for element in value.coords.values)
                    vector = (x, y, z)
                emit_direction_coordinate(em, node, as_seen_by, vector)
                continue
            emit_direction_coordinate(em, node, as_seen_by)
            to_frame, from_frame = str(value.to_frame.uri), str(value.from_frame.uri)
            pose = existing_world_pose(world_qtys, to_frame, from_frame)
            if pose is None:
                raise TextXSemanticError(
                    f"direction '{quantity.name}' points from '{from_frame}' to '{to_frame}' -- no "
                    "world pose of the one wrt the other is declared, and the direction reads it at runtime",
                    **get_location(quantity),
                )
            op_node = declared_uri("compute-direction", quantity)
            em.graph.add((op_node, RDF.type, GEOM_OP.PoseToDirection))
            em.graph.add((op_node, GEOM_OP.pose, URIRef(pose.uri)))
            em.graph.add((op_node, GEOM_OP.direction, node))
            continue
        if quantity.type in (QuantityType.Line, QuantityType.Plane):
            is_plane = quantity.type == QuantityType.Plane
            vector_node = owned_uri(em, str(quantity.direction.uri), quantity)
            em.graph.add((vector_node, RDF.type, GEOM_ENT.UnitVector))
            em.graph.add((node, RDF.type, GEOM_EXT.Plane if is_plane else GEOM_EXT.Line))
            frame = owned_uri(em, str(quantity.of.uri), quantity)
            em.graph.add((node, URI_GEOM_PRED_ORIGIN, frame_origin(em, frame)))
            em.graph.add((node, GEOM_EXT.normal if is_plane else GEOM_EXT.direction, vector_node))
            continue
        if quantity.type in (ReferenceGeneratorType.VelocityProfile, ReferenceGeneratorType.Admittance):
            if isinstance(value, (ProfileSpec, AdmittanceSpec)):
                em.graph.add((node, RDF.type, QUDT_SCHEMA.Quantity))
                em.graph.add((node, QUDT_SCHEMA.hasQuantityKind, QUDT_QKIND.LinearVelocity))
                em.graph.add((node, QUDT_SCHEMA.unit, QUDT_UNIT["M-PER-SEC"]))
            continue
        if isinstance(value, SampledValue):
            if quantity.type == QuantityType.Duration:
                em.graph.add((node, RDF.type, TIME.Duration))
                qkind = NS_MM_QUDT_QTY["Time"]
            else:
                qkind = QUDT_KIND_BY_QUANTITY_TYPE[quantity.type]
            em.graph.add((node, RDF.type, QUDT_SCHEMA.Quantity))
            emit_quantity_kind(em, node, qkind)
            em.graph.add((node, QUDT_SCHEMA.unit, DSL_UNITS[value.unit].iri))
            add_sampled_quantity(em.graph, node, DistributionRef(parent=None, distribution=value.distribution))
            continue
        if quantity.type == QuantityType.Duration and isinstance(value, Measure):
            emit_duration_measure(em, node, value)
            continue
        if isinstance(value, ConfigValue):
            # the config file is read once: the declaration must be shared
            em.graph.add((node, RDF.type, QUDT_SCHEMA.Quantity))
            em.graph.add((node, RDF.type, URI_GEOM_TYPE_VECTOR_XYZ))
            em.graph.add((node, QUDT_SCHEMA.unit, QUDT_UNIT.UNITLESS))
            em.graph.add((node, QUDT_SCHEMA.unit, DSL_UNITS["m"].iri))
            if em.config_resource is None:
                raise TextXSemanticError(
                    f"'{quantity.name}' reads '[config.{value.key}]' -- no execution context names "
                    "the config file it is read from",
                    **get_location(quantity),
                )
            em.graph.add((node, PROV.wasDerivedFrom, em.config_resource))
            em.graph.add((node, SDO.identifier, Literal(value.key)))
            frames = pose_frame_names(quantity)
            pose_relation = emit_pose_frames(em, node, frames, quantity) if frames is not None else None
            emit_pose_parts(em, node, quantity, pose_relation, None)
            continue
        if isinstance(value, PoseCoordinate):
            position, orientation = value.position, value.orientation
            em.graph.add((node, RDF.type, QUDT_SCHEMA.Quantity))
            em.graph.add((node, RDF.type, URI_GEOM_TYPE_VECTOR_XYZ))
            em.graph.add((node, QUDT_SCHEMA.unit, DSL_UNITS[position.unit or "m"].iri))
            angle_unit = orientation.euler.unit if orientation.euler is not None else "rad"
            em.graph.add((node, QUDT_SCHEMA.unit, DSL_UNITS[angle_unit].iri))
            frames, owner = pose_frame_names(quantity), quantity
            if frames is None:
                source = pose_frame_source(quantity, constraints, world_qtys)
                if source is None:
                    raise TextXSemanticError(
                        f"pose '{quantity.name}' states no 'of' or no 'wrt', and no path, base, "
                        "reference or compared world pose states them -- state its frames",
                        **get_location(quantity),
                    )
                frames, owner = source
            pose_relation = emit_pose_frames(em, node, frames, owner)
            position_node, orientation_node = emit_pose_parts(em, node, quantity, pose_relation, orientation)
            if position.ref is not None:
                position_ref = emit_context_ref_node(em, position.ref, quantity, "position")
                em.graph.add((position_node, CSTR["reference-value"], position_ref))
            if orientation.ref is not None and orientation.relative is None:
                orientation_ref = emit_context_ref_node(em, orientation.ref, quantity, "orientation")
                em.graph.add((orientation_node, CSTR["reference-value"], orientation_ref))
            if position.ref is None:
                emit_coordinate_components(
                    em,
                    position_node,
                    node,
                    position.coords,
                    ["x", "y", "z"],
                    QuantityType.Distance,
                    MAP_EXT.position,
                    position.unit,
                    quantity,
                    position_node,
                )
            if orientation.relative is not None:
                relative = orientation.relative
                base = relative.base.quantity
                base_node = URIRef(base.resolved.uri)
                of_frame, _wrt_frame, base_as_seen_by = stated_pose_frames(base)
                of_frame_node = owned_uri(em, of_frame, base)
                base_as_seen_by_node = owned_uri(em, base_as_seen_by, base)
                # the backend reads the composed rotation off the frame
                em.graph.add((orientation_node, GEOM_REL.of, of_frame_node))
                em.graph.add((orientation_node, GEOM_COORD["as-seen-by"], base_as_seen_by_node))
                if relative.frame is not None:
                    delta_basis = owned_uri(em, str(relative.frame.uri), quantity)
                elif relative.euler.extrinsic:
                    delta_basis = base_as_seen_by_node
                else:
                    delta_basis = of_frame_node
                delta_node = URIRef(f"{quantity.uri}.orientation-delta")
                em.graph.add((delta_node, RDF.type, QUDT_SCHEMA.Quantity))
                emit_orientation_type(em, delta_node, relative)
                # intrinsic: base * delta; extrinsic: delta * base
                in1, in2 = (base_node, delta_node) if delta_basis == of_frame_node else (delta_node, base_node)
                composition = URIRef(f"{quantity.uri}.orientation-composition")
                em.graph.add((composition, RDF.type, GEOM_OP_EXT.ComposeOrientation))
                em.graph.add((composition, GEOM_OP.in1, in1))
                em.graph.add((composition, GEOM_OP.in2, in2))
                em.graph.add((composition, GEOM_OP.composite, orientation_node))
                if relative.direction_cosine is not None:
                    emit_direction_cosines(em, delta_node, relative.direction_cosine)
                else:
                    if relative.quat is not None:
                        coords, labels, unit = relative.quat.xyzw, ("x", "y", "z", "w"), None
                    else:
                        coords, labels, unit = relative.euler.angles, ("alpha", "beta", "gamma"), relative.euler.unit
                    if unit is not None:
                        em.graph.set((delta_node, QUDT_SCHEMA.unit, DSL_UNITS[unit].iri))
                    for label, element in zip(labels, coords.values):
                        em.graph.add(
                            (delta_node, COORDINATE_PREDICATES[label], Literal(float(element.value), datatype=XSD.double))
                        )
            elif orientation.ref is None:
                if orientation.quat is not None:
                    emit_coordinate_components(
                        em,
                        orientation_node,
                        node,
                        orientation.quat.xyzw,
                        ["x", "y", "z", "w"],
                        QuantityType.Dimensionless,
                        MAP_EXT.orientation,
                        None,
                        quantity,
                        orientation_node,
                    )
                elif orientation.direction_cosine is not None:
                    emit_direction_cosines(em, orientation_node, orientation.direction_cosine)
                else:
                    euler = orientation.euler
                    symbolic = any(element.ref is not None for element in euler.angles.values)
                    emit_coordinate_components(
                        em,
                        orientation_node,
                        node,
                        euler.angles,
                        list(euler.axes) if symbolic else ["alpha", "beta", "gamma"],
                        QuantityType.Angle,
                        MAP_EXT.orientation,
                        euler.unit,
                        quantity,
                        orientation_node,
                    )
            continue
        kind_unit = SCALAR_UNIT.get(quantity.type, QUDT_UNIT.UNITLESS)
        em.graph.add((node, RDF.type, QUDT_SCHEMA.Quantity))
        if quantity.type != QuantityType.Pose:
            emit_quantity_kind(em, node, QUDT_KIND_BY_QUANTITY_TYPE[quantity.type])
        if quantity.type == QuantityType.Orientation:
            em.graph.add((node, RDF.type, GEOM_REL.Orientation))
            em.graph.add((node, RDF.type, GEOM_COORD.OrientationCoordinate))
            emit_orientation_type(em, node, None)
        emit_context_composite_metadata(em, node, quantity)
        if value is None:
            if quantity.type == QuantityType.PathParameter:
                em.graph.add((node, QUDT_SCHEMA.value, Literal(0.0, datatype=XSD.double)))
            continue
        if isinstance(value, ReferenceValue) or (isinstance(value, SnapshotValue) and value.tail):
            try:
                infer(value.expr if isinstance(value, ReferenceValue) else value)
            except DimensionError as exc:
                raise TextXSemanticError(str(exc), **get_location(quantity)) from exc
        if isinstance(value, ReferenceValue):
            tree = op_tree(value.expr)
            if isinstance(tree, QOpNode):
                emit_op_tree(em, tree, quantity, node, node)
                if quantity in em.driven_quantities:
                    emit_expression_gradient(em, tree, node, quantity, world_qtys)
            else:
                em.graph.add((node, CSTR["reference-value"], emit_context_ref_node(em, value.source, quantity, "source")))
            em.graph.add((node, QUDT_SCHEMA.unit, kind_unit))
            continue
        if isinstance(value, SnapshotValue):
            # no sosa:Observation: that needs a sensor
            source_view = view_node(em, value.source, quantity)
            tree = op_tree(value)
            snap_source = source_view
            if isinstance(tree, QOpNode):
                # two motions' same-named quantities keep their ops apart
                out_node = URIRef(f"{node}-{tree.op}-out")
                emit_op_tree(em, tree, quantity, out_node, out_node)
                em.graph.add((out_node, RDF.type, QUDT_SCHEMA.Quantity))
                if quantity.type != QuantityType.Pose:
                    emit_quantity_kind(em, out_node, QUDT_KIND_BY_QUANTITY_TYPE[quantity.type])
                    em.graph.add((out_node, QUDT_SCHEMA.unit, kind_unit))
                if quantity.type in {QuantityType.Position, QuantityType.Pose}:
                    emit_snapshot_geometry_metadata(em, out_node, quantity)
                snap_source = out_node
            em.graph.add((node, PROV.wasDerivedFrom, snap_source))
            emit_after_event_schedule(em, URIRef(f"{node}-schedule"), node, value.trigger)
            em.graph.add((node, QUDT_SCHEMA.unit, kind_unit))
            if quantity.type == QuantityType.Pose:
                emit_pose_frames(em, node, stated_pose_frames(quantity), quantity)
            elif quantity.type == QuantityType.Position:
                emit_snapshot_geometry_metadata(em, node, quantity)
            continue
        if isinstance(value, (VelocityTwistCoordinate, AccelerationTwistCoordinate, WrenchCoordinate)):
            if isinstance(value, VelocityTwistCoordinate):
                subspaces = (
                    ("angular-velocity", value.angular, value.angular_unit, GEOM_COORD["angular-velocity"], QuantityType.AngularVelocity),
                    ("linear-velocity", value.linear, value.linear_unit, GEOM_COORD["linear-velocity"], QuantityType.LinearVelocity),
                )
            elif isinstance(value, AccelerationTwistCoordinate):
                subspaces = (
                    ("angular-acceleration", value.angular, value.angular_unit, GEOM_COORD["angular-acceleration"], QuantityType.AngularAcceleration),
                    ("linear-acceleration", value.linear, value.linear_unit, GEOM_COORD["linear-acceleration"], QuantityType.LinearAcceleration),
                )
            else:
                subspaces = (
                    ("torque", value.torque, value.torque_unit, RBDYN_COORD.torque, QuantityType.Torque),
                    ("force", value.force, value.force_unit, RBDYN_COORD.force, QuantityType.Force),
                )
            em.graph.remove((node, QUDT_SCHEMA.unit, None))
            for _label, _coords, unit, _predicate, _kind in subspaces:
                em.graph.add((node, QUDT_SCHEMA.unit, DSL_UNITS[unit].iri))
            for label, coords, unit, predicate, kind in subspaces:
                if isinstance(value, WrenchCoordinate) and all(element.ref is None for element in coords.values):
                    add_literal_list_once(em, node, predicate, tuple(float(e.value) for e in coords.values))
                    continue
                container = node
                if not isinstance(value, WrenchCoordinate):
                    container = URIRef(f"{quantity.uri}.{label}")
                    em.graph.add((container, RDF.type, QUDT_SCHEMA.Quantity))
                    em.graph.add((container, RDF.type, GEOM_COORD.VectorXYZ))
                    emit_quantity_kind(em, container, QUDT_KIND_BY_QUANTITY_TYPE[kind])
                    em.graph.add((container, QUDT_SCHEMA.unit, SCALAR_UNIT.get(kind, QUDT_UNIT.UNITLESS)))
                    em.graph.add((node, predicate, container))
                emit_coordinate_components(
                    em, container, node, coords, ["x", "y", "z"], kind, MAP[label], unit, quantity, f"{quantity.uri}.{label}"
                )
            continue
        if isinstance(value, DerivedScalarValue):
            em.graph.add((node, QUDT_SCHEMA.unit, kind_unit))
            em.derived_scalar_declarations.append((quantity, node))
            continue
        em.graph.add((node, QUDT_SCHEMA.unit, DSL_UNITS[value.unit].iri))
        if isinstance(value, Measure):
            em.graph.add((node, QUDT_SCHEMA.value, Literal(float(value.value), datatype=XSD.double)))
        elif isinstance(value, VectorXYZ):
            em.graph.add((node, RDF.type, GEOM_COORD.VectorXYZ))
            for label, element in zip(("x", "y", "z"), value.coords.values):
                component = (
                    emit_context_ref_node(em, element.ref, quantity, label)
                    if element.ref is not None
                    else Literal(float(element.value), datatype=XSD.double)
                )
                em.graph.add((node, GEOM_COORD[label], component))
