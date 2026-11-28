# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
# Author: Vamsi Kalagaturu
"""World and context quantities: their kinds, units, frames, coordinates and values."""

from __future__ import annotations

from collections.abc import Callable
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
    ContextDeclarationType,
    ContextQuantity,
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
from motion_spec_dsl.classes.motion_spec import QuantityContextDecl
from motion_spec_dsl.classes.path import AdmittanceSpec, ProfileSpec
from motion_spec_dsl.classes.units import DSL_UNITS, QUDT_KIND_BY_QUANTITY_TYPE
from motion_spec_dsl.rdf.common import JOINT_TYPES
from motion_spec_dsl.rdf.emission import (
    DerivedScalarDeclaration,
    Emission,
    add_quantity,
    emit_quantity_kind,
    emit_scalar_quantity,
)
from motion_spec_dsl.rdf.expressions import (
    emit_context_ref_node,
    emit_expression_gradient,
    emit_op_tree,
)
from motion_spec_dsl.rdf.geometry import (
    WRENCH_UNITS,
    emit_angle_normalization,
    emit_combined_pose_coordinate,
    emit_direction_coordinate,
    emit_geom_relation,
    emit_orientation_type,
    emit_pose_frames,
    emit_snapshot_geometry_metadata,
    emit_wrench_coordinate,
    map_view,
    record_pose_component,
    view_node,
)
from motion_spec_dsl.rdf.model import (
    SCALAR_UNIT,
    WORLD_SPECS,
    WorldSpec,
)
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
ACCELERATION_TWIST_SPEC = WorldSpec(
    (GEOM_REL.AccelerationTwist, GEOM_COORD.AccelerationTwistCoordinate, GEOM_COORD.VectorXYZ),
    (QUDT_QKIND.AngularAcceleration, QUDT_QKIND.LinearAcceleration),
    (QUDT_UNIT["RAD-PER-SEC2"], QUDT_UNIT["M-PER-SEC2"]),
    {},
)
CONTEXT_TWIST_SPECS: dict[ContextDeclarationType, WorldSpec] = {
    QuantityType.VelocityTwist: WORLD_SPECS[WorldQuantityType.VelocityTwist],
    QuantityType.AccelerationTwist: ACCELERATION_TWIST_SPEC,
}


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
    return path.derived_uri(f"{shape}-{path.name}")


def emit_direction_cosines(em: Emission, node: URIRef, cosine) -> None:
    """A direction-cosine orientation's three axis columns, each a literal list."""
    for coords, predicate in zip(
        (cosine.x_axis, cosine.y_axis, cosine.z_axis), DIRECTION_COSINE_PREDICATES
    ):
        add_literal_list_pred(em.graph, node, predicate, tuple(float(element.value) for element in coords.values))


def emit_after_event_schedule(
    em: Emission, schedule_node: URIRef, node: URIRef, event: Any
) -> None:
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


def emit_context_member(em: Emission, node: URIRef, quantity: Any) -> None:
    """An emitted quantity as a member of the motion, handler or shared context that declares it.

    A view's own world pose is declared by no context, so it is a member of none.
    """
    declaration = quantity.parent
    if isinstance(declaration, QuantityContextDecl):
        block_node = URIRef(declaration.parent.uri)
        em.graph.add((block_node, RDF.type, PROV.Collection))
        em.graph.add((block_node, PROV.hadMember, node))


def emit_stated_pose(em: Emission, node: URIRef, quantity: Any) -> None:
    """A pose's typing and units, and its combined coordinate over the frames it states."""
    em.graph.add((node, RDF.type, QUDT_SCHEMA.Quantity))
    em.graph.add((node, QUDT_SCHEMA.unit, QUDT_UNIT.M))
    em.graph.add((node, QUDT_SCHEMA.unit, QUDT_UNIT.RAD))
    emit_combined_pose_coordinate(
        em, node, emit_pose_frames(em, node, stated_pose_frames(quantity), quantity)
    )


def emit_world_wrench(em: Emission, node: URIRef, quantity: WorldQuantity) -> None:
    """A world wrench's coordinate, and the sensor or momentum observer it is observed through."""
    props = quantity.props
    ft_sensor = geo_prop_value(props, "ft-sensor")
    estimated_from = (
        next(
            (
                pair
                for pair in props.pairs
                if pair.key == "estimated-from" and pair.agent is not None
            ),
            None,
        )
        if props is not None
        else None
    )
    sensor_frame = str(ft_sensor.frame.uri) if ft_sensor is not None else None
    # a sensed wrench is measured at its sensor's frame, which `ft-sensor` states
    reference_name = geo_prop(props, "ref-point") or sensor_frame
    if reference_name is None:
        raise TextXSemanticError(
            f"wrench '{quantity.name}' states no 'ref-point' and no 'ft-sensor' -- a wrench is "
            "stated about a point",
            **get_location(quantity),
        )
    reference_point = em.scene_frames[str(reference_name)].origin_uri
    acts_on = geo_prop(props, "of")
    seen_by = geo_prop(props, "as-seen-by") or sensor_frame
    if seen_by is None:
        raise TextXSemanticError(
            f"wrench '{quantity.name}' states no 'as-seen-by' and no 'ft-sensor' -- its "
            "coordinates need a frame",
            **get_location(quantity),
        )
    emit_wrench_coordinate(
        em,
        node,
        reference_point,
        URIRef(seen_by),
        URIRef(acts_on) if acts_on else None,
    )
    if ft_sensor is not None:
        observation = URIRef(f"{node}-observation")
        em.graph.add((observation, RDF.type, SOSA.Observation))
        em.graph.add((observation, SOSA.observedProperty, node))
        em.graph.add((observation, SOSA.madeBySensor, URIRef(str(ft_sensor.uri))))
    if estimated_from is not None:
        observer = URIRef(f"{node}-observer")
        em.graph.add((observer, RDF.type, EST.MomentumObserver))
        em.graph.add((observer, AGN["of-agent"], URIRef(str(estimated_from.agent.uri))))
        em.graph.add((node, EST["estimated-by"], observer))
        gain = emit_scalar_quantity(
            em,
            URIRef(f"{observer}-gain"),
            estimated_from.observer.gain,
            QUDT_QKIND.Frequency,
            QUDT_UNIT.HZ,
        )
        em.graph.add((observer, EST["estimation-gain"], gain))
        filter_constant = emit_scalar_quantity(
            em,
            URIRef(f"{observer}-filter"),
            estimated_from.observer.filter,
            QUDT_QKIND.Dimensionless,
            QUDT_UNIT.UNITLESS,
        )
        em.graph.add((observer, EST["filter-constant"], filter_constant))
    for event in geo_prop_value(props, "re-tare-on") or ():
        emit_after_event_schedule(em, URIRef(f"{node}-retare-{event.name}-schedule"), node, event)


def emit_world_observable(em: Emission, node: URIRef, quantity: WorldQuantity) -> None:
    """A world twist or joint quantity's typing from its world spec, its joint, normalization and frames."""
    world_spec = WORLD_SPECS[quantity.type]
    props = quantity.props
    for rdf_type in world_spec.rdf_types:
        em.graph.add((node, RDF.type, rdf_type))
    for qkind in world_spec.kinds:
        emit_quantity_kind(em, node, qkind)
    for unit in world_spec.units:
        em.graph.add((node, QUDT_SCHEMA.unit, unit))
    of_name = geo_prop(props, "of")
    wrt_name = geo_prop(props, "wrt")
    ref_point_name = geo_prop(props, "ref-point")
    seen_by_name = geo_prop(props, "as-seen-by")
    joint = geo_prop(props, "joint")
    if quantity.type in JOINT_TYPES and joint:
        em.graph.add((node, KC_STAT["of-joint"], URIRef(joint)))
    normalization = geo_prop_value(props, "normalization")
    if quantity.type == WorldQuantityType.JointPosition and normalization is not None:
        emit_angle_normalization(em, node, normalization, quantity, f"norm-{quantity.name}")
    if of_name:
        em.graph.add((node, GEOM_REL.of, URIRef(of_name)))
    if wrt_name:
        em.graph.add((node, GEOM_REL["with-respect-to"], URIRef(wrt_name)))
    if quantity.type == WorldQuantityType.VelocityTwist and not ref_point_name:
        # a frame's twist is stated at its origin unless the model says otherwise
        ref_point_name = of_name
        if not ref_point_name:
            raise TextXSemanticError(
                f"twist '{quantity.name}' states no 'ref-point' and no 'of' to take its origin from",
                **get_location(quantity),
            )
    if ref_point_name:
        em.graph.add((node, GEOM_REL["reference-point"], em.scene_frames[str(ref_point_name)].origin_uri))
    seen_by = seen_by_name or (wrt_name if quantity.type == WorldQuantityType.VelocityTwist else None)
    if seen_by:
        em.graph.add((node, GEOM_COORD["as-seen-by"], URIRef(seen_by)))


WORLD_QUANTITY_EMITTERS = {
    WorldQuantityType.Pose: emit_stated_pose,
    WorldQuantityType.Wrench: emit_world_wrench,
}


def emit_world_quantities(em: Emission, world_quantities: dict[str, WorldQuantity]) -> None:
    """Each world quantity's typing, frames, and how it is observed."""
    for quantity in world_quantities.values():
        node = URIRef(quantity.uri)
        em.graph.add((node, RDF.type, SOSA.ObservableProperty))
        emit_context_member(em, node, quantity)
        WORLD_QUANTITY_EMITTERS.get(quantity.type, emit_world_observable)(em, node, quantity)


def emit_reference_point(em: Emission, quantity: ContextQuantity) -> URIRef:
    """The point a context value is stated at: its frame owner's ref-point, else, for a twist,
    the origin of the frame it is the twist of."""
    owner = quantity.frame_owner
    name = geo_prop(owner.props, "ref-point")
    if name is None and quantity.type == QuantityType.Wrench:
        raise TextXSemanticError(
            f"wrench '{quantity.name}' states no 'ref-point' -- a wrench is stated about a point",
            **get_location(quantity),
        )
    name = name or geo_prop(owner.props, "of")
    if name is None:
        raise TextXSemanticError(
            f"twist '{quantity.name}' states no 'ref-point' and no 'of' to take its origin from",
            **get_location(quantity),
        )
    return em.scene_frames[str(name)].origin_uri


def emit_context_wrench(em: Emission, node: URIRef, quantity: ContextQuantity) -> None:
    """A wrench context value's coordinate, at its reference point and in its frame owner's frame."""
    owner = quantity.frame_owner
    reference_point = emit_reference_point(em, quantity)
    acts_on = geo_prop(owner.props, "of")
    seen_by = geo_prop(owner.props, "as-seen-by")
    if seen_by is None:
        raise TextXSemanticError(
            f"wrench '{quantity.name}' states no 'as-seen-by', itself or through its source -- "
            "its coordinates need a frame",
            **get_location(quantity),
        )
    value = quantity.value
    units = (
        (DSL_UNITS[value.torque_unit].iri, DSL_UNITS[value.force_unit].iri)
        if isinstance(value, WrenchCoordinate)
        else WRENCH_UNITS
    )
    emit_wrench_coordinate(
        em,
        node,
        reference_point,
        URIRef(seen_by),
        URIRef(acts_on) if acts_on else None,
        units,
    )


def emit_context_twist(em: Emission, node: URIRef, quantity: ContextQuantity) -> None:
    """A velocity or acceleration twist context value's typing and its frame owner's frames."""
    twist_spec = CONTEXT_TWIST_SPECS[quantity.type]
    owner = quantity.frame_owner
    for rdf_type in twist_spec.rdf_types:
        em.graph.add((node, RDF.type, rdf_type))
    for qkind in twist_spec.kinds:
        em.graph.add((node, QUDT_SCHEMA.hasQuantityKind, qkind))
    value = quantity.value
    if isinstance(value, (VelocityTwistCoordinate, AccelerationTwistCoordinate)):
        units = (DSL_UNITS[value.angular_unit].iri, DSL_UNITS[value.linear_unit].iri)
    else:
        units = twist_spec.units
    for unit in units:
        em.graph.add((node, QUDT_SCHEMA.unit, unit))
    of_name = geo_prop(owner.props, "of")
    wrt_name = geo_prop(owner.props, "wrt")
    seen_by_name = geo_prop(owner.props, "as-seen-by") or wrt_name
    if of_name:
        em.graph.add((node, GEOM_REL.of, URIRef(of_name)))
    if wrt_name:
        em.graph.add((node, GEOM_REL["with-respect-to"], URIRef(wrt_name)))
    em.graph.add((node, GEOM_REL["reference-point"], emit_reference_point(em, quantity)))
    if seen_by_name:
        em.graph.add((node, GEOM_COORD["as-seen-by"], URIRef(seen_by_name)))


CONTEXT_COMPOSITE_EMITTERS: dict[
    ContextDeclarationType, Callable[[Emission, URIRef, ContextQuantity], None]
] = {
    QuantityType.Pose: emit_stated_pose,
    QuantityType.Wrench: emit_context_wrench,
    QuantityType.VelocityTwist: emit_context_twist,
    QuantityType.AccelerationTwist: emit_context_twist,
}


def emit_context_composite_metadata(em: Emission, node: URIRef, quantity: ContextQuantity) -> None:
    """The typing, kinds, units and frames of a twist, wrench, pose or acceleration context value."""
    emitter = CONTEXT_COMPOSITE_EMITTERS.get(quantity.type)
    if emitter is not None:
        emitter(em, node, quantity)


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
                (
                    container_node,
                    COORDINATE_PREDICATES[label],
                    Literal(float(element.value), datatype=XSD.double),
                )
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
            em.graph.add(
                (subobject, QUDT_SCHEMA.value, Literal(float(element.value), datatype=XSD.double))
            )
        map_view(
            em, URIRef(f"{name_prefix}.{label}-view"), None, superobject, subobject, subspace, label
        )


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
    pose_of, pose_wrt, pose_seen_by = em.pose_frames.get(node, (None, None, None))
    position_relation = emit_geom_relation(
        em,
        position_node,
        "position",
        em.scene_frames[str(pose_of)].origin_uri if pose_of is not None else None,
        em.scene_frames[str(pose_wrt)].origin_uri if pose_wrt is not None else None,
        pose_seen_by or pose_wrt,
        (URI_QUDT_QK_LENGTH,),
    )
    orientation_relation = emit_geom_relation(
        em, orientation_node, "orientation", pose_of, pose_wrt, pose_seen_by or pose_wrt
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
    map_view(
        em, position_view, MAP_EXT.PoseCoordinateView, node, position_relation, MAP_EXT.position
    )
    em.component_views.setdefault((position_node, "position"), position_view)
    orientation_view = URIRef(f"{node}-orientation-view")
    map_view(
        em,
        orientation_view,
        MAP_EXT.PoseCoordinateView,
        node,
        orientation_relation,
        MAP_EXT.orientation,
    )
    em.component_views.setdefault((orientation_node, "orientation"), orientation_view)
    return position_node, orientation_node


def emit_path_quantity(
    em: Emission, node: URIRef, quantity: Any, constraints: list, world_quantities: dict
) -> None:
    """A path's reference, typed by what it yields, and its shape node with that shape's inputs."""
    value = quantity.value
    if value.lerp is not None:
        path_type = GEOM_PATH.LinearPath
        inputs = [
            ("start", GEOM_PATH.start, value.lerp.start),
            ("goal", GEOM_PATH.goal, value.lerp.goal),
        ]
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
        # the arc turns through the end's orientation as well as reaching its position
        end = value.arc.end
        if end.quantity is None or end.selector is not None or end.quantity.resolved.type != QuantityType.Pose:
            raise TextXSemanticError(
                f"arc '{quantity.name}' ends at something that is not a whole pose; its end "
                "names a pose quantity, with no subspace or axis",
                **get_location(end),
            )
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
            stated = {
                endpoint: endpoint_frames
                for endpoint in path_pose_endpoints(quantity)
                if (endpoint_frames := pose_frame_names(endpoint)) is not None
            }
            if len(set(stated.values())) != 1:
                raise TextXSemanticError(
                    f"path '{quantity.name}' states no frames, and its endpoints "
                    + (
                        "state none either"
                        if not stated
                        else "disagree: "
                        + "; ".join(
                            f"'{endpoint.name}' is {of_frame} wrt {wrt_frame}"
                            for endpoint, (of_frame, wrt_frame, _seen_by) in stated.items()
                        )
                    )
                    + " -- a path is the motion of one frame relative to another",
                    **get_location(quantity),
                )
            owner, frames = next(iter(stated.items()))
        emit_combined_pose_coordinate(em, reference, emit_pose_frames(em, reference, frames, owner))
    path_node = path_geometry_node(quantity)
    em.graph.add((path_node, RDF.type, GEOM_PATH.Path))
    em.graph.add((path_node, RDF.type, path_type))
    for suffix, predicate, ref in inputs:
        em.graph.add((path_node, predicate, emit_context_ref_node(em, ref, quantity, suffix)))
    if value.figure8 is not None:
        em.graph.add((path_node, GEOM_PATH.form, GEOM_PATH[value.figure8.form]))


def emit_direction_quantity(
    em: Emission, node: URIRef, quantity: Any, constraints: list, world_quantities: dict
) -> None:
    """A unit direction: literal or symbolic, or computed from the world pose between two frames."""
    value = quantity.value
    as_seen_by = URIRef(seen_by_frame(quantity))
    em.graph.add((node, RDF.type, QUDT_SCHEMA.Quantity))
    em.graph.add((node, RDF.type, GEOM_ENT.UnitVector))
    if not isinstance(value, DirectionBetween):
        vector = None
        if isinstance(value, VectorXYZ):
            x, y, z = (float(element.value) for element in value.coords.values)
            vector = (x, y, z)
        emit_direction_coordinate(em, node, as_seen_by, vector)
        return
    emit_direction_coordinate(em, node, as_seen_by)
    to_frame, from_frame = str(value.to_frame.uri), str(value.from_frame.uri)
    pose = world_quantities.between(WorldQuantityType.Pose, to_frame, from_frame)
    if pose is None:
        raise TextXSemanticError(
            f"direction '{quantity.name}' points from '{from_frame}' to '{to_frame}' -- no "
            "world pose of the one wrt the other is declared, and the direction reads it at runtime",
            **get_location(quantity),
        )
    bound = em.direction_poses.setdefault(node, URIRef(pose.uri))
    if bound != URIRef(pose.uri):
        raise TextXSemanticError(
            f"direction '{quantity.name}' reads world pose '{bound}' in one motion and "
            f"'{pose.uri}' in another -- a shared direction reads one pose",
            **get_location(quantity),
        )
    op_node = quantity.derived_uri("compute-direction")
    em.graph.add((op_node, RDF.type, GEOM_OP.PoseToDirection))
    em.graph.add((op_node, GEOM_OP.pose, URIRef(pose.uri)))
    em.graph.add((op_node, GEOM_OP.direction, node))


def emit_line_or_plane_quantity(
    em: Emission, node: URIRef, quantity: Any, constraints: list, world_quantities: dict
) -> None:
    """A line or plane through a frame's origin, along or normal to its direction."""
    is_plane = quantity.type == QuantityType.Plane
    vector_node = URIRef(str(quantity.direction.uri))
    em.graph.add((vector_node, RDF.type, GEOM_ENT.UnitVector))
    em.graph.add((node, RDF.type, GEOM_EXT.Plane if is_plane else GEOM_EXT.Line))
    em.graph.add((node, URI_GEOM_PRED_ORIGIN, quantity.of.origin_uri))
    em.graph.add((node, GEOM_EXT.normal if is_plane else GEOM_EXT.direction, vector_node))


def emit_generator_quantity(
    em: Emission, node: URIRef, quantity: Any, constraints: list, world_quantities: dict
) -> None:
    """A velocity profile or admittance as the linear velocity it outputs."""
    if isinstance(quantity.value, (ProfileSpec, AdmittanceSpec)):
        em.graph.add((node, RDF.type, QUDT_SCHEMA.Quantity))
        em.graph.add((node, QUDT_SCHEMA.hasQuantityKind, QUDT_QKIND.LinearVelocity))
        em.graph.add((node, QUDT_SCHEMA.unit, QUDT_UNIT["M-PER-SEC"]))


def emit_sampled_quantity(
    em: Emission, node: URIRef, quantity: Any, constraints: list, world_quantities: dict
) -> None:
    """A quantity sampled from a distribution, in its kind and authored unit."""
    value = quantity.value
    if quantity.type == QuantityType.Duration:
        em.graph.add((node, RDF.type, TIME.Duration))
        qkind = NS_MM_QUDT_QTY["Time"]
    else:
        qkind = QUDT_KIND_BY_QUANTITY_TYPE[quantity.type]
    em.graph.add((node, RDF.type, QUDT_SCHEMA.Quantity))
    emit_quantity_kind(em, node, qkind)
    em.graph.add((node, QUDT_SCHEMA.unit, DSL_UNITS[value.unit].iri))
    add_sampled_quantity(
        em.graph, node, DistributionRef(parent=None, distribution=value.distribution)
    )


def emit_config_pose(
    em: Emission, node: URIRef, quantity: Any, constraints: list, world_quantities: dict
) -> None:
    """A pose read from the deployment config file, with its frames and its position and orientation parts."""
    value = quantity.value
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


def emit_pose_coordinate_quantity(
    em: Emission, node: URIRef, quantity: Any, constraints: list, world_quantities: dict
) -> None:
    """A stated pose: its frames, its position and orientation coordinates, and any relative rotation."""
    value = quantity.value
    position, orientation = value.position, value.orientation
    em.graph.add((node, RDF.type, QUDT_SCHEMA.Quantity))
    em.graph.add((node, RDF.type, URI_GEOM_TYPE_VECTOR_XYZ))
    em.graph.add((node, QUDT_SCHEMA.unit, DSL_UNITS[position.unit or "m"].iri))
    angle_unit = orientation.euler.unit if orientation.euler is not None else "rad"
    em.graph.add((node, QUDT_SCHEMA.unit, DSL_UNITS[angle_unit].iri))
    frames = pose_frame_names(quantity)
    if frames is None:
        raise TextXSemanticError(
            f"pose '{quantity.name}' states no 'of' or no 'wrt' -- a literal pose states the "
            "frames its coordinates are in",
            **get_location(quantity),
        )
    pose_relation = emit_pose_frames(em, node, frames, quantity)
    position_node, orientation_node = emit_pose_parts(
        em, node, quantity, pose_relation, orientation
    )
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
        emit_relative_orientation(em, quantity, orientation_node)
    elif orientation.ref is None:
        emit_orientation_coordinates(em, node, quantity, orientation_node)


def emit_relative_orientation(em: Emission, quantity: Any, orientation_node: URIRef) -> None:
    """A pose orientation stated relative to a base pose: the delta rotation and its composition with the base.

    The delta turns about the named frame, the base's seen-by frame when extrinsic, or else its
    own frame.
    """
    relative = quantity.value.orientation.relative
    base = relative.base.quantity
    base_node = URIRef(base.resolved.uri)
    of_frame, _wrt_frame, base_as_seen_by = stated_pose_frames(base)
    of_frame_node = URIRef(of_frame)
    base_as_seen_by_node = URIRef(base_as_seen_by)
    # the backend reads the composed rotation off the frame
    em.graph.add((orientation_node, GEOM_REL.of, of_frame_node))
    em.graph.add((orientation_node, GEOM_COORD["as-seen-by"], base_as_seen_by_node))
    if relative.frame is not None:
        delta_basis = URIRef(str(relative.frame.uri))
    elif relative.euler.extrinsic:
        delta_basis = base_as_seen_by_node
    else:
        delta_basis = of_frame_node
    if delta_basis not in (of_frame_node, base_as_seen_by_node):
        raise TextXSemanticError(
            f"'{quantity.name}' turns its delta about '{delta_basis}', which is neither the "
            f"base's own frame '{of_frame}' nor the frame it is seen by '{base_as_seen_by}' -- "
            "the composition has no change of basis",
            **get_location(relative),
        )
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
        return
    if relative.quat is not None:
        coords, labels, unit = relative.quat.xyzw, ("x", "y", "z", "w"), None
    else:
        coords, labels, unit = (
            relative.euler.angles,
            ("alpha", "beta", "gamma"),
            relative.euler.unit,
        )
    if unit is not None:
        em.graph.set((delta_node, QUDT_SCHEMA.unit, DSL_UNITS[unit].iri))
    for label, element in zip(labels, coords.values):
        em.graph.add(
            (
                delta_node,
                COORDINATE_PREDICATES[label],
                Literal(float(element.value), datatype=XSD.double),
            )
        )


def emit_orientation_coordinates(
    em: Emission, node: URIRef, quantity: Any, orientation_node: URIRef
) -> None:
    """A pose orientation's own coordinates: a quaternion, direction cosines, or Euler angles."""
    orientation = quantity.value.orientation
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


def emit_scalar_context_metadata(em: Emission, node: URIRef, quantity: Any) -> URIRef:
    """A context quantity's kind, orientation typing and composite metadata, ahead of its value.

    Returns the canonical unit of its kind.
    """
    em.graph.add((node, RDF.type, QUDT_SCHEMA.Quantity))
    if quantity.type != QuantityType.Pose:
        emit_quantity_kind(em, node, QUDT_KIND_BY_QUANTITY_TYPE[quantity.type])
    if quantity.type == QuantityType.Orientation:
        em.graph.add((node, RDF.type, GEOM_REL.Orientation))
        em.graph.add((node, RDF.type, GEOM_COORD.OrientationCoordinate))
        emit_orientation_type(em, node, None)
    if quantity.type == QuantityType.Vector:
        em.graph.add((node, RDF.type, GEOM_ENT.Vector))
    emit_context_composite_metadata(em, node, quantity)
    return SCALAR_UNIT.get(quantity.type, QUDT_UNIT.UNITLESS)


def emit_unvalued_quantity(
    em: Emission, node: URIRef, quantity: Any, constraints: list, world_quantities: dict
) -> None:
    """A context quantity without a value; a path parameter starts at zero."""
    emit_scalar_context_metadata(em, node, quantity)
    if quantity.type == QuantityType.PathParameter:
        em.graph.add((node, QUDT_SCHEMA.value, Literal(0.0, datatype=XSD.double)))


def emit_reference_quantity(
    em: Emission, node: URIRef, quantity: Any, constraints: list, world_quantities: dict
) -> None:
    """A quantity computed by an expression, with its gradient when driven, or naming another's node."""
    value = quantity.value
    kind_unit = emit_scalar_context_metadata(em, node, quantity)
    try:
        infer(value.expr)
    except DimensionError as exc:
        raise TextXSemanticError(str(exc), **get_location(quantity)) from exc
    tree = op_tree(value.expr)
    if isinstance(tree, QOpNode):
        emit_op_tree(em, tree, quantity, node, node)
        if quantity in em.driven_quantities:
            emit_expression_gradient(em, tree, node, quantity, world_quantities)
    else:
        em.graph.add(
            (
                node,
                CSTR["reference-value"],
                emit_context_ref_node(em, value.source, quantity, "source"),
            )
        )
    em.graph.add((node, QUDT_SCHEMA.unit, kind_unit))


def emit_snapshot_quantity(
    em: Emission, node: URIRef, quantity: Any, constraints: list, world_quantities: dict
) -> None:
    """A view's value taken on an event, through any arithmetic stated after it."""
    value = quantity.value
    kind_unit = emit_scalar_context_metadata(em, node, quantity)
    if value.tail:
        try:
            infer(value)
        except DimensionError as exc:
            raise TextXSemanticError(str(exc), **get_location(quantity)) from exc
    # no sosa:Observation: that needs a sensor
    source_view = view_node(em, value.source, quantity)
    tree = op_tree(value)
    snapshot_source = source_view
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
        snapshot_source = out_node
    em.graph.add((node, PROV.wasDerivedFrom, snapshot_source))
    emit_after_event_schedule(em, URIRef(f"{node}-schedule"), node, value.trigger)
    em.graph.add((node, QUDT_SCHEMA.unit, kind_unit))
    if quantity.type == QuantityType.Pose:
        emit_pose_frames(em, node, stated_pose_frames(quantity), quantity)
    elif quantity.type == QuantityType.Position:
        emit_snapshot_geometry_metadata(em, node, quantity)


def emit_coordinate_pair_quantity(
    em: Emission, node: URIRef, quantity: Any, constraints: list, world_quantities: dict
) -> None:
    """A literal twist or wrench: its two parts' units on the quantity, then each part's coordinates."""
    value = quantity.value
    emit_scalar_context_metadata(em, node, quantity)
    if isinstance(value, VelocityTwistCoordinate):
        subspaces = (
            (
                "angular-velocity",
                value.angular,
                value.angular_unit,
                GEOM_COORD["angular-velocity"],
                QuantityType.AngularVelocity,
            ),
            (
                "linear-velocity",
                value.linear,
                value.linear_unit,
                GEOM_COORD["linear-velocity"],
                QuantityType.LinearVelocity,
            ),
        )
    elif isinstance(value, AccelerationTwistCoordinate):
        subspaces = (
            (
                "angular-acceleration",
                value.angular,
                value.angular_unit,
                GEOM_COORD["angular-acceleration"],
                QuantityType.AngularAcceleration,
            ),
            (
                "linear-acceleration",
                value.linear,
                value.linear_unit,
                GEOM_COORD["linear-acceleration"],
                QuantityType.LinearAcceleration,
            ),
        )
    else:
        subspaces = (
            ("torque", value.torque, value.torque_unit, RBDYN_COORD.torque, QuantityType.Torque),
            ("force", value.force, value.force_unit, RBDYN_COORD.force, QuantityType.Force),
        )
    for label, coords, unit, predicate, kind in subspaces:
        if isinstance(value, WrenchCoordinate) and all(
            element.ref is None for element in coords.values
        ):
            add_literal_list_pred(em.graph, node, predicate, tuple(float(element.value) for element in coords.values))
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
            em,
            container,
            node,
            coords,
            ["x", "y", "z"],
            kind,
            MAP[label],
            unit,
            quantity,
            f"{quantity.uri}.{label}",
        )


def emit_derived_scalar_quantity(
    em: Emission, node: URIRef, quantity: Any, constraints: list, world_quantities: dict
) -> None:
    """A scalar a binary view defines; its ops are emitted once every motion's quantities are."""
    kind_unit = emit_scalar_context_metadata(em, node, quantity)
    em.graph.add((node, QUDT_SCHEMA.unit, kind_unit))
    em.derived_scalar_declarations.append(DerivedScalarDeclaration(quantity, node, world_quantities))


def emit_measure_quantity(
    em: Emission, node: URIRef, quantity: Any, constraints: list, world_quantities: dict
) -> None:
    """A literal scalar: a duration as a time:Duration, any other in its kind and authored unit."""
    value = quantity.value
    if quantity.type == QuantityType.Duration:
        emit_duration_measure(em, node, value)
        return
    emit_scalar_context_metadata(em, node, quantity)
    em.graph.add((node, QUDT_SCHEMA.unit, DSL_UNITS[value.unit].iri))
    em.graph.add((node, QUDT_SCHEMA.value, Literal(float(value.value), datatype=XSD.double)))


def emit_vector_quantity(
    em: Emission, node: URIRef, quantity: Any, constraints: list, world_quantities: dict
) -> None:
    """A 3-vector of literal or referenced components, in its kind and authored unit."""
    value = quantity.value
    if value.unit is None:
        raise TextXSemanticError(
            f"vector '{quantity.name}' states no unit; write it after the components, "
            "'= (x, y, z) <unit>'",
            **get_location(value),
        )
    emit_scalar_context_metadata(em, node, quantity)
    em.graph.add((node, QUDT_SCHEMA.unit, DSL_UNITS[value.unit].iri))
    em.graph.add((node, RDF.type, GEOM_COORD.VectorXYZ))
    for label, element in zip(("x", "y", "z"), value.coords.values):
        component = (
            emit_context_ref_node(em, element.ref, quantity, label)
            if element.ref is not None
            else Literal(float(element.value), datatype=XSD.double)
        )
        em.graph.add((node, GEOM_COORD[label], component))


QUANTITY_TYPE_EMITTERS = {
    ReferenceGeneratorType.Path: emit_path_quantity,
    QuantityType.Direction: emit_direction_quantity,
    QuantityType.Line: emit_line_or_plane_quantity,
    QuantityType.Plane: emit_line_or_plane_quantity,
    ReferenceGeneratorType.VelocityProfile: emit_generator_quantity,
    ReferenceGeneratorType.Admittance: emit_generator_quantity,
}
CONTEXT_VALUE_EMITTERS = {
    type(None): emit_unvalued_quantity,
    SampledValue: emit_sampled_quantity,
    Measure: emit_measure_quantity,
    VectorXYZ: emit_vector_quantity,
    ConfigValue: emit_config_pose,
    PoseCoordinate: emit_pose_coordinate_quantity,
    ReferenceValue: emit_reference_quantity,
    SnapshotValue: emit_snapshot_quantity,
    VelocityTwistCoordinate: emit_coordinate_pair_quantity,
    AccelerationTwistCoordinate: emit_coordinate_pair_quantity,
    WrenchCoordinate: emit_coordinate_pair_quantity,
    DerivedScalarValue: emit_derived_scalar_quantity,
}


def emit_context_quantities(
    em: Emission,
    context_quantities: dict[str, ContextQuantity],
    constraints: list,
    world_quantities: dict,
) -> None:
    """Every context quantity: its kind, unit, frames, and value or how it is computed.

    A path, direction, line, plane or generator is emitted by its type, any other by its value's class.
    A quantity several motions share is emitted once, unless its emitter reads the motion's world
    quantities (`MOTION_SHAPED_EMITTERS`).
    """
    for quantity in context_quantities.values():
        emit = (
            QUANTITY_TYPE_EMITTERS.get(quantity.type)
            or CONTEXT_VALUE_EMITTERS[type(quantity.value)]
        )
        node = URIRef(quantity.uri)
        if emit not in MOTION_SHAPED_EMITTERS:
            if node in em.emitted_context_quantities:
                continue
            em.emitted_context_quantities.add(node)
        emit_context_member(em, node, quantity)
        emit(em, node, quantity, constraints, world_quantities)


MOTION_SHAPED_EMITTERS = {
    emit_direction_quantity,
    emit_reference_quantity,
    emit_derived_scalar_quantity,
}
