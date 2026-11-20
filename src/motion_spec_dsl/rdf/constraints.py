# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
# Author: Vamsi Kalagaturu
"""Constraints, their references and bands, and the guarded motions whose sections hold them."""

from __future__ import annotations

from typing import Any

from rdf_utils.models.vocab import URI_QUDT_QK_LENGTH, URI_QUDT_QK_MASS
from rdf_utils.namespace import NS_MM_QUDT_QTY
from rdf_utils.namespace import NS_MM_QUDT_UNIT as QUDT_UNIT
from rdflib.namespace import PROV, RDF, SDO
from rdflib.term import Literal, URIRef
from textx import get_location
from textx.exceptions import TextXSemanticError

from motion_spec_dsl.classes.constraint_handler import ControllerEntry
from motion_spec_dsl.classes.constraints import (
    ANGLE_VIEW_FORMS,
    BilateralConstraint,
    ConstraintGroup,
    ConstraintSpecification,
    EqualityConstraint,
    GoalStatusConstraint,
    GreaterThanConstraint,
    LessThanConstraint,
    OutsideConstraint,
    ViewForm,
    flatten_constraint_items,
)
from motion_spec_dsl.classes.context import (
    ContextQuantity,
    ContextRef,
    QOpNode,
    QuantityType,
    ReferenceGeneratorType,
    WorldQuantityType,
    op_tree,
)
from motion_spec_dsl.classes.dimensions import infer
from motion_spec_dsl.classes.motion_spec import GuardedMotion
from motion_spec_dsl.classes.units import DSL_UNITS, QUDT_KIND_BY_QUANTITY_TYPE
from motion_spec_dsl.classes.views import (
    TOLERANCE_DEFAULT_KIND,
    constraint_kind,
    context_subspace_kind,
)
from motion_spec_dsl.rdf.common import JOINT_TYPES, alignment_id, constraint_scalar_id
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
    emit_context_ref_view_node,
    emit_expr_leaf,
    emit_expression_gradient,
    emit_op_tree,
)
from motion_spec_dsl.rdf.geometry import emit_profile_view_node, view_node
from motion_spec_dsl.rdf.model import CONSTRAINT_TYPE_OVERRIDE, CSTR_TYPE_NAME, SCALAR_UNIT
from motion_spec_dsl.rdf.plans import ReferencePlan, resolve_constraint_quantity
from motion_spec_dsl.rdf.quantities import (
    emit_context_members,
    emit_duration_measure,
    path_geometry_node,
)
from motion_spec_dsl.vocab import (
    ALGO_EXT,
    CSTR,
    CSTR_EXT,
    CSTR_HDL_EXT,
    GEOM_COORD,
    GEOM_OP_EXT,
    MOT,
    QUDT_QKIND,
    QUDT_SCHEMA,
    ROS,
    SOSA,
    TIME,
)

SECTION_EXPRESSION_SUFFIX = {
    CSTR_EXT.ConstraintDisjunction: "disjunction",
    CSTR_EXT.ConstraintConjunction: "conjunction",
}


def constraint_type_iri(scalar_t: Any) -> URIRef:
    """The domain constraint class for a scalar kind."""
    name = CSTR_TYPE_NAME.get(scalar_t, scalar_t)
    if name in CONSTRAINT_TYPE_OVERRIDE:
        namespace, local = CONSTRAINT_TYPE_OVERRIDE[name]
        return namespace[local]
    return CSTR[f"{name}Constraint"]


def emit_constraint_tolerance(
    em: Emission, node: URIRef, spec: ConstraintSpecification, motion: Any, scalar_t: Any
) -> None:
    """A constraint's `within` band, else for an equality the model-wide default of its unit family.

    Raises when an equality ends with neither. A gate's region has an interior, so it never
    inherits the default and never trips early.
    """
    band = spec.tolerance
    owner, suffix = motion, f"{spec.name}-tolerance"
    is_equality = isinstance(spec.expr, EqualityConstraint) or spec.view.on is not None or spec.view.moving is not None
    if band is None and is_equality:
        default_kind = TOLERANCE_DEFAULT_KIND.get(scalar_t, scalar_t)
        band = em.tolerance_defaults.get(default_kind)
        owner, suffix = em.default_ns_owner, f"default-tolerance-{scalar_t}"
        if band is None:
            raise TextXSemanticError(
                f"equality constraint '{spec.name}' states no band -- an equality is only ever met "
                f"within one; write '... within <band>' or declare a default for '{default_kind}' "
                "in a 'tolerances' block",
                **get_location(spec),
            )
    if band is None:
        return
    if band.bare is None:
        band_node = emit_context_ref_node(em, band, owner, suffix)
    else:
        band_node = owned_uri(em, suffix, owner)
        if band_node not in em.emitted_bands:
            em.emitted_bands.add(band_node)
            emit_scalar_quantity(
                em, band_node, band.bare.value, QUDT_KIND_BY_QUANTITY_TYPE[scalar_t], DSL_UNITS[band.bare.unit].iri
            )
            if scalar_t == QuantityType.Distance:
                em.graph.add((band_node, RDF.type, GEOM_COORD.LinearDistanceCoordinate))
    em.graph.add((node, CSTR_EXT.tolerance, band_node))


def emit_constraints(
    em: Emission, motion: GuardedMotion, constraints: list[ConstraintSpecification], world_qtys: dict
) -> None:
    """Each elapsed, along-path, or quantity constraint of a motion, once."""
    seen = set()
    for spec in constraints:
        if spec.uri in seen:
            continue
        seen.add(spec.uri)
        node = URIRef(spec.uri)
        view = spec.view
        if view.elapsed is not None:
            em.graph.add((node, RDF.type, CSTR.Constraint))
            em.graph.add((node, RDF.type, CSTR_EXT.TimeConstraint))
            qty_node = owned_uri(em, f"{spec.name}-elapsed", motion)
            em.graph.add((qty_node, RDF.type, QUDT_SCHEMA.Quantity))
            emit_quantity_kind(em, qty_node, NS_MM_QUDT_QTY["Time"])
            em.graph.add((qty_node, QUDT_SCHEMA.unit, DSL_UNITS["s"].iri))
            em.graph.add((node, CSTR.quantity, qty_node))
            em.constraint_quantities.setdefault(spec, qty_node)
            if str(motion.uri) not in em.motion_time_endpoints:
                entry_node = owned_uri(em, "motion-entry", motion)
                current_node = owned_uri(em, "current-time", motion)
                em.graph.add((entry_node, RDF.type, TIME.Instant))
                em.graph.add((current_node, RDF.type, TIME.Instant))
                em.motion_time_endpoints[str(motion.uri)] = (entry_node, current_node)
            entry_node, current_node = em.motion_time_endpoints[str(motion.uri)]
            observed = view.elapsed.observed
            begin_node = entry_node
            if observed is not None:
                if str(observed.uri) not in em.observation_instants:
                    instant = owned_uri(em, f"{observed.name}-observed", observed)
                    em.graph.add((instant, RDF.type, TIME.Instant))
                    em.graph.add((URIRef(observed.uri), SOSA.phenomenonTime, instant))
                    em.observation_instants[str(observed.uri)] = instant
                begin_node = em.observation_instants[str(observed.uri)]
            interval_node = owned_uri(em, f"{spec.name}-interval", motion)
            em.graph.add((interval_node, RDF.type, TIME.ProperInterval))
            em.graph.add((interval_node, TIME.hasBeginning, begin_node))
            em.graph.add((interval_node, TIME.hasEnd, current_node))
            em.graph.add((node, TIME.hasTime, interval_node))
            expr = spec.expr
            if isinstance(expr, (GreaterThanConstraint, LessThanConstraint)):
                em.graph.add((node, RDF.type, CSTR.UnilateralConstraint))
                em.graph.add(
                    (
                        node,
                        RDF.type,
                        CSTR.GreaterThanConstraint if isinstance(expr, GreaterThanConstraint) else CSTR.LessThanConstraint,
                    )
                )
                threshold = duration_node(em, expr.threshold, motion, f"{spec.name}-threshold")
                em.graph.add((node, CSTR.threshold, threshold))
            else:
                em.graph.add((node, RDF.type, CSTR.EqualityConstraint))
                stated = duration_node(em, expr.reference, motion, f"{spec.name}-reference")
                em.reference_plans[spec] = ReferencePlan(stated, None, None, None, stated)
                em.graph.add((node, CSTR["reference-value"], stated))
                band = spec.tolerance or em.tolerance_defaults.get(QuantityType.Duration)
                if band is None:
                    raise TextXSemanticError(
                        f"equality constraint '{spec.name}' states no band -- an equality is only ever met "
                        "within one; write '... within <band>' or declare a default for "
                        f"'{QuantityType.Duration}' in a 'tolerances' block",
                        **get_location(spec),
                    )
                em.graph.add((node, CSTR_EXT.tolerance, duration_node(em, band, motion, f"{spec.name}-tolerance")))
            continue
        if view.moving is not None or view.progress is not None:
            operand = view.moving or view.progress
            path = operand.path.quantity.resolved
            parameter_node, speed_node = em.followed_paths[path]
            em.graph.add((node, RDF.type, CSTR.Constraint))
            em.graph.add((node, RDF.type, constraint_type_iri(QuantityType.LinearVelocity)))
            em.graph.add((node, CSTR.quantity, speed_node))
            em.constraint_quantities.setdefault(spec, speed_node)
            em.graph.add((node, GEOM_OP_EXT.path, path_geometry_node(path)))
            if view.moving is None:
                speed = spec.expr.threshold.quantity
                if not isinstance(speed, ContextQuantity) or speed.resolved.type != QuantityType.LinearVelocity:
                    raise TextXSemanticError(
                        f"'{spec.name}' states a minimum speed along a path that is no linear velocity",
                        **get_location(spec),
                    )
                em.graph.add((node, RDF.type, CSTR.UnilateralConstraint))
                em.graph.add((node, RDF.type, CSTR.GreaterThanConstraint))
                threshold = emit_context_ref_node(em, spec.expr.threshold, motion, f"{spec.name}-threshold")
                em.graph.add((node, CSTR.threshold, threshold))
                continue
            em.graph.add((node, RDF.type, CSTR.EqualityConstraint))
            ctrl = em.controller_by_spec.get(spec)
            if ctrl is None:
                raise TextXSemanticError(
                    f"'{spec.name}' moves along a path no controller drives -- its profile runs "
                    "in a controller of a constraint handler",
                    **get_location(spec),
                )
            ref_node, profile_node = emit_velocity_profile_reference(
                em, ctrl, spec, None, QuantityType.LinearVelocity, operand.profile.quantity
            )
            em.graph.add((profile_node, GEOM_OP_EXT.path, path_geometry_node(path)))
            em.graph.add((profile_node, GEOM_OP_EXT["path-parameter"], parameter_node))
            em.reference_plans[spec] = ReferencePlan(None, None, ref_node, None, ref_node)
            em.graph.add((node, CSTR["reference-value"], ref_node))
            emit_constraint_tolerance(em, node, spec, motion, QuantityType.LinearVelocity)
            continue
        world_quantity = spec.world_quantity
        if (
            isinstance(spec.expr, (GreaterThanConstraint, LessThanConstraint, BilateralConstraint, OutsideConstraint))
            and spec.view_form != ViewForm.DistanceBetween
            and view.on is None
            and view.norm is None
            and view.axis is None
            and (
                view.subspace is not None
                or (
                    view.quantity is not None
                    and view.quantity.type
                    in {WorldQuantityType.Pose, WorldQuantityType.VelocityTwist, WorldQuantityType.Wrench}
                )
            )
        ):
            raise TextXSemanticError(
                f"constraint '{spec.name}' orders a multi-dimensional view -- select one axis "
                "or author `distance between` two poses",
                **get_location(spec),
            )
        if (
            not spec.disabled
            and view.binary is None
            and world_quantity is not None
            and spec.view_subspace is None
        ):
            raise TextXSemanticError(f"constraint '{spec.name}' selects no subspace", **get_location(spec))
        qty = resolve_constraint_quantity(em, spec, world_qtys)
        axis = str(view.axis) if view.axis is not None else None
        if qty is None:
            context_qty = view.quantity.resolved if isinstance(view.quantity, ContextQuantity) else None
            if context_qty is None and view.expr is None:
                raise ValueError(f"constraint '{spec.name}' resolves to no world quantity")
            subspace = spec.view_subspace if context_qty is not None and view.subspace else None
            if context_qty is not None:
                if view.subspace is not None and context_subspace_kind(context_qty, str(view.subspace), axis) is not None:
                    qty_node = emit_context_ref_view_node(em, context_qty, str(view.subspace), axis)
                else:
                    qty_node = URIRef(context_qty.uri)
            else:
                tree = op_tree(view.expr)
                if not isinstance(tree, QOpNode):
                    qty_node = emit_expr_leaf(em, tree, motion, "expr")
                else:
                    expr_kind = infer(tree)
                    # the downstream id is the last segment only
                    qty_node = URIRef(f"{spec.uri}/expr-{motion.name}-{spec.name}")
                    emit_op_tree(em, tree, motion, qty_node, qty_node)
                    em.graph.add((qty_node, RDF.type, QUDT_SCHEMA.Quantity))
                    emit_quantity_kind(em, qty_node, QUDT_KIND_BY_QUANTITY_TYPE[expr_kind])
                    em.graph.add((qty_node, QUDT_SCHEMA.unit, SCALAR_UNIT.get(expr_kind, QUDT_UNIT.UNITLESS)))
                    if spec in em.controller_by_spec:
                        emit_expression_gradient(em, tree, qty_node, motion, world_qtys)
        else:
            subspace = spec.view_subspace
            pose = qty.type == WorldQuantityType.Pose
            if pose and axis is None and (
                subspace == "orientation"
                or subspace == "rotation"
                or (subspace in {"position", "distance"} and spec.view_form != ViewForm.DistanceBetween)
            ):
                qty_node = view_node(em, view, motion)
            elif axis is None and ((subspace == "pose" and pose) or qty.type in JOINT_TYPES):
                qty_node = URIRef(qty.uri)
            elif spec.view_form in ANGLE_VIEW_FORMS:
                qty_node = owned_uri(em, alignment_id(qty, spec), motion)
            else:
                qty_node = owned_uri(em, constraint_scalar_id(qty, spec), motion)
        scalar_t = constraint_kind(spec)
        em.graph.add((node, RDF.type, CSTR.Constraint))
        em.graph.add((node, RDF.type, constraint_type_iri(scalar_t)))
        em.graph.add((node, CSTR.quantity, qty_node))
        em.constraint_quantities.setdefault(spec, qty_node)
        if view.on is not None:
            path = view.on.path.quantity.resolved
            em.graph.add((node, RDF.type, CSTR.EqualityConstraint))
            path_reference = emit_context_ref_view_node(em, path, subspace, axis)
            em.reference_plans[spec] = ReferencePlan(
                None, path_reference, None, None, path_reference
            )
            em.graph.add((node, CSTR["reference-value"], path_reference))
            em.graph.add((node, GEOM_OP_EXT.path, path_geometry_node(path)))
            emit_constraint_tolerance(em, node, spec, motion, scalar_t)
            continue
        expr = spec.expr
        if isinstance(expr, EqualityConstraint):
            em.graph.add((node, RDF.type, CSTR.EqualityConstraint))
            stated = emit_context_ref_node(em, expr.reference, motion, f"{spec.name}-ref", scalar_t)
            reference_qty = expr.reference.quantity
            if isinstance(reference_qty, ContextQuantity):
                reference_qty = reference_qty.resolved
            if (
                isinstance(reference_qty, ContextQuantity)
                and axis is None
                and reference_qty.type in {QuantityType.Pose, ReferenceGeneratorType.Path}
                and subspace in {"position", "orientation"}
            ):
                # naming the pooled relation would state measured == reference
                stated = emit_context_ref_view_node(em, reference_qty, subspace, None)
            profile_node = admittance_node = None
            profiled = em.profiled_controller_by_spec.get(spec)
            if profiled is not None:
                profile_node, _profile_op = emit_velocity_profile_reference(
                    em, profiled, spec, stated, scalar_t, None
                )
            if isinstance(reference_qty, ContextQuantity) and reference_qty.type == ReferenceGeneratorType.Admittance:
                ctrl = em.controller_by_spec.get(spec)
                if ctrl is None:
                    raise TextXSemanticError(
                        f"'{spec.name}' yields to admittance '{reference_qty.name}' no controller "
                        "drives -- the filter runs in a controller of a constraint handler",
                        **get_location(spec),
                    )
                admittance = reference_qty.value
                admittance_node = declared_uri(f"{spec.name}-{ctrl.name}-admit-ref", ctrl)
                add_quantity(em, admittance_node, scalar_t)
                op_node = declared_uri(f"admit-{spec.name}-{ctrl.name}", ctrl)
                em.graph.add((op_node, RDF.type, ALGO_EXT.Admittance))
                em.graph.add((op_node, RDF.type, CSTR_HDL_EXT.SetpointGenerator))
                em.graph.add((op_node, ALGO_EXT["in"], emit_profile_view_node(em, admittance.force, reference_qty)))
                deadband_unit = DSL_UNITS[admittance.deadband_unit or "N"].iri
                parameters = [
                    (ALGO_EXT.mass, "mass", admittance.mass, URI_QUDT_QK_MASS, QUDT_UNIT["KiloGM"]),
                    (ALGO_EXT.damping, "damping", admittance.damping, None, QUDT_UNIT["N-SEC-PER-M"]),
                    (ALGO_EXT.stiffness, "stiffness", admittance.stiffness, None, QUDT_UNIT["N-PER-M"]),
                    (
                        ALGO_EXT["maximum-velocity"],
                        "max-velocity",
                        admittance.max_velocity,
                        QUDT_QKIND.LinearVelocity,
                        DSL_UNITS[admittance.max_velocity_unit or "m/s"].iri,
                    ),
                    (
                        ALGO_EXT["maximum-absolute-value"],
                        "max-excursion",
                        admittance.max_excursion,
                        URI_QUDT_QK_LENGTH,
                        DSL_UNITS[admittance.max_excursion_unit or "m"].iri,
                    ),
                    (CSTR["lower-threshold"], "lower-threshold", -float(admittance.deadband), QUDT_QKIND.Force, deadband_unit),
                    (CSTR["upper-threshold"], "upper-threshold", float(admittance.deadband), QUDT_QKIND.Force, deadband_unit),
                    (
                        ALGO_EXT["release-threshold"],
                        "release-threshold",
                        admittance.release_threshold,
                        QUDT_QKIND.Force,
                        DSL_UNITS[admittance.release_threshold_unit or admittance.deadband_unit or "N"].iri,
                    ),
                ]
                for term, suffix, number, qkind, unit in parameters:
                    em.graph.add((op_node, term, emit_scalar_quantity(em, URIRef(f"{op_node}-{suffix}"), number, qkind, unit)))
                em.graph.add((op_node, ALGO_EXT.out, admittance_node))
            reference = admittance_node or profile_node or stated
            em.reference_plans[spec] = ReferencePlan(stated, None, profile_node, admittance_node, reference)
            em.graph.add((node, CSTR["reference-value"], reference))
        elif isinstance(expr, (GreaterThanConstraint, LessThanConstraint)):
            em.graph.add((node, RDF.type, CSTR.UnilateralConstraint))
            em.graph.add(
                (
                    node,
                    RDF.type,
                    CSTR.GreaterThanConstraint if isinstance(expr, GreaterThanConstraint) else CSTR.LessThanConstraint,
                )
            )
            threshold = emit_context_ref_node(em, expr.threshold, motion, f"{spec.name}-threshold", scalar_t)
            em.graph.add((node, CSTR.threshold, threshold))
        elif isinstance(expr, (BilateralConstraint, OutsideConstraint)):
            em.graph.add(
                (
                    node,
                    RDF.type,
                    CSTR.BilateralConstraint if isinstance(expr, BilateralConstraint) else CSTR_EXT.OutsideConstraint,
                )
            )
            lower = emit_context_ref_node(em, expr.lower, motion, f"{spec.name}-lower", scalar_t)
            upper = emit_context_ref_node(em, expr.upper, motion, f"{spec.name}-upper", scalar_t)
            em.graph.add((node, CSTR["lower-threshold"], lower))
            em.graph.add((node, CSTR["upper-threshold"], upper))
        emit_constraint_tolerance(em, node, spec, motion, scalar_t)


def emit_velocity_profile_reference(
    em: Emission,
    ctrl: ControllerEntry,
    spec: ConstraintSpecification,
    goal_node: URIRef | None,
    scalar_t: Any,
    profile_qty: ContextQuantity | None,
) -> tuple[URIRef, URIRef]:
    """A profiled setpoint toward GOAL_NODE (the profile's top speed when None), in the driven quantity's kind.

    Returns the setpoint and the profile op computing it.
    """
    profile_qty = (profile_qty if profile_qty is not None else ctrl.params.profile.quantity).resolved
    profile = profile_qty.value
    out_node = declared_uri(f"{spec.name}-{ctrl.name}-profile-ref", ctrl)
    add_quantity(em, out_node, scalar_t)
    op_node = declared_uri(f"profile-{spec.name}-{ctrl.name}", ctrl)
    em.graph.add((op_node, RDF.type, ALGO_EXT.VelocityProfile))
    em.graph.add((op_node, RDF.type, CSTR_HDL_EXT.SetpointGenerator))
    limits = [
        (ALGO_EXT["maximum-velocity"], profile.max_velocity, "max-velocity", QuantityType.LinearVelocity),
        (ALGO_EXT["maximum-acceleration"], profile.max_acceleration, "max-acceleration", QuantityType.LinearAcceleration),
    ]
    if profile.max_jerk is not None:
        limits.append((ALGO_EXT["maximum-jerk"], profile.max_jerk, "max-jerk", QuantityType.LinearJerk))
    limit_nodes = {}
    for term, ref, suffix, kind in limits:
        if ref.bare is not None:
            limit_node = emit_scalar_quantity(
                em,
                declared_uri(f"{profile_qty.name}-{suffix}", profile_qty),
                float(ref.bare.value),
                QUDT_KIND_BY_QUANTITY_TYPE[kind],
                DSL_UNITS[ref.bare.unit].iri,
            )
        else:
            limit_node = emit_context_ref_node(em, ref, profile_qty, suffix)
        limit_nodes[term] = limit_node
        em.graph.add((op_node, term, limit_node))
    em.graph.add((op_node, ALGO_EXT.target, goal_node or limit_nodes[ALGO_EXT["maximum-velocity"]]))
    if profile.measured_velocity is not None:
        em.graph.add((op_node, ALGO_EXT["in"], emit_profile_view_node(em, profile.measured_velocity, profile_qty)))
    em.graph.add((op_node, ALGO_EXT.shape, ALGO_EXT[profile.shape or "trapezoidal"]))
    em.graph.add((op_node, ALGO_EXT.out, out_node))
    return out_node, op_node


def duration_node(em: Emission, ref: ContextRef, owner: Any, suffix: str) -> URIRef:
    """A time:Duration: an inline literal, or the declared duration quantity REF names."""
    if ref.bare is not None:
        node = owned_uri(em, suffix, owner)
        emit_duration_measure(em, node, ref.bare)
        return node
    return URIRef(ref.quantity.resolved.uri)


def section_expression_type(logic: str | None, member_count: int) -> URIRef | None:
    """The expression node `any`, or `all` of several members, mints; None keeps members flat."""
    if logic == "any" and member_count:
        return CSTR_EXT.ConstraintDisjunction
    if logic == "all" and member_count > 1:
        return CSTR_EXT.ConstraintConjunction
    return None


def section_expression(
    em: Emission, motion: GuardedMotion, section
) -> tuple[tuple[URIRef, URIRef] | None, list]:
    """A when or until section's expression node with its type, and its enabled ungrouped members.

    The expression is None when the members link flat. The motion and any whole-section monitor
    both resolve through here, so a monitor never points at a node the section did not mint.
    """
    members = [
        item.constraint
        for item in section.constraints
        if not isinstance(item, ConstraintGroup)
    ]
    members = [member for member in members if not member.disabled]
    node_type = section_expression_type(section.logic, len(members))
    if node_type is None:
        return None, members
    name = f"motion-{motion.name}-{section.kind}-{SECTION_EXPRESSION_SUFFIX[node_type]}"
    return (owned_uri(em, name, motion), node_type), members


def emit_section_constraints(em: Emission, motion: GuardedMotion, motion_node: URIRef, section, predicate: URIRef) -> None:
    """A section's enabled constraints, under its expression node when it has one."""
    expression, members = section_expression(em, motion, section)
    if expression is None:
        for member in members:
            em.graph.add((motion_node, predicate, URIRef(member.uri)))
        return
    expression_node, node_type = expression
    em.graph.add((expression_node, RDF.type, node_type))
    em.graph.add((motion_node, predicate, expression_node))
    for member in members:
        em.graph.add((expression_node, CSTR_EXT["has-constraint"], URIRef(member.uri)))


def emit_detect_acts(em: Emission, motion: GuardedMotion) -> None:
    """Each detect act as a ros:Action, the status slot its outcome lands in, and the until items reading it."""
    status_nodes = {}
    for act in motion.detects:
        act_node = URIRef(act.uri)
        em.graph.add((act_node, RDF.type, ROS.Action))
        em.graph.add((act_node, ROS["channel-name"], Literal(act.action.channel_name)))
        em.graph.add((act_node, ROS["type-name"], Literal(act.action.type_name)))
        if act.action.pose_path:
            em.graph.add((act_node, ROS["field-path"], Literal(act.action.pose_path)))
        for target in act.targets:
            em.graph.add((act_node, SOSA.hasFeatureOfInterest, URIRef(str(target.ref.uri))))
        status_nodes[act] = URIRef(f"{act.uri}.status")
        em.graph.add((status_nodes[act], PROV.wasDerivedFrom, act_node))
    for item in flatten_constraint_items(motion.until.constraints):
        if not isinstance(item, GoalStatusConstraint):
            continue
        node = URIRef(item.uri)
        em.graph.add((node, RDF.type, CSTR.Constraint))
        em.graph.add((node, RDF.type, CSTR.EqualityConstraint))
        em.graph.add((node, CSTR.quantity, status_nodes[item.act]))
        reference = URIRef(f"{item.uri}-reference")
        em.graph.add((reference, RDF.value, Literal(item.status_constant)))
        em.reference_plans[item] = ReferencePlan(reference, None, None, None, reference)
        em.graph.add((node, CSTR["reference-value"], reference))


def emit_motion_spec(em: Emission, motion: GuardedMotion) -> None:
    """The guarded motion: its context members and its when, while and until constraints."""
    motion_node = owned_uri(em, f"motion-{motion.name}", motion)
    em.graph.add((motion_node, RDF.type, MOT.GuardedMotion))
    emit_context_members(em, motion_node, motion)
    em.graph.add((motion_node, SDO.name, Literal(motion.name)))
    if motion.description:
        em.graph.add((motion_node, SDO.description, Literal(motion.description)))
    emit_section_constraints(em, motion, motion_node, motion.when, MOT.when)
    for item in motion.while_.constraints:
        spec = item.constraint
        if not spec.disabled:
            em.graph.add((motion_node, MOT["while"], URIRef(spec.uri)))
    for group in motion.until.constraints:
        if not isinstance(group, ConstraintGroup):
            continue
        members = [item.constraint for item in group.constraints]
        members = [member for member in members if not member.disabled]
        if not members:
            continue
        group_node = URIRef(group.uri)
        em.graph.add(
            (
                group_node,
                RDF.type,
                CSTR_EXT.ConstraintDisjunction if group.logic == "any" else CSTR_EXT.ConstraintConjunction,
            )
        )
        em.graph.add((motion_node, MOT.until, group_node))
        for member in members:
            em.graph.add((group_node, CSTR_EXT["has-constraint"], URIRef(member.uri)))
    emit_section_constraints(em, motion, motion_node, motion.until, MOT.until)
