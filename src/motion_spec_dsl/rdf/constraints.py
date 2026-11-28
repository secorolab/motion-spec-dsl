# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
# Author: Vamsi Kalagaturu
"""Constraints, their references and bands, and the guarded motions whose sections hold them."""

from __future__ import annotations

import math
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
    VectorXYZ,
    WorldQuantityType,
    literal_xyz,
    op_tree,
    seen_by_frame,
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
    emit_quantity_kind,
    emit_scalar_quantity,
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
    GEOM_OP,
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
UNILATERAL_TYPES = {
    GreaterThanConstraint: CSTR.GreaterThanConstraint,
    LessThanConstraint: CSTR.LessThanConstraint,
}
BAND_TYPES = {
    BilateralConstraint: CSTR.BilateralConstraint,
    OutsideConstraint: CSTR_EXT.OutsideConstraint,
}


def constraint_type_iri(scalar_kind: Any) -> URIRef:
    """The domain constraint class for a scalar kind."""
    name = CSTR_TYPE_NAME.get(scalar_kind, scalar_kind)
    if name in CONSTRAINT_TYPE_OVERRIDE:
        namespace, local = CONSTRAINT_TYPE_OVERRIDE[name]
        return namespace[local]
    return CSTR[f"{name}Constraint"]


def emit_constraint_tolerance(
    em: Emission, node: URIRef, spec: ConstraintSpecification, motion: Any, scalar_kind: Any
) -> None:
    """A constraint's `within` band, else for an equality the model-wide default of its unit family.

    Raises when an equality ends with neither. A gate's region has an interior, so it never
    inherits the default and never trips early.
    """
    band = spec.tolerance
    owner, suffix = motion, f"{spec.name}-tolerance"
    is_equality = isinstance(spec.expr, EqualityConstraint) or spec.view.on is not None or spec.view.moving is not None
    if band is None and is_equality:
        default_kind = TOLERANCE_DEFAULT_KIND.get(scalar_kind, scalar_kind)
        band = em.tolerance_defaults.get(default_kind)
        suffix = f"default-tolerance-{scalar_kind}"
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
        band_node = owner.derived_uri(suffix)
        if band_node not in em.emitted_bands:
            em.emitted_bands.add(band_node)
            emit_scalar_quantity(
                em, band_node, band.bare.value, QUDT_KIND_BY_QUANTITY_TYPE[scalar_kind], DSL_UNITS[band.bare.unit].iri
            )
            if scalar_kind == QuantityType.Distance:
                em.graph.add((band_node, RDF.type, GEOM_COORD.LinearDistanceCoordinate))
    em.graph.add((node, CSTR_EXT.tolerance, band_node))


def emit_elapsed_constraint(
    em: Emission, node: URIRef, spec: ConstraintSpecification, motion: GuardedMotion, world_quantities: dict
) -> None:
    """A timing constraint on the time since the motion's entry, or since a quantity was observed."""
    view = spec.view
    em.graph.add((node, RDF.type, CSTR.Constraint))
    em.graph.add((node, RDF.type, CSTR_EXT.TimeConstraint))
    quantity_node = motion.derived_uri(f"{spec.name}-elapsed")
    em.graph.add((quantity_node, RDF.type, QUDT_SCHEMA.Quantity))
    emit_quantity_kind(em, quantity_node, NS_MM_QUDT_QTY["Time"])
    em.graph.add((quantity_node, QUDT_SCHEMA.unit, DSL_UNITS["s"].iri))
    em.graph.add((node, CSTR.quantity, quantity_node))
    em.constraint_quantities.setdefault(spec, quantity_node)
    if str(motion.uri) not in em.motion_time_endpoints:
        entry_node = motion.derived_uri("motion-entry")
        current_node = motion.derived_uri("current-time")
        em.graph.add((entry_node, RDF.type, TIME.Instant))
        em.graph.add((current_node, RDF.type, TIME.Instant))
        em.motion_time_endpoints[str(motion.uri)] = (entry_node, current_node)
    entry_node, current_node = em.motion_time_endpoints[str(motion.uri)]
    observed = view.elapsed.observed
    begin_node = entry_node
    if observed is not None:
        if str(observed.uri) not in em.observation_instants:
            instant = observed.derived_uri("observed")
            em.graph.add((instant, RDF.type, TIME.Instant))
            em.graph.add((URIRef(observed.uri), SOSA.phenomenonTime, instant))
            em.observation_instants[str(observed.uri)] = instant
        begin_node = em.observation_instants[str(observed.uri)]
    interval_node = motion.derived_uri(f"{spec.name}-interval")
    em.graph.add((interval_node, RDF.type, TIME.ProperInterval))
    em.graph.add((interval_node, TIME.hasBeginning, begin_node))
    em.graph.add((interval_node, TIME.hasEnd, current_node))
    em.graph.add((node, TIME.hasTime, interval_node))
    expr = spec.expr
    if isinstance(expr, (GreaterThanConstraint, LessThanConstraint)):
        em.graph.add((node, RDF.type, CSTR.UnilateralConstraint))
        em.graph.add((node, RDF.type, UNILATERAL_TYPES[type(expr)]))
        threshold = duration_node(em, expr.threshold, motion, f"{spec.name}-threshold")
        em.graph.add((node, CSTR.threshold, threshold))
    elif isinstance(expr, EqualityConstraint):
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
    else:
        raise TextXSemanticError(
            f"elapsed constraint '{spec.name}' is a {type(expr).__name__}; an elapsed time is "
            "compared as 'greater than', 'less than' or 'equal to'",
            **get_location(spec),
        )


def emit_along_path_constraint(
    em: Emission, node: URIRef, spec: ConstraintSpecification, motion: GuardedMotion, world_quantities: dict
) -> None:
    """A speed along a followed path: driven through a profile, or guarded from below as progress."""
    view = spec.view
    operand = view.moving or view.progress
    path = operand.path.quantity.resolved
    parameter_node, speed_node = em.followed_paths[path]
    em.graph.add((node, RDF.type, CSTR.Constraint))
    em.graph.add((node, RDF.type, constraint_type_iri(QuantityType.LinearVelocity)))
    em.graph.add((node, CSTR.quantity, speed_node))
    em.constraint_quantities.setdefault(spec, speed_node)
    em.graph.add((node, GEOM_OP_EXT.path, path_geometry_node(path)))
    if view.moving is None:
        stated = spec.expr.threshold
        speed_kind = QUDT_KIND_BY_QUANTITY_TYPE[QuantityType.LinearVelocity]
        is_speed = (
            speed_kind in DSL_UNITS[stated.bare.unit].kinds
            if stated.bare is not None
            else isinstance(stated.quantity, ContextQuantity)
            and stated.quantity.resolved.type == QuantityType.LinearVelocity
        )
        if not is_speed:
            raise TextXSemanticError(
                f"'{spec.name}' states a minimum speed along a path that is no linear velocity",
                **get_location(spec),
            )
        em.graph.add((node, RDF.type, CSTR.UnilateralConstraint))
        em.graph.add((node, RDF.type, CSTR.GreaterThanConstraint))
        threshold = emit_context_ref_node(
            em, stated, motion, f"{spec.name}-threshold", QuantityType.LinearVelocity
        )
        em.graph.add((node, CSTR.threshold, threshold))
        return
    em.graph.add((node, RDF.type, CSTR.EqualityConstraint))
    controller = em.controller_by_spec.get(spec)
    if controller is None:
        raise TextXSemanticError(
            f"'{spec.name}' moves along a path no controller drives -- its profile runs "
            "in a controller of a constraint handler",
            **get_location(spec),
        )
    ref_node, profile_node = emit_velocity_profile_reference(
        em, controller, spec, None, QuantityType.LinearVelocity, operand.profile.quantity
    )
    em.graph.add((profile_node, GEOM_OP_EXT.path, path_geometry_node(path)))
    em.graph.add((profile_node, GEOM_OP_EXT["path-parameter"], parameter_node))
    em.reference_plans[spec] = ReferencePlan(None, None, ref_node, None, ref_node)
    em.graph.add((node, CSTR["reference-value"], ref_node))
    emit_constraint_tolerance(em, node, spec, motion, QuantityType.LinearVelocity)


def check_constraint_view(spec: ConstraintSpecification) -> None:
    """Reject an ordering of a multi-dimensional view, and an enabled world-quantity view selecting no subspace."""
    view = spec.view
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


def context_constraint_node(
    em: Emission,
    spec: ConstraintSpecification,
    motion: GuardedMotion,
    world_quantities: dict,
    context_quantity: Any,
    axis: str | None,
) -> URIRef:
    """The node a constraint on a context quantity or an expression reads.

    That is the quantity or a subspace view of it, an expression's single leaf, or the result of
    its operator tree, with the tree's gradient when a controller drives the constraint.
    """
    view = spec.view
    if context_quantity is not None:
        if view.subspace is not None and context_subspace_kind(context_quantity, str(view.subspace), axis) is not None:
            return emit_context_ref_view_node(em, context_quantity, str(view.subspace), axis)
        return URIRef(context_quantity.uri)
    tree = op_tree(view.expr)
    if not isinstance(tree, QOpNode):
        return emit_expr_leaf(em, tree, motion, "expr")
    expr_kind = infer(tree)
    # the downstream id is the last segment only
    quantity_node = URIRef(f"{spec.uri}/expr-{motion.name}-{spec.name}")
    emit_op_tree(em, tree, motion, quantity_node, quantity_node)
    em.graph.add((quantity_node, RDF.type, QUDT_SCHEMA.Quantity))
    emit_quantity_kind(em, quantity_node, QUDT_KIND_BY_QUANTITY_TYPE[expr_kind])
    em.graph.add((quantity_node, QUDT_SCHEMA.unit, SCALAR_UNIT.get(expr_kind, QUDT_UNIT.UNITLESS)))
    if spec in em.controller_by_spec:
        emit_expression_gradient(em, tree, quantity_node, motion, world_quantities)
    return quantity_node


def world_constraint_node(
    em: Emission, spec: ConstraintSpecification, motion: GuardedMotion, quantity: Any, axis: str | None
) -> URIRef:
    """The node a constraint on a world quantity reads: a pose-part view, the quantity itself, or its scalar."""
    subspace = spec.view_subspace
    is_pose = quantity.type == WorldQuantityType.Pose
    if is_pose and axis is None and (
        subspace == "orientation"
        or subspace == "rotation"
        or (subspace in {"position", "distance"} and spec.view_form != ViewForm.DistanceBetween)
    ):
        return view_node(em, spec.view, motion)
    if axis is None and ((subspace == "pose" and is_pose) or quantity.type in JOINT_TYPES):
        return URIRef(quantity.uri)
    controller = em.controller_by_spec.get(spec)
    if (
        spec.view_form == ViewForm.Norm
        and quantity.type == WorldQuantityType.VelocityTwist
        and str(spec.view.subspace) == "linvel"
        and spec.view.norm.across is None
        and controller is not None
        and controller.direction is not None
    ):
        # a speed is driven as the velocity along the direction its controller states
        direction = controller.direction.quantity.resolved if controller.direction.quantity is not None else None
        if not isinstance(direction, ContextQuantity) or direction.type != QuantityType.Direction:
            raise TextXSemanticError(
                f"controller '{controller.name}' drives the speed '{spec.name}' along something that "
                "is no direction -- `along` names a direction quantity",
                **get_location(controller),
            )
        if seen_by_frame(direction) != seen_by_frame(quantity):
            raise TextXSemanticError(
                f"controller '{controller.name}' drives the speed '{spec.name}' along "
                f"'{direction.name}', seen by {seen_by_frame(direction)}, but the velocity is seen "
                f"by {seen_by_frame(quantity)} -- state the direction in the velocity's frame",
                **get_location(controller),
            )
        # the speed is the dot product with it; same tolerance as a pointwise alignment's unit axis
        authored = literal_xyz(direction.value.coords) if isinstance(direction.value, VectorXYZ) else None
        if authored is not None and abs(math.hypot(*authored) - 1.0) > 1e-6:
            raise TextXSemanticError(
                f"controller '{controller.name}' drives the speed '{spec.name}' along "
                f"'{direction.name}', of length {math.hypot(*authored):g} -- the speed along a "
                "direction reads it as a unit vector",
                **get_location(controller),
            )
        speed_node = spec.parent.derived_uri(f"{spec.name}-along-speed")
        add_quantity(em, speed_node, QuantityType.LinearVelocity)
        along_node = spec.parent.derived_uri(f"compute-{spec.name}-along-speed")
        em.graph.add((along_node, RDF.type, GEOM_OP_EXT.TwistToLinearVelocityAlong))
        em.graph.add((along_node, GEOM_OP["in"], URIRef(quantity.uri)))
        em.graph.add((along_node, GEOM_OP.direction, URIRef(direction.uri)))
        em.graph.add((along_node, GEOM_OP_EXT["along-speed"], speed_node))
        em.gradient_nodes[spec] = URIRef(direction.uri)
        return speed_node
    if spec.view_form in ANGLE_VIEW_FORMS:
        return quantity.derived_uri(alignment_id(quantity, spec))
    return quantity.derived_uri(constraint_scalar_id(quantity, spec))


def emit_quantity_constraint(
    em: Emission, node: URIRef, spec: ConstraintSpecification, motion: GuardedMotion, world_quantities: dict
) -> None:
    """A constraint on a quantity, a view of one or an expression: its scalar, its relation and band."""
    view = spec.view
    check_constraint_view(spec)
    quantity = resolve_constraint_quantity(em, spec, world_quantities)
    axis = str(view.axis) if view.axis is not None else None
    if quantity is None:
        context_quantity = view.quantity.resolved if isinstance(view.quantity, ContextQuantity) else None
        if context_quantity is None and view.expr is None:
            raise ValueError(f"constraint '{spec.name}' resolves to no world quantity")
        subspace = spec.view_subspace if context_quantity is not None and view.subspace else None
        quantity_node = context_constraint_node(em, spec, motion, world_quantities, context_quantity, axis)
    else:
        subspace = spec.view_subspace
        quantity_node = world_constraint_node(em, spec, motion, quantity, axis)
    scalar_kind = constraint_kind(spec)
    em.graph.add((node, RDF.type, CSTR.Constraint))
    em.graph.add((node, RDF.type, constraint_type_iri(scalar_kind)))
    em.graph.add((node, CSTR.quantity, quantity_node))
    em.constraint_quantities.setdefault(spec, quantity_node)
    if view.on is not None:
        path = view.on.path.quantity.resolved
        em.graph.add((node, RDF.type, CSTR.EqualityConstraint))
        path_reference = emit_context_ref_view_node(em, path, subspace, axis)
        em.reference_plans[spec] = ReferencePlan(
            None, path_reference, None, None, path_reference
        )
        em.graph.add((node, CSTR["reference-value"], path_reference))
        em.graph.add((node, GEOM_OP_EXT.path, path_geometry_node(path)))
        emit_constraint_tolerance(em, node, spec, motion, scalar_kind)
        return
    emit_relation = RELATION_EMITTERS.get(type(spec.expr))
    if emit_relation is not None:
        emit_relation(em, node, spec, motion, scalar_kind, subspace, axis)
    emit_constraint_tolerance(em, node, spec, motion, scalar_kind)


def emit_equality_relation(
    em: Emission, node: URIRef, spec: ConstraintSpecification, motion: GuardedMotion, scalar_kind: Any, subspace, axis
) -> None:
    """An equality's reference: the stated one, or the profile or admittance output shaping it."""
    expr = spec.expr
    em.graph.add((node, RDF.type, CSTR.EqualityConstraint))
    stated = emit_context_ref_node(em, expr.reference, motion, f"{spec.name}-ref", scalar_kind)
    reference_quantity = expr.reference.quantity
    if isinstance(reference_quantity, ContextQuantity):
        reference_quantity = reference_quantity.resolved
    if (
        isinstance(reference_quantity, ContextQuantity)
        and axis is None
        and reference_quantity.type in {QuantityType.Pose, ReferenceGeneratorType.Path}
        and subspace in {"position", "orientation"}
    ):
        # naming the pooled relation would state measured == reference
        stated = emit_context_ref_view_node(em, reference_quantity, subspace, None)
    profile_node = admittance_node = None
    profiled = em.profiled_controller_by_spec.get(spec)
    if profiled is not None:
        profile_node, _profile_op = emit_velocity_profile_reference(
            em, profiled, spec, stated, scalar_kind, None
        )
    if isinstance(reference_quantity, ContextQuantity) and reference_quantity.type == ReferenceGeneratorType.Admittance:
        controller = em.controller_by_spec.get(spec)
        if controller is None:
            raise TextXSemanticError(
                f"'{spec.name}' yields to admittance '{reference_quantity.name}' no controller "
                "drives -- the filter runs in a controller of a constraint handler",
                **get_location(spec),
            )
        admittance = reference_quantity.value
        admittance_node = controller.derived_uri(f"{spec.name}-{controller.name}-admit-ref")
        add_quantity(em, admittance_node, scalar_kind)
        op_node = controller.derived_uri(f"admit-{spec.name}-{controller.name}")
        em.graph.add((op_node, RDF.type, ALGO_EXT.Admittance))
        em.graph.add((op_node, RDF.type, CSTR_HDL_EXT.SetpointGenerator))
        em.graph.add((op_node, ALGO_EXT["in"], emit_profile_view_node(em, admittance.force, reference_quantity)))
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


def emit_unilateral_relation(
    em: Emission, node: URIRef, spec: ConstraintSpecification, motion: GuardedMotion, scalar_kind: Any, subspace, axis
) -> None:
    """A greater-than or less-than constraint's threshold."""
    expr = spec.expr
    em.graph.add((node, RDF.type, CSTR.UnilateralConstraint))
    em.graph.add((node, RDF.type, UNILATERAL_TYPES[type(expr)]))
    threshold = emit_context_ref_node(em, expr.threshold, motion, f"{spec.name}-threshold", scalar_kind)
    em.graph.add((node, CSTR.threshold, threshold))


def emit_band_relation(
    em: Emission, node: URIRef, spec: ConstraintSpecification, motion: GuardedMotion, scalar_kind: Any, subspace, axis
) -> None:
    """A bilateral or outside constraint's lower and upper threshold."""
    expr = spec.expr
    em.graph.add((node, RDF.type, BAND_TYPES[type(expr)]))
    lower = emit_context_ref_node(em, expr.lower, motion, f"{spec.name}-lower", scalar_kind)
    upper = emit_context_ref_node(em, expr.upper, motion, f"{spec.name}-upper", scalar_kind)
    em.graph.add((node, CSTR["lower-threshold"], lower))
    em.graph.add((node, CSTR["upper-threshold"], upper))


RELATION_EMITTERS = {
    EqualityConstraint: emit_equality_relation,
    GreaterThanConstraint: emit_unilateral_relation,
    LessThanConstraint: emit_unilateral_relation,
    BilateralConstraint: emit_band_relation,
    OutsideConstraint: emit_band_relation,
}


def emit_constraints(
    em: Emission, motion: GuardedMotion, constraints: list[ConstraintSpecification], world_quantities: dict
) -> None:
    """Each elapsed, along-path, or quantity constraint of a motion, once."""
    seen = set()
    for spec in constraints:
        if spec.uri in seen:
            continue
        seen.add(spec.uri)
        view = spec.view
        if view.elapsed is not None:
            emit_form = emit_elapsed_constraint
        elif view.moving is not None or view.progress is not None:
            emit_form = emit_along_path_constraint
        else:
            emit_form = emit_quantity_constraint
        emit_form(em, URIRef(spec.uri), spec, motion, world_quantities)


def emit_velocity_profile_reference(
    em: Emission,
    controller: ControllerEntry,
    spec: ConstraintSpecification,
    goal_node: URIRef | None,
    scalar_kind: Any,
    profile_quantity: ContextQuantity | None,
) -> tuple[URIRef, URIRef]:
    """A profiled setpoint toward GOAL_NODE (the profile's top speed when None), in the driven quantity's kind.

    Returns the setpoint and the profile op computing it.
    """
    profile_quantity = (profile_quantity if profile_quantity is not None else controller.params.profile.quantity).resolved
    profile = profile_quantity.value
    out_node = controller.derived_uri(f"{spec.name}-{controller.name}-profile-ref")
    add_quantity(em, out_node, scalar_kind)
    op_node = controller.derived_uri(f"profile-{spec.name}-{controller.name}")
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
                profile_quantity.derived_uri(f"{profile_quantity.name}-{suffix}"),
                float(ref.bare.value),
                QUDT_KIND_BY_QUANTITY_TYPE[kind],
                DSL_UNITS[ref.bare.unit].iri,
            )
        else:
            limit_node = emit_context_ref_node(em, ref, profile_quantity, suffix)
        limit_nodes[term] = limit_node
        em.graph.add((op_node, term, limit_node))
    em.graph.add((op_node, ALGO_EXT.target, goal_node or limit_nodes[ALGO_EXT["maximum-velocity"]]))
    if profile.measured_velocity is not None:
        em.graph.add((op_node, ALGO_EXT["in"], emit_profile_view_node(em, profile.measured_velocity, profile_quantity)))
    em.graph.add((op_node, ALGO_EXT.shape, ALGO_EXT[profile.shape]))
    em.graph.add((op_node, ALGO_EXT.out, out_node))
    return out_node, op_node


def duration_node(em: Emission, ref: ContextRef, owner: Any, suffix: str) -> URIRef:
    """A time:Duration: an inline literal, or the declared duration quantity REF names."""
    if ref.bare is not None:
        node = owner.derived_uri(suffix)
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
    return (motion.derived_uri(name), node_type), members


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
        em.constraint_quantities.setdefault(item, status_nodes[item.act])
        reference = URIRef(f"{item.uri}-reference")
        em.graph.add((reference, RDF.value, Literal(item.status_constant)))
        em.reference_plans[item] = ReferencePlan(reference, None, None, None, reference)
        em.graph.add((node, CSTR["reference-value"], reference))


def emit_guarded_motion(em: Emission, motion: GuardedMotion) -> None:
    """The guarded motion: its context members and its when, while and until constraints."""
    motion_node = URIRef(motion.uri)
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
