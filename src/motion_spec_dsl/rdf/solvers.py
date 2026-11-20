# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
# Author: Vamsi Kalagaturu
"""A handler's solvers, their motion drivers, and the command wrenches controllers feed them."""

from __future__ import annotations

from typing import Any

from rdf_utils.namespace import NS_MM_QUDT_UNIT as QUDT_UNIT
from rdflib.namespace import PROV, RDF, XSD
from rdflib.term import Literal, URIRef
from textx import get_location
from textx.exceptions import TextXSemanticError

from motion_spec_dsl.classes.constraint_handler import (
    CommandForwardingSolver,
    ConstraintHandler,
    ControllerEntry,
    ControllerType,
    MobilePlatformSolver,
)
from motion_spec_dsl.classes.constraints import (
    ConstraintSpecification,
    ViewForm,
)
from motion_spec_dsl.classes.context import (
    JOINT_SCALAR_TYPES,
    ContextQuantity,
    QuantityType,
    WorldQuantityType,
    geo_prop,
    scalar_type,
    seen_by_frame,
)
from motion_spec_dsl.classes.motion_spec import GuardedMotion
from motion_spec_dsl.classes.units import DSL_UNITS
from motion_spec_dsl.rdf.common import AXIS_VECTORS, gradient_scalar_id
from motion_spec_dsl.rdf.emission import Emission, add_quantity, declared_uri, owned_uri
from motion_spec_dsl.rdf.expressions import emit_context_ref_node
from motion_spec_dsl.rdf.geometry import (
    emit_direction_coordinate,
    emit_pose_to_direction,
    emit_wrench_coordinate,
    emit_zero_position_coordinate,
)
from motion_spec_dsl.rdf.handlers import emit_saturation, error_quantity
from motion_spec_dsl.rdf.plans import resolve_constraint_quantity
from motion_spec_dsl.vocab import (
    AGN,
    CSTR_HDL,
    CSTR_HDL_EXT,
    GEOM_COORD,
    GEOM_ENT,
    KC_OP,
    KC_OP_EXT,
    KC_STAT,
    QUDT_QKIND,
    QUDT_SCHEMA,
    RBDYN_OP,
    RBDYN_OP_EXT,
    SLV,
    SLV_EXT,
)

MOBILE_PLATFORM_ALGORITHM_RDF = {
    "VelocityComposition": (SLV.VelocityCompositionSolver, SLV.velocity),
    "VelocityDistribution": (SLV_EXT.VelocityDistributionSolver, SLV.velocity),
    "ForceDistribution": (SLV.ForceDistributionSolver, SLV.force),
    "ForceComposition": (SLV_EXT.ForceCompositionSolver, SLV.force),
}
SERIAL_CHAIN_ALGORITHM_RDF = {
    "ACHD": SLV.AccelerationConstrainedHybridDynamicsAlgorithm,
    "RNE": SLV.RecursiveNewtonEulerAlgorithm,
    "FPK": KC_OP.ForwardPositionKinematics,
    "FVK": KC_OP_EXT.ForwardVelocityKinematics,
    "IPK": KC_OP_EXT.InversePositionKinematics,
    "IVK": KC_OP_EXT.InverseVelocityKinematics,
}


def emit_force_command_wrench(
    em: Emission,
    controller: ControllerEntry,
    spec: ConstraintSpecification,
    quantity: Any,
    motion: GuardedMotion,
) -> URIRef:
    """A force controller's command wrench, from its control signal along an axis or a runtime direction."""
    signal = declared_uri(f"force-{controller.name}", controller)
    add_quantity(em, signal, QuantityType.Force)
    em.graph.add((URIRef(controller.uri), CSTR_HDL["control-signal"], signal))
    axis = str(spec.view.axis) if spec.view.axis is not None else None
    constraint_quantity = em.constraint_quantities[spec]
    expression_plan = em.expression_plans.get(constraint_quantity)
    if expression_plan is not None:
        as_seen_by, direction_node, point_node = expression_plan.frame, expression_plan.gradient, expression_plan.frame
    else:
        as_seen_by = owned_uri(em, seen_by_frame(quantity), quantity)
        direction_node = declared_uri(f"direction-{controller.name}", controller)
        if quantity.type == WorldQuantityType.Pose and spec.view_subspace == "distance" and axis is None:
            emit_pose_to_direction(em, direction_node, constraint_quantity, as_seen_by, motion, controller.name)
        elif axis is not None:
            emit_direction_coordinate(em, direction_node, as_seen_by, AXIS_VECTORS[axis])
        else:
            gradient = gradient_scalar_id(quantity, spec)
            if gradient is None:
                raise TextXSemanticError(
                    f"force controller '{controller.name}' has no line of action -- it needs an axis or a distance",
                    **get_location(controller),
                )
            direction_node = owned_uri(em, gradient, motion)
        of_name = geo_prop(quantity.props, "of")
        point_node = owned_uri(em, of_name, quantity) if of_name is not None else as_seen_by
    position_node = declared_uri(f"position-force-{controller.name}", controller)
    emit_zero_position_coordinate(em, position_node, point_node, as_seen_by)
    is_commanded_wrench = (
        quantity is not None
        and quantity.type == WorldQuantityType.Wrench
        and geo_prop(quantity.props, "ft-sensor") is None
        and geo_prop(quantity.props, "estimated-from") is None
    )
    if is_commanded_wrench:
        wrench_node = URIRef(quantity.uri)
    else:
        wrench_node = declared_uri(f"wrench-force-{controller.name}", controller)
        emit_wrench_coordinate(em, wrench_node, point_node, as_seen_by)
    op_node = declared_uri(f"compute-wrench-force-{controller.name}", controller)
    em.graph.add((op_node, RDF.type, RBDYN_OP.WrenchFromPositionDirectionAndMagnitude))
    em.graph.add((op_node, RBDYN_OP.magnitude, signal))
    em.graph.add((op_node, RBDYN_OP.direction, direction_node))
    em.graph.add((op_node, RBDYN_OP.position, position_node))
    em.graph.add((op_node, RBDYN_OP.wrench, wrench_node))
    return wrench_node


def emit_moment_command_wrench(
    em: Emission,
    controller: ControllerEntry,
    spec: ConstraintSpecification,
    quantity: Any,
    command,
    handler: ConstraintHandler,
    motion: GuardedMotion,
) -> URIRef:
    """A moment controller's command wrench: one couple per commanded angular axis, summed.

    A view with no named axis, or a cone, is one couple along its expression's runtime gradient.
    A couple is reference-point independent, so no position enters the ops.
    """
    expression_plan = em.expression_plans.get(em.constraint_quantities[spec])
    if expression_plan is not None:
        as_seen_by = expression_plan.frame
    else:
        as_seen_by = owned_uri(em, seen_by_frame(quantity), quantity)
    axes = [axis for _subspace, axis in command.controlled_axes if axis is not None]
    if expression_plan is not None or (spec.view_form == ViewForm.Alignment and not spec.alignment_is_pointwise):
        axes = []
    position_node = declared_uri(f"position-moment-{controller.name}", controller)
    emit_zero_position_coordinate(em, position_node, as_seen_by, as_seen_by)
    couples = []
    if not axes:
        if expression_plan is not None:
            gradient = expression_plan.gradient
        else:
            gradient_id = gradient_scalar_id(quantity, spec)
            if gradient_id is None:
                raise TextXSemanticError(
                    f"moment controller '{controller.name}' has no axis of action -- it needs an axis or an angle",
                    **get_location(controller),
                )
            gradient = owned_uri(em, gradient_id, motion)
        couples.append((controller.name, gradient, owned_uri(em, f"moment-{controller.name}", handler)))
    for axis in axes:
        direction_node = declared_uri(f"direction-moment-{controller.name}-ang-{axis}", controller)
        emit_direction_coordinate(em, direction_node, as_seen_by, AXIS_VECTORS[axis])
        signal_name = f"moment-{controller.name}-ang-{axis}" if len(axes) > 1 else f"moment-{controller.name}"
        couples.append((f"{controller.name}-ang-{axis}", direction_node, owned_uri(em, signal_name, handler)))
    wrench_nodes = []
    for stem, direction_node, signal in couples:
        add_quantity(em, signal, QuantityType.Torque)
        em.graph.add((URIRef(controller.uri), CSTR_HDL["control-signal"], signal))
        wrench_node = declared_uri(f"wrench-moment-{stem}", controller)
        emit_wrench_coordinate(em, wrench_node, as_seen_by, as_seen_by)
        op_node = declared_uri(f"compute-wrench-moment-{stem}", controller)
        em.graph.add((op_node, RDF.type, RBDYN_OP_EXT.WrenchFromDirectionAndMoment))
        em.graph.add((op_node, RBDYN_OP_EXT.moment, signal))
        em.graph.add((op_node, RBDYN_OP.direction, direction_node))
        em.graph.add((op_node, RBDYN_OP.wrench, wrench_node))
        wrench_nodes.append(wrench_node)
    total = wrench_nodes[0]
    for index, addend in enumerate(wrench_nodes[1:], start=1):
        sum_node = declared_uri(f"wrench-moment-{controller.name}-sum-{index}", controller)
        emit_wrench_coordinate(em, sum_node, as_seen_by, as_seen_by)
        add_node = declared_uri(f"add-wrench-{controller.name}-{index}", controller)
        em.graph.add((add_node, RDF.type, RBDYN_OP.AddWrench))
        em.graph.add((add_node, RBDYN_OP.in1, total))
        em.graph.add((add_node, RBDYN_OP.in2, addend))
        em.graph.add((add_node, RBDYN_OP.out, sum_node))
        total = sum_node
    return total


def emit_cartesian_force_spec(em: Emission, controller: ControllerEntry, wrench_node: URIRef, driver_node: URIRef) -> None:
    """A commanded wrench as the driver's Cartesian force specification on the `apply at` body."""
    spec_node = declared_uri(f"spec-{controller.name}", controller)
    em.graph.add((spec_node, RDF.type, SLV.CartesianForceSpecification))
    em.graph.add((spec_node, PROV.wasDerivedFrom, URIRef(controller.uri)))
    em.graph.add((spec_node, SLV.force, wrench_node))
    if controller.apply_at is not None:
        body_node = URIRef(str(controller.apply_at.uri))
        em.graph.add((body_node, RDF.type, GEOM_ENT.SimplicialComplex))
        em.graph.add((spec_node, SLV["attached-to"], body_node))
    em.graph.add((driver_node, SLV["cartesian-force"], spec_node))


def emit_solver_interfaces(
    em: Emission,
    handler: ConstraintHandler,
    motion: GuardedMotion,
    solver: Any,
    solver_node: URIRef,
    driver_node: URIRef,
    world_quantities: dict,
) -> None:
    """What each controller routed to SOLVER feeds it: a forwarded command, a wrench, or a joint force."""
    for item in handler.controllers:
        if item.runs_on is not solver:
            continue
        controller = item.resolved
        spec = controller.params.constraint.constraint
        quantity, along_id, _scalar_kind = error_quantity(em, spec, world_quantities)
        subspace = None if quantity is None and along_id is None else spec.view_subspace
        axis = str(spec.view.axis) if spec.view.axis is not None else None
        command = controller.command
        if solver.algorithm == "CommandForwarding" and controller.type == ControllerType.FeedForward:
            signal = declared_uri(f"cmd-{controller.name}", controller)
            add_quantity(em, signal, scalar_type(quantity, subspace, axis) if quantity else QuantityType.FreeVector)
            em.graph.add((solver_node, SLV.output, signal))
            continue
        if command.is_force_command:
            wrench_node = emit_force_command_wrench(em, controller, spec, quantity, motion)
            emit_cartesian_force_spec(em, controller, wrench_node, driver_node)
        elif command.is_moment_command:
            wrench_node = emit_moment_command_wrench(em, controller, spec, quantity, command, handler, motion)
            emit_cartesian_force_spec(em, controller, wrench_node, driver_node)
        # ACHD: feed-forward torque; RNE: added to its torque
        if (
            solver.algorithm in {"ACHD", "RNE"}
            and command.is_posture_torque_command
            and quantity is not None
            and quantity.type in JOINT_SCALAR_TYPES
        ):
            emit_joint_force_spec(em, handler, controller, quantity, solver_node, driver_node)


def emit_joint_force_spec(
    em: Emission, handler: ConstraintHandler, controller: ControllerEntry, quantity: Any, solver_node: URIRef, driver_node: URIRef
) -> None:
    """A posture controller's torque as the driver's joint force specification on QUANTITY's joint."""
    torque_node = owned_uri(em, f"tau-{controller.name}", handler)
    em.graph.add((URIRef(controller.uri), CSTR_HDL["control-signal"], torque_node))
    for rdf_type in (QUDT_SCHEMA.Quantity, KC_STAT.JointReference, KC_STAT.JointForce, KC_STAT.JointForceCoordinate):
        em.graph.add((torque_node, RDF.type, rdf_type))
    em.graph.add((torque_node, QUDT_SCHEMA.hasQuantityKind, QUDT_QKIND.Torque))
    em.graph.add((torque_node, QUDT_SCHEMA.unit, QUDT_UNIT["N-M"]))
    joint = geo_prop(quantity.props, "joint")
    if joint is None:
        raise TextXSemanticError(
            f"'{quantity.name}' states no 'joint' -- controller '{controller.name}' commands a torque at it",
            **get_location(quantity),
        )
    joint_node = owned_uri(em, joint, quantity)
    em.graph.add((torque_node, KC_STAT["of-joint"], joint_node))
    spec_node = declared_uri(f"jf-spec-{controller.name}", controller)
    em.graph.add((spec_node, RDF.type, SLV.JointForceSpecification))
    em.graph.add((spec_node, PROV.wasDerivedFrom, URIRef(controller.uri)))
    em.graph.add((spec_node, SLV.force, torque_node))
    em.graph.add((solver_node, SLV.output, URIRef(quantity.uri)))
    em.graph.add((spec_node, SLV["attached-to"], joint_node))
    em.graph.add((driver_node, SLV["joint-force"], spec_node))


def emit_mobile_platform_solver(
    em: Emission,
    handler: ConstraintHandler,
    motion: GuardedMotion,
    solver: MobilePlatformSolver,
    solver_node: URIRef,
    world_quantities: dict,
) -> None:
    """A mobile-platform solver; a force distribution also drives the command wrenches routed to it."""
    em.graph.add((solver_node, SLV.configuration, Literal(solver.configuration)))
    rdf_class, predicate = MOBILE_PLATFORM_ALGORITHM_RDF[solver.algorithm]
    em.graph.add((solver_node, RDF.type, rdf_class))
    if solver.quantity.quantity is not None:
        em.graph.add((solver_node, predicate, URIRef(solver.quantity.quantity.uri)))
    if solver.algorithm != "ForceDistribution":
        return
    driver_node = owned_uri(em, f"driver-{solver.name}-{handler.name}", handler)
    em.graph.add((driver_node, RDF.type, SLV.MotionDrivers))
    em.graph.add((driver_node, PROV.wasDerivedFrom, URIRef(handler.uri)))
    em.graph.add((solver_node, SLV["motion-drivers"], driver_node))
    for item in handler.controllers:
        if item.runs_on is not solver:
            continue
        controller = item.resolved
        spec = controller.params.constraint.constraint
        command = controller.command
        if command.is_moment_command:
            quantity = resolve_constraint_quantity(em, spec, world_quantities)
            wrench_node = emit_moment_command_wrench(em, controller, spec, quantity, command, handler, motion)
        elif command.is_force_command:
            quantity = resolve_constraint_quantity(em, spec, world_quantities)
            context_quantity = spec.view.quantity
            if quantity is None and isinstance(context_quantity, ContextQuantity) and context_quantity.resolved.props is not None:
                quantity = context_quantity.resolved
            wrench_node = emit_force_command_wrench(em, controller, spec, quantity, motion)
        else:
            continue
        emit_cartesian_force_spec(em, controller, wrench_node, driver_node)


def emit_serial_chain_solver(em: Emission, handler: ConstraintHandler, solver: Any, solver_node: URIRef) -> None:
    """A serial-chain dynamics or kinematics solver: its algorithm, gravity and torque output limits."""
    em.graph.add((solver_node, RDF.type, SLV.SolverWithInputAndOutput))
    em.graph.add((solver_node, SLV.solver, SERIAL_CHAIN_ALGORITHM_RDF[solver.algorithm]))
    gravity = solver.gravity_value
    if gravity is not None and gravity.ref is not None:
        em.graph.add((solver_node, SLV.gravity, URIRef(gravity.ref.quantity.uri)))
    elif gravity is not None:
        gravity_node = owned_uri(em, f"gravity-value-{solver.name}", handler)
        add_quantity(em, gravity_node, QuantityType.FreeVector)
        em.graph.add((gravity_node, RDF.type, GEOM_COORD.VectorXYZ))
        for label, element in zip(("x", "y", "z"), gravity.coords.values):
            if element.ref is not None:
                component = emit_context_ref_node(em, element.ref, handler, f"gravity-{label}")
            else:
                component = Literal(float(element.value), datatype=XSD.double)
            em.graph.add((gravity_node, GEOM_COORD[label], component))
        em.graph.set((gravity_node, QUDT_SCHEMA.unit, DSL_UNITS[gravity.unit].iri))
        em.graph.add((solver_node, SLV.gravity, gravity_node))
    for entry in solver.limits.entries if solver.limits is not None else []:
        signal = owned_uri(em, f"torque-output-{solver.name}", handler)
        add_quantity(em, signal, QuantityType.Torque)
        emit_saturation(
            em, solver_node, owned_uri(em, f"sat-{entry.target}-{solver.name}", handler), entry.saturation, signal, solver
        )


def emit_solvers(em: Emission, handler: ConstraintHandler, motion: GuardedMotion, world_quantities: dict) -> None:
    """A handler's solvers by mechanism: serial-chain dynamics or kinematics, mobile platform, or forwarding."""
    solvers = [item.resolved for item in handler.solvers]
    for solver in solvers:
        solver_node = owned_uri(em, f"{solver.name}-{handler.name}", handler)
        em.graph.add((URIRef(handler.uri), CSTR_HDL_EXT["runs-solver"], solver_node))
        em.graph.add((solver_node, AGN["of-agent"], URIRef(solver.agent.uri)))
        if isinstance(solver, MobilePlatformSolver):
            emit_mobile_platform_solver(em, handler, motion, solver, solver_node, world_quantities)
            continue
        driver_stem = f"{solver.name}-{handler.name}" if len(solvers) > 1 else handler.name
        driver_node = owned_uri(em, f"driver-{driver_stem}", handler)
        em.graph.add((driver_node, RDF.type, SLV.MotionDrivers))
        em.graph.add((driver_node, PROV.wasDerivedFrom, URIRef(handler.uri)))
        if isinstance(solver, CommandForwardingSolver):
            em.graph.add((solver_node, RDF.type, SLV_EXT.CommandForwardingSolver))
        else:
            emit_serial_chain_solver(em, handler, solver, solver_node)
        em.graph.add((solver_node, SLV["motion-drivers"], driver_node))
        emit_solver_interfaces(em, handler, motion, solver, solver_node, driver_node, world_quantities)
