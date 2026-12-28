# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
# Author: Vamsi Kalagaturu
"""Constraint handlers: their controllers, monitors, error evaluators and perturbations."""

from __future__ import annotations

from typing import Any

from rdf_utils.namespace import NS_MM_QUDT_QTY
from rdflib.namespace import PROV, RDF, RDFS, XSD
from rdflib.term import Literal, URIRef
from textx import get_location, get_parent_of_type
from textx.exceptions import TextXSemanticError

from motion_spec_dsl.classes.constraint_handler import (
    COMMANDED_SUBSPACE_BY_KIND,
    CommandForwardingSolver,
    ConstraintHandler,
    ControllerType,
    SerialChainSolver,
    UntilMonitorRef,
    WhenMonitorRef,
)
from motion_spec_dsl.classes.constraints import (
    ConstraintGroup,
    ConstraintSpecification,
    EqualityConstraint,
    GoalStatusConstraint,
    ViewForm,
    flatten_constraint_items,
)
from motion_spec_dsl.classes.context import (
    ContextQuantity,
    QOpNode,
    QuantityType,
    ReferenceGeneratorType,
    ReferenceValue,
    WorldQuantity,
    WorldQuantityType,
    geo_prop,
    op_tree,
    seen_by_frame,
)
from motion_spec_dsl.classes.motion_spec import ContextDeclReference, GuardedMotion
from motion_spec_dsl.classes.units import DSL_UNITS, QUDT_KIND_BY_QUANTITY_TYPE
from motion_spec_dsl.classes.views import constraint_kind, leaf_gradient
from motion_spec_dsl.rdf.common import alignment_id, constraint_scalar_id
from motion_spec_dsl.rdf.constraints import (
    duration_node,
    section_expression,
    section_expression_type,
)
from motion_spec_dsl.rdf.emission import (
    Emission,
    add_quantity,
    emit_ros_interface,
    emit_scalar_quantity,
)
from motion_spec_dsl.rdf.expressions import emit_context_ref_node
from motion_spec_dsl.rdf.geometry import (
    emit_angle_normalization,
    emit_profile_view_node,
    emit_wrench_coordinate,
    emit_zero_position_coordinate,
)
from motion_spec_dsl.rdf.plans import resolve_constraint_quantity
from motion_spec_dsl.vocab import (
    ALGO_EXT,
    APP,
    CSTR,
    CSTR_EXT,
    CSTR_HDL,
    CSTR_HDL_EXT,
    EL,
    GEOM_COORD,
    GEOM_ENT,
    GEOM_REL,
    KC_STAT,
    QUDT_SCHEMA,
    RBDYN_OP,
    RBDYN_OP_EXT,
    ROS,
    SENSORS,
    SIM,
    SLV,
    TIME,
)

POSE_COMMAND_SUBSPACES = {"pose", "position", "orientation"}
CONTROLLER_TYPES = {
    ControllerType.PID: CSTR_HDL.ProportionalIntegralDerivative,
    ControllerType.Impedance: CSTR_HDL.ImpedanceController,
    ControllerType.FeedForward: CSTR_HDL_EXT.FeedForwardController,
}


def evaluator_id(spec: ConstraintSpecification) -> str:
    """The id of a constraint's monitor evaluator, qualified by motion and section."""
    section = get_parent_of_type("ConstraintSection", spec)
    if section is None:
        return f"eval-{spec.name}"
    return f"eval-{section.parent.name}-{section.kind}-{spec.name}"


def moved_leaves(node, world_quantities: dict) -> list:
    """Every leaf of NODE the motion moves, with the (frame, half) it moves along."""
    if isinstance(node, QOpNode):
        return [moved for operand in node.operands for moved in moved_leaves(operand, world_quantities)]
    gradient = leaf_gradient(node, world_quantities)
    return [] if gradient is None else [(node, gradient)]


def check_divisors(node, spec, location, world_quantities: dict) -> None:
    """Reject a division of SPEC's expression by a term the motion moves."""
    if not isinstance(node, QOpNode):
        return
    if node.op == "divide" and moved_leaves(node.operands[1], world_quantities):
        raise TextXSemanticError(
            f"constraint '{spec.name}' divides by a term the motion moves -- the expression has "
            "no value where that term crosses zero; a monitor accepts it",
            **location,
        )
    for operand in node.operands:
        check_divisors(operand, spec, location, world_quantities)


def error_quantity(em: Emission, spec: ConstraintSpecification, world_quantities: dict) -> tuple[Any, str | None, Any]:
    """A constraint's (world quantity, along-path speed id, scalar kind) its error is measured in.

    The quantity is None for an along-path, context or expression view.
    """
    operand = spec.view.moving or spec.view.progress
    if operand is not None:
        return None, f"{operand.path.quantity.resolved.name}-along-speed", constraint_kind(spec)
    return resolve_constraint_quantity(em, spec, world_quantities), None, constraint_kind(spec)


def emit_saturation(
    em: Emission,
    owner_node: URIRef,
    node: URIRef,
    saturation: Any,
    signal: URIRef,
    owner: Any,
    maximum_role: str = "max",
) -> None:
    """A saturation clamping SIGNAL in place, to a magnitude or to a lower and upper bound."""
    em.graph.add((node, RDF.type, ALGO_EXT.Saturation))
    em.graph.add((node, ALGO_EXT["in"], signal))
    em.graph.add((node, ALGO_EXT.out, signal))
    if saturation.maximum is not None:
        maximum_node = emit_context_ref_node(em, saturation.maximum, owner, maximum_role)
        em.graph.add((node, ALGO_EXT["maximum-absolute-value"], maximum_node))
    else:
        em.graph.add((node, ALGO_EXT["lower-bound"], emit_context_ref_node(em, saturation.lower, owner, "lower")))
        em.graph.add((node, ALGO_EXT["upper-bound"], emit_context_ref_node(em, saturation.upper, owner, "upper")))
    em.graph.add((owner_node, ALGO_EXT.limits, node))


class HandlerState:
    """One handler's emission state, shared by its controller, monitor and perturbation emitters.

    It holds what the handler's motion assembles, the constraints its controllers and monitors
    claim, the solvers its impedance controllers drive, and the error ids its controllers write.
    """

    def __init__(
        self,
        handler: ConstraintHandler,
        motion: GuardedMotion,
        world_quantities: dict,
        shared_specs: set[ConstraintSpecification],
    ) -> None:
        self.handler = handler
        self.motion = motion
        self.world_quantities = world_quantities
        self.shared_specs = shared_specs
        self.handler_node = URIRef(handler.uri)
        self.event_loop_node = URIRef(f"{handler.uri}.event-loop")
        items = [item for section in motion.sections for item in section.constraints]
        self.assembled_constraints = {item.constraint for item in flatten_constraint_items(items)}
        self.assembled_constraints |= {item for item in items if isinstance(item, ConstraintGroup)}
        self.claimed_constraint_uris: set[str] = set()
        self.impedance_solvers: set[SerialChainSolver] = set()
        self.error_id_by_constraint: dict[str, str] = {}

    def error_node(self, em: Emission, spec: ConstraintSpecification) -> URIRef:
        """The error signal a constraint writes, with its quantity.

        A goal status reads its act's status slot and a timing constraint its elapsed clock; any
        other takes the id in `error_id_by_constraint`, so a monitor reads the error a controller already writes.
        """
        # both were minted with the constraint
        if isinstance(spec, GoalStatusConstraint) or spec.view.elapsed is not None:
            return em.constraint_quantities[spec]
        quantity, _along, scalar_kind = error_quantity(em, spec, self.world_quantities)
        error_id = self.error_id_by_constraint.get(spec.uri, f"{evaluator_id(spec)}-err")
        error_node = spec.parent.derived_uri(error_id)
        add_quantity(em, error_node, scalar_kind)
        of_name = geo_prop(quantity.props, "of") if scalar_kind == QuantityType.Pose and quantity is not None else None
        wrt_name = geo_prop(quantity.props, "wrt") if of_name else None
        if of_name and wrt_name:
            seen_by = geo_prop(quantity.props, "as-seen-by") or wrt_name
            em.graph.add((error_node, GEOM_REL.of, URIRef(of_name)))
            em.graph.add((error_node, GEOM_REL["with-respect-to"], URIRef(wrt_name)))
            em.graph.add((error_node, GEOM_COORD["as-seen-by"], URIRef(seen_by)))
        return error_node

    def emit_evaluator(self, em: Emission, spec: ConstraintSpecification) -> URIRef:
        """The evaluator linking a constraint to its error, attached to the handler.

        Returns the error node, minted through `error_node`.
        """
        error_node = self.error_node(em, spec)
        eval_node = spec.parent.derived_uri(evaluator_id(spec))
        em.graph.add((eval_node, RDF.type, CSTR_HDL.ConstraintEvaluator))
        em.graph.add((eval_node, RDF.type, CSTR_HDL.ErrorEvaluator))
        em.graph.add((eval_node, CSTR_HDL.constraint, URIRef(spec.uri)))
        em.graph.add((eval_node, CSTR_HDL.error, error_node))
        em.graph.add((self.handler_node, CSTR_HDL.evaluators, eval_node))
        return error_node


def emit_pid_gains(em: Emission, controller_node: URIRef, params: Any) -> None:
    """A PID's proportional, integral and derivative gains, and its integral decay when it states one."""
    for predicate, gain in (
        (CSTR_HDL["proportional-gain"], params.kp),
        (CSTR_HDL["integral-gain"], params.ki),
        (CSTR_HDL["derivative-gain"], params.kd),
    ):
        if gain is not None:
            em.graph.add((controller_node, predicate, Literal(float(gain), datatype=XSD.double)))
    if params.decay is not None:
        em.graph.add((controller_node, RDF.type, CSTR_HDL.DecayingIntegralTerm))
        em.graph.add((controller_node, CSTR_HDL["decay-rate"], Literal(float(params.decay), datatype=XSD.double)))


def emit_impedance_gains(em: Emission, controller_node: URIRef, params: Any) -> None:
    """An impedance's stiffness, damping and integral gain, one node per joint for gains stated per joint."""
    for predicate, suffix, gain in (
        (CSTR_HDL.stiffness, "stiffness", params.stiffness),
        (CSTR_HDL.damping, "damping", params.damping),
        (CSTR_HDL["integral-gain"], "integral", params.ki),
    ):
        if isinstance(gain, dict):
            for entry, value in gain.items():
                gain_node = URIRef(f"{controller_node}-{suffix}-{entry.joint.name}")
                em.graph.add((gain_node, QUDT_SCHEMA.value, Literal(float(value), datatype=XSD.double)))
                em.graph.add((gain_node, KC_STAT["of-joint"], URIRef(str(entry.joint.uri))))
                em.graph.add((controller_node, predicate, gain_node))
        elif gain is not None:
            gain_node = URIRef(f"{controller_node}-{suffix}")
            em.graph.add((gain_node, QUDT_SCHEMA.value, Literal(float(gain), datatype=XSD.double)))
            em.graph.add((controller_node, predicate, gain_node))


CONTROLLER_GAINS = {
    ControllerType.PID: emit_pid_gains,
    ControllerType.Impedance: emit_impedance_gains,
}


def check_controlled_expression(spec: ConstraintSpecification, controller: Any, world_quantities: dict) -> None:
    """Reject a controlled expression its controller cannot drive along one gradient.

    The expression must not divide by a moved term, must move in one frame and one half, and
    in the half its force or moment command pushes along.
    """
    view_quantity = spec.view.quantity
    if spec.view.expr is not None:
        tree = op_tree(spec.view.expr)
    elif isinstance(view_quantity, ContextQuantity) and isinstance(view_quantity.resolved.value, ReferenceValue):
        tree = op_tree(view_quantity.resolved.value.expr)
    else:
        return
    location = get_location(controller)
    moving_leaves = moved_leaves(tree, world_quantities)
    check_divisors(tree, spec, location, world_quantities)
    frames = {frame for _leaf, (frame, _half) in moving_leaves}
    if len(frames) > 1:
        raise TextXSemanticError(
            f"constraint '{spec.name}' combines terms moving in different frames "
            f"({', '.join(str(frame) for frame in frames)}) -- the gradient is one vector in one frame",
            **location,
        )
    halves = {half for _leaf, (_frame, half) in moving_leaves}
    if len(halves) > 1:
        raise TextXSemanticError(
            f"constraint '{spec.name}' spans the linear and the angular half -- one solver "
            "row carries one of them, so split it into one constraint per half",
            **location,
        )
    command = controller.command
    if (command.is_force_command and halves == {"angular"}) or (command.is_moment_command and halves == {"linear"}):
        raise TextXSemanticError(
            f"controller '{controller.name}' commands a "
            f"{'force' if command.is_force_command else 'moment'} along the "
            f"{next(iter(halves))} half of '{spec.name}' -- a force pushes along a line "
            "and a moment turns about an axis",
            **location,
        )


def check_solver_route(state: HandlerState, controller: Any, solver: Any, location: dict) -> None:
    """Reject a controller its solver cannot take, and record the chains IPK impedances drive.

    IVK takes velocities only; IPK takes one impedance controller per chain, with both
    stiffness and damping.
    """
    if solver is not None and solver.log_only:
        raise TextXSemanticError(
            f"controller '{controller.name}' routes through '{solver.name}', which is log-only -- "
            "route it through the solver commanding the agent, whose inputs a log-only one takes",
            **location,
        )
    command = controller.command
    algorithm = solver.algorithm if isinstance(solver, SerialChainSolver) else None
    if algorithm == "IVK" and (
        controller.type == ControllerType.Impedance
        or controller.command_type in (QuantityType.Force, QuantityType.Torque)
        or command.is_force_command
        or command.is_moment_command
        or command.is_posture_torque_command
    ):
        raise TextXSemanticError(
            f"controller '{controller.name}' routes a force, torque or impedance through "
            f"'{solver.name}' (IVK) -- it takes velocities from pid, feed-forward or admittance",
            **location,
        )
    if algorithm != "IPK":
        return
    if not command.is_joint_impedance_command:
        raise TextXSemanticError(
            f"controller '{controller.name}' routes through '{solver.name}' (IPK) -- it takes "
            "an impedance controller or none",
            **location,
        )
    if solver in state.impedance_solvers:
        raise TextXSemanticError(
            f"handler '{state.handler.name}' routes two impedance controllers through "
            f"'{solver.name}' -- one joint impedance per chain",
            **location,
        )
    state.impedance_solvers.add(solver)
    if controller.params.stiffness is None or controller.params.damping is None:
        raise TextXSemanticError(
            f"impedance controller '{controller.name}' through '{solver.name}' needs both "
            "stiffness and damping",
            **location,
        )


def emit_controller_node(em: Emission, controller: Any, order: int) -> URIRef:
    """A controller's node: its type and gains, command type, order, constraint and measured velocity."""
    controller_node = URIRef(controller.uri)
    command = controller.command
    em.graph.add((controller_node, RDF.type, CSTR_HDL.Controller))
    command_type = controller.command_type
    # an impedance commands a force or a moment, by its constraint's kind; state which
    if command_type is None and (command.is_moment_command or controller.type == ControllerType.Impedance):
        command_type = command.command_type
    if command_type is not None:
        em.graph.add((controller_node, APP["command-type"], Literal(command_type.value)))
    em.graph.add((controller_node, RDF.type, CONTROLLER_TYPES[controller.type]))
    emit_gains = CONTROLLER_GAINS.get(controller.type)
    if emit_gains is not None:
        emit_gains(em, controller_node, controller.params)
    em.graph.add((controller_node, APP.order, Literal(order)))
    em.graph.add((controller_node, CSTR_HDL.constraint, URIRef(controller.params.constraint.constraint.uri)))
    derivative = controller.params.measured_derivative
    if derivative is not None and isinstance(derivative.quantity, WorldQuantity):
        if derivative.axis is not None:
            derivative_node = emit_profile_view_node(em, derivative)
        else:
            derivative_node = URIRef(derivative.quantity.resolved.uri)
        em.graph.add((controller_node, CSTR_HDL["measured-velocity"], derivative_node))
    return controller_node


def emit_controller_limits(em: Emission, controller_node: URIRef, controller: Any) -> None:
    """A controller's integral saturation and error normalization, each when stated. Its output
    saturation clamps the control signals its solver interface states, emitted with them."""
    params = controller.params
    if params.error_normalization is not None:
        emit_angle_normalization(em, controller_node, params.error_normalization, controller, f"err-norm-{controller.name}")
    if params.integral_saturation is not None:
        integral_saturation = params.integral_saturation
        if integral_saturation.axis_bounds or integral_saturation.subspace_bounds or integral_saturation.joint_bounds:
            raise TextXSemanticError(
                f"controller '{controller.name}' bounds its integral state per axis or joint -- the integral "
                "state is one quantity, bounded by one 'max' or one 'lower' and 'upper'",
                **get_location(controller),
            )
        integral = controller.derived_uri(f"integral-state-{controller.name}")
        em.graph.add((integral, RDF.type, QUDT_SCHEMA.Quantity))
        em.graph.add((controller_node, CSTR_HDL_EXT["integral-state"], integral))
        emit_saturation(
            em, controller_node, controller.derived_uri(f"sat-integral-{controller.name}"), params.integral_saturation, integral, controller
        )


def controller_error_id(state: HandlerState, spec: ConstraintSpecification, quantity: Any, along_id: str | None) -> str:
    """The id of the error a controller writes, shared across motions only for a shared constraint."""
    if along_id is not None:
        error_stem = along_id
    elif quantity is None:
        error_stem = evaluator_id(spec)
    # two angles on one pose keep two errors
    elif spec.view_subspace == "alignment":
        error_stem = alignment_id(quantity, spec)
    else:
        error_stem = constraint_scalar_id(quantity, spec)
    return f"{error_stem}-err" if spec in state.shared_specs else f"{error_stem}-err-{state.motion.name}"


def emit_controller_signals(
    em: Emission, state: HandlerState, controller_node: URIRef, controller: Any, quantity: Any, along_id: str | None
) -> None:
    """A controller's link into the handler, with its error and reference signals and its evaluator.

    A controller commanding the axes of a pose equality or path links to the handler only.
    """
    spec = controller.params.constraint.constraint
    command = controller.command
    error_id = controller_error_id(state, spec, quantity, along_id)
    is_feed_forward = controller.type == ControllerType.FeedForward or command.is_joint_impedance_command
    if (
        quantity is not None
        and quantity.type == WorldQuantityType.Pose
        and spec.view_subspace in POSE_COMMAND_SUBSPACES
        and spec.view.axis is None
        and command.controlled_axes
        and (isinstance(spec.expr, EqualityConstraint) or spec.view.on is not None)
        and spec.view_form not in (ViewForm.DistanceBetween, ViewForm.Norm)
    ):
        em.graph.add((state.handler_node, CSTR_HDL.controllers, controller_node))
        return
    if not is_feed_forward:
        em.graph.add((controller_node, CSTR_HDL["error-signal"], spec.parent.derived_uri(error_id)))
    if is_feed_forward and isinstance(spec.expr, EqualityConstraint) and spec.expr.reference.quantity is not None:
        reference = em.generated_references.get(spec) or URIRef(spec.expr.reference.quantity.uri)
        em.graph.add((controller_node, CSTR_HDL_EXT["reference-signal"], reference))
    em.graph.add((state.handler_node, CSTR_HDL.controllers, controller_node))
    if not is_feed_forward or isinstance(spec.expr, EqualityConstraint):
        state.error_id_by_constraint[spec.uri] = error_id
        state.emit_evaluator(em, spec)


def emit_controller(em: Emission, state: HandlerState, item: Any, order: int) -> None:
    """A handler's controller, checked against its constraint, command and solver, then emitted."""
    controller = item.resolved
    spec = controller.params.constraint.constraint
    if spec.disabled:
        return
    location = get_location(item)
    if spec not in state.assembled_constraints:
        raise TextXSemanticError(
            f"controller '{item.name}' drives '{controller.params.constraint}' -- "
            f"motion '{state.motion.name}' of handler '{state.handler.name}' does not assemble it",
            **location,
        )
    if spec.view_form == ViewForm.DistanceBetween and controller.type != ControllerType.FeedForward:
        raise TextXSemanticError(
            f"controller '{controller.name}' drives '{spec.name}', a distance between two poses -- "
            "a distance has no direction to push along; drive `norm of <pose>.position` instead, "
            "with the pose of the moving point wrt the reference",
            **location,
        )
    if spec.view.moving is not None and controller.type != ControllerType.PID:
        raise TextXSemanticError(
            f"controller '{controller.name}' drives '{spec.name}', a motion along a path with a "
            "profile -- only a pid controller follows the profile's speed",
            **location,
        )
    reference = spec.expr.reference.quantity if isinstance(spec.expr, EqualityConstraint) else None
    if (
        controller.type == ControllerType.Impedance
        and isinstance(reference, ContextQuantity)
        and reference.resolved.type == ReferenceGeneratorType.Admittance
    ):
        raise TextXSemanticError(
            f"impedance controller '{controller.name}' drives '{spec.name}' to the admittance "
            f"reference '{reference.name}' -- an admittance reference is a velocity for a pid or "
            "feed-forward controller",
            **location,
        )
    normed = spec.view.quantity if spec.view_form == ViewForm.Norm else None
    is_speed = isinstance(normed, WorldQuantity) and normed.type == WorldQuantityType.VelocityTwist
    if (
        isinstance(normed, WorldQuantity)
        and normed.type == WorldQuantityType.Pose
        and spec.view.norm.across is None
        and spec.drives_to_zero
    ):
        raise TextXSemanticError(
            f"controller '{controller.name}' drives '{spec.name}', a distance, to zero, where the "
            "direction it pushes along is undefined -- drive the position itself "
            "(`<pose>.position`) to reach the point",
            **location,
        )
    if is_speed and controller.type != ControllerType.FeedForward and str(spec.view.subspace) == "angvel":
        raise TextXSemanticError(
            f"controller '{controller.name}' drives '{spec.name}', an angular speed -- nothing "
            "computes the angular velocity along a direction; drive its axis components "
            f"`<{normed.name}>.angvel.<x|y|z>` instead",
            **location,
        )
    if is_speed and controller.type != ControllerType.FeedForward and (
        controller.direction is None or spec.view.norm.across is not None
    ):
        raise TextXSemanticError(
            f"controller '{controller.name}' drives '{spec.name}', a speed, which has no direction "
            "to command -- state the direction on the controller with `along <direction>` (and "
            f"take the norm across nothing), or drive the axis components `<{normed.name}>.linvel.<x|y|z>`",
            **location,
        )
    if controller.direction is not None and not is_speed and not controller.command.is_force_command:
        raise TextXSemanticError(
            f"controller '{controller.name}' states `along` but drives '{spec.name}', which is no "
            "speed -- only a force controller or a controller of `norm of <twist>.linvel` reads it",
            **location,
        )
    state.claimed_constraint_uris.add(spec.uri)
    quantity, along_id, _scalar_kind = error_quantity(em, spec, state.world_quantities)
    command = controller.command
    if (
        COMMANDED_SUBSPACE_BY_KIND.get(constraint_kind(spec)) == "linear"
        and controller.command_type == QuantityType.Torque
    ):
        raise TextXSemanticError(
            f"controller '{controller.name}' commands a moment on the linear subspace of "
            f"'{spec.name}' -- a linear constraint commands a force ('as force')",
            **location,
        )
    check_controlled_expression(spec, controller, state.world_quantities)
    has_per_joint_gains = isinstance(controller.params.stiffness, dict) or isinstance(controller.params.damping, dict)
    if has_per_joint_gains and not command.is_joint_impedance_command:
        raise TextXSemanticError(
            f"controller '{controller.name}' states gains per joint -- only an impedance "
            "through 'ipk' acts on joints",
            **location,
        )
    controller_node = emit_controller_node(em, controller, order)
    solver = item.runs_on
    commandable = [
        entry.resolved.name
        for entry in state.handler.solvers
        if isinstance(entry.resolved, (SerialChainSolver, CommandForwardingSolver)) and not entry.resolved.log_only
    ]
    if solver is None and commandable:
        raise TextXSemanticError(
            f"controller '{controller.name}' names no solver, and handler "
            f"'{state.handler.name}' runs {', '.join(commandable)} -- name the one it runs on",
            **location,
        )
    check_solver_route(state, controller, solver, location)
    if solver is not None:
        solver_node = em.solver_nodes[(state.handler, solver)]
        em.graph.add((controller_node, CSTR_HDL_EXT.solver, solver_node))
    emit_controller_limits(em, controller_node, controller)
    emit_controller_signals(em, state, controller_node, controller, quantity, along_id)


def emit_monitor_signal(em: Emission, state: HandlerState, monitor: Any, monitor_node: URIRef) -> None:
    """A monitor's signal on the handler's event loop: an edge-triggered event or a level-triggered flag.

    An edge-triggered monitor also carries its fallback motion and debounce duration when stated.
    """
    event_loop_node = state.event_loop_node
    if monitor.trigger is None:
        if monitor.flag:
            signal_node = URIRef(f"{monitor.uri}.{monitor.flag}")
            em.graph.add((signal_node, RDF.type, EL.Flag))
            em.graph.add((event_loop_node, EL["has-flag"], signal_node))
            em.graph.add((monitor_node, RDF.type, CSTR_HDL.LevelTriggeredMonitor))
            em.graph.add((monitor_node, CSTR_HDL.flag, signal_node))
        return
    signal_node = URIRef(monitor.event.uri)
    em.graph.add((signal_node, RDF.type, EL.Event))
    em.graph.add((event_loop_node, EL["has-event"], signal_node))
    em.graph.add((event_loop_node, RDF.type, EL.EventLoop))
    em.graph.add((monitor_node, RDF.type, CSTR_HDL.EdgeTriggeredMonitor))
    em.graph.add((monitor_node, CSTR_HDL.event, signal_node))
    em.graph.add((monitor_node, CSTR_HDL["event-queue"], event_loop_node))
    if monitor.fallback is not None:
        fallback = URIRef(monitor.fallback.uri)
        em.graph.add((monitor_node, CSTR_HDL_EXT["fallback-motion"], fallback))
    if monitor.debounce_duration is not None:
        debounce = URIRef(f"{monitor.uri}.debounce")
        emit_scalar_quantity(
            em, debounce, monitor.debounce_duration, NS_MM_QUDT_QTY["Time"], DSL_UNITS[monitor.debounce_unit].iri
        )
        em.graph.add((monitor_node, CSTR_HDL_EXT["debounce-duration"], debounce))


def emit_monitor_answer(em: Emission, monitor: Any, monitor_node: URIRef, guards: list[URIRef]) -> None:
    """The ROS action a monitor answers: its outcome, gated by GUARDS when satisfied, and its field rows."""
    block, action = monitor.result_action
    answer_node = URIRef(f"{monitor.uri}.answer")
    em.graph.add((monitor_node, RDFS.member, answer_node))
    emit_ros_interface(em, answer_node, ROS.Action, action.server)
    outcome = URIRef(f"{answer_node}.outcome")
    em.graph.add((answer_node, RDFS.member, outcome))
    em.graph.add((outcome, RDF.value, Literal(f"STATUS_{action.outcome.upper()}")))
    for condition in guards if block.state == "satisfied" else []:
        em.graph.add((outcome, CSTR_EXT["has-constraint"], condition))
    for row_index, (path, value) in enumerate(action.assignments):
        row = URIRef(f"{answer_node}.f{row_index}")
        em.graph.add((answer_node, RDFS.member, row))
        em.graph.add((row, ROS["field-path"], Literal(path)))
        em.graph.add((row, RDF.value, Literal(value)))


def emit_monitor_topic(em: Emission, monitor: Any, monitor_node: URIRef, guards: list[URIRef]) -> None:
    """The ROS topic a monitor announces its events on, or publishes its rows and rate on."""
    if monitor.occurrence_topic is not None:
        emit_ros_interface(em, monitor_node, ROS.Topic, monitor.occurrence_topic)
        for event in monitor.announced_events:
            em.graph.add((monitor_node, RDFS.member, URIRef(event.uri)))
        return
    if monitor.topic is None:
        return
    emit_ros_interface(em, monitor_node, ROS.Topic, monitor.topic)
    rows = []
    for block, action in monitor.publish_actions:
        if action.rate is not None:
            rate = URIRef(f"{monitor.uri}.rate")
            emit_scalar_quantity(
                em, rate, float(action.rate.value), NS_MM_QUDT_QTY["Frequency"], DSL_UNITS[action.rate.unit].iri
            )
            em.graph.add((monitor_node, SENSORS["update-rate"], rate))
        conditions = guards if block.state == "satisfied" else []
        rows += [(path, value, conditions) for path, value in action.assignments]
    for row_index, (path, value, conditions) in enumerate(rows):
        row = URIRef(f"{monitor.uri}.f{row_index}")
        em.graph.add((monitor_node, RDFS.member, row))
        em.graph.add((row, ROS["field-path"], Literal(path)))
        em.graph.add((row, RDF.value, Literal(value)))
        for condition in conditions:
            em.graph.add((row, CSTR_EXT["has-constraint"], condition))


def emit_monitor(em: Emission, state: HandlerState, monitor: Any) -> None:
    """A handler's monitor over one constraint, a group, a motion's until or when section, or a
    field of a subscribed message.

    A section or group monitor is guarded by its expression or group; a monitor over single
    constraints by each of them. A message monitor is guarded by an equality constraint, written
    like a goal status: its quantity is derived from the topic and names the field, and its
    reference value is the value the field must equal. A goal monitor is guarded the same way: its
    quantity is the served action's goal status, and its reference value the status of a taken goal.
    """
    error_node = None
    message = monitor.message
    if monitor.goal is not None or message is not None:
        if message is not None:
            quantity = URIRef(f"{monitor.uri}.field")
            em.graph.add((quantity, PROV.wasDerivedFrom, URIRef(message.topic.uri)))
            em.graph.add((quantity, ROS["field-path"], Literal(message.field_path)))
            match = message.value
            expected = URIRef(match.iri) if match.iri is not None else Literal(match.text)
        else:
            violated = next((block for block in monitor.states if block.state == "violated"), None)
            if violated is not None:
                raise TextXSemanticError(
                    f"goal monitor '{monitor.name}' authors a 'violated' block -- a goal is taken once, "
                    "so only 'satisfied' happens",
                    **get_location(violated),
                )
            quantity = URIRef(f"{monitor.goal.server.uri}.status")
            # the server accepts with ACCEPT_AND_EXECUTE
            expected = Literal("STATUS_EXECUTING")
        condition = URIRef(f"{monitor.uri}.condition")
        reference = URIRef(f"{monitor.uri}.reference")
        em.graph.add((condition, RDF.type, CSTR.Constraint))
        em.graph.add((condition, RDF.type, CSTR.EqualityConstraint))
        em.graph.add((condition, CSTR.quantity, quantity))
        em.graph.add((condition, CSTR["reference-value"], reference))
        em.graph.add((reference, RDF.value, expected))
        guards = [condition]
    else:
        target = monitor.constraint
        if isinstance(target, (UntilMonitorRef, WhenMonitorRef)):
            section = target.motion.when if isinstance(target, WhenMonitorRef) else target.motion.until
            items = flatten_constraint_items(section.constraints)
            expression, _members = section_expression(target.motion, section)
            guard = expression[0] if expression is not None else None
        elif isinstance(target.constraint, ConstraintGroup):
            items = target.constraint.constraints
            guard = URIRef(target.constraint.uri)
        elif target.constraint.disabled:
            return
        else:
            items = [target.constraint]
            guard = None
        specs = [item.constraint for item in items if not item.constraint.disabled]
        guards = [guard] if guard is not None else [URIRef(spec.uri) for spec in specs]
        state.claimed_constraint_uris.update(spec.uri for spec in specs)
        errors = [state.emit_evaluator(em, spec) for spec in specs]
        if len(errors) == 1:
            error_node = errors[0]
        else:
            error_node = URIRef(f"{monitor.uri}.error")
            add_quantity(em, error_node, QuantityType.Vector)
    monitor_node = URIRef(monitor.uri)
    emit_monitor_signal(em, state, monitor, monitor_node)
    em.graph.add((monitor_node, RDF.type, CSTR_HDL.Monitor))
    if error_node is not None:
        em.graph.add((monitor_node, CSTR_HDL.error, error_node))
    for guard in guards:
        em.graph.add((monitor_node, CSTR_HDL.constraint, guard))
    if monitor.result_action is not None:
        emit_monitor_answer(em, monitor, monitor_node, guards)
    emit_monitor_topic(em, monitor, monitor_node, guards)
    em.graph.add((state.handler_node, CSTR_HDL.monitors, monitor_node))


def check_monitor_coverage(state: HandlerState) -> None:
    """Reject a handler leaving an until or when constraint unmonitored, unless a section monitor covers it."""
    handler = state.handler
    targets = [
        monitor.constraint.constraint
        for monitor in handler.monitors
        if monitor.constraint is not None and not isinstance(monitor.constraint, (UntilMonitorRef, WhenMonitorRef))
    ]
    until_items = [item.constraint for item in flatten_constraint_items(state.motion.until.constraints)]
    if until_items and not any(isinstance(monitor.constraint, UntilMonitorRef) for monitor in handler.monitors):
        monitored = {target for target in targets if not isinstance(target, ConstraintGroup)}
        monitored |= {
            item.constraint for target in targets if isinstance(target, ConstraintGroup) for item in target.constraints
        }
        missing = [item.name for item in until_items if item not in monitored]
        if missing:
            raise TextXSemanticError(
                f"handler '{handler.name}' leaves until constraints unmonitored: {', '.join(missing)}",
                **get_location(handler),
            )
    if any(isinstance(monitor.constraint, WhenMonitorRef) for monitor in handler.monitors):
        return
    for item in flatten_constraint_items(state.motion.when.constraints):
        if item.constraint not in targets:
            raise TextXSemanticError(
                f"handler '{handler.name}' leaves when constraint '{item.constraint.name}' unmonitored",
                **get_location(item.constraint),
            )


def emit_perturbation_wrench(em: Emission, perturbation: Any) -> URIRef:
    """The wrench a perturbation applies: its force and moment parts, summed when it states both."""
    directions = [
        ref.quantity.resolved
        for ref in (perturbation.force_direction, perturbation.moment_direction)
        if ref is not None
    ]
    frames = {seen_by_frame(direction) for direction in directions}
    if len(frames) > 1:
        raise TextXSemanticError(
            f"perturbation '{perturbation.name}' states its force and moment directions in "
            f"different frames ({', '.join(frames)}); its wrench has one frame",
            **get_location(perturbation),
        )
    direction = directions[0]
    as_seen_by = URIRef(seen_by_frame(direction))
    point_node = perturbation.derived_uri(f"point-{perturbation.name}")
    position_node = perturbation.derived_uri(f"position-{perturbation.name}")
    emit_zero_position_coordinate(em, position_node, point_node, as_seen_by)
    parts = []
    if perturbation.force is not None:
        parts.append(
            ("force", perturbation.force, perturbation.force_direction, RBDYN_OP.WrenchFromPositionDirectionAndMagnitude, RBDYN_OP.magnitude)
        )
    if perturbation.moment is not None:
        parts.append(
            ("moment", perturbation.moment, perturbation.moment_direction, RBDYN_OP_EXT.WrenchFromDirectionAndMoment, RBDYN_OP_EXT.moment)
        )
    wrench_nodes = []
    for kind, magnitude, part_direction, op_type, magnitude_predicate in parts:
        wrench_node = perturbation.derived_uri(f"wrench-{kind}-{perturbation.name}")
        emit_wrench_coordinate(em, wrench_node, point_node, as_seen_by)
        op_node = perturbation.derived_uri(f"compute-wrench-{kind}-{perturbation.name}")
        em.graph.add((op_node, RDF.type, op_type))
        magnitude_node = (
            URIRef(magnitude.quantity.resolved.uri)
            if magnitude.quantity is not None
            else emit_context_ref_node(
                em,
                magnitude,
                perturbation,
                f"{kind}-magnitude-{perturbation.name}",
                QuantityType.Force if kind == "force" else QuantityType.Torque,
            )
        )
        em.graph.add((op_node, magnitude_predicate, magnitude_node))
        em.graph.add((op_node, RBDYN_OP.direction, URIRef(part_direction.quantity.resolved.uri)))
        if kind == "force":
            em.graph.add((op_node, RBDYN_OP.position, position_node))
        em.graph.add((op_node, RBDYN_OP.wrench, wrench_node))
        wrench_nodes.append(wrench_node)
    if len(wrench_nodes) == 1:
        return wrench_nodes[0]
    wrench = perturbation.derived_uri(f"wrench-{perturbation.name}")
    emit_wrench_coordinate(em, wrench, point_node, as_seen_by)
    add_node = perturbation.derived_uri(f"add-wrench-{perturbation.name}")
    em.graph.add((add_node, RDF.type, RBDYN_OP.AddWrench))
    em.graph.add((add_node, RBDYN_OP.in1, wrench_nodes[0]))
    em.graph.add((add_node, RBDYN_OP.in2, wrench_nodes[1]))
    em.graph.add((add_node, RBDYN_OP.out, wrench))
    return wrench


def emit_perturbation(em: Emission, state: HandlerState, perturbation: Any) -> None:
    """A handler's perturbation: the wrench it applies to a body, its window, and the constraints gating it."""
    expected_kinds = [
        (perturbation.force, QuantityType.Force, "force magnitude"),
        (perturbation.moment, QuantityType.Torque, "torque magnitude"),
        (perturbation.duration, QuantityType.Duration, "window"),
    ]
    for ref, expected_kind, role in expected_kinds:
        quantity = ref.quantity.resolved if ref is not None and ref.quantity is not None else None
        if isinstance(quantity, ContextQuantity) and quantity.type != expected_kind:
            raise TextXSemanticError(
                f"perturbation '{perturbation.name}' names '{quantity.name}' "
                f"({quantity.type}) as its {role} -- it must be a {expected_kind}",
                **get_location(perturbation),
            )
        if (
            ref is not None
            and ref.bare is not None
            and QUDT_KIND_BY_QUANTITY_TYPE[expected_kind] not in DSL_UNITS[ref.bare.unit].kinds
        ):
            raise TextXSemanticError(
                f"perturbation '{perturbation.name}' states its {role} in '{ref.bare.unit}' -- "
                f"it must be a {expected_kind}",
                **get_location(ref),
            )
    node = URIRef(perturbation.uri)
    em.graph.add((node, RDF.type, SIM.Perturbation))
    em.graph.add((node, PROV.wasDerivedFrom, state.handler_node))
    body_node = URIRef(str(perturbation.body.uri))
    em.graph.add((body_node, RDF.type, GEOM_ENT.SimplicialComplex))
    em.graph.add((node, SLV["attached-to"], body_node))
    if state.handler.runs_in is not None:
        em.graph.add((node, CSTR_HDL_EXT["runs-in-state"], URIRef(state.handler.runs_in.uri)))
    em.graph.add((node, SLV.force, emit_perturbation_wrench(em, perturbation)))
    if perturbation.duration is not None:
        em.graph.add(
            (node, TIME.hasDuration, duration_node(em, perturbation.duration, perturbation, f"duration-{perturbation.name}"))
        )
    members = [item.constraint for item in perturbation.gate if not item.constraint.disabled]
    for spec in members:
        state.emit_evaluator(em, spec)
    node_type = section_expression_type(perturbation.gate_logic, len(members))
    gate_node = node
    if node_type is not None:
        gate_node = perturbation.derived_uri(f"when-{perturbation.name}")
        em.graph.add((gate_node, RDF.type, node_type))
        em.graph.add((node, CSTR_EXT["has-constraint"], gate_node))
    for spec in members:
        em.graph.add((gate_node, CSTR_EXT["has-constraint"], URIRef(spec.uri)))


def check_gate_names(em: Emission, motion: GuardedMotion) -> None:
    """Reject a perturbation gate condition named like a constraint of its motion or another gate's,
    in whichever of the motion's handlers.

    Both name their threshold and reference nodes under the motion, by constraint name.
    """
    named = {
        item.constraint.name: item.constraint
        for section in motion.sections
        for item in flatten_constraint_items(section.constraints)
    }
    for handler in em.handlers:
        if handler.motion is not motion:
            continue
        for perturbation in handler.perturbations:
            for item in perturbation.gate:
                spec = item.constraint
                if named.setdefault(spec.name, spec) is not spec:
                    raise TextXSemanticError(
                        f"perturbation '{perturbation.name}' gates on a condition named '{spec.name}', "
                        f"which another gate or a constraint of motion '{motion.name}' is already "
                        "named -- rename one",
                        **get_location(item),
                    )


def emit_constraint_handler(
    em: Emission,
    handler: ConstraintHandler,
    motion: GuardedMotion,
    world_quantities: dict,
    shared_specs: set[ConstraintSpecification],
    handler_order: int,
) -> None:
    """A handler: its controllers, monitors, evaluators, event loop and perturbations."""
    for ctx in handler.context:
        ctx = ctx.ref if isinstance(ctx, ContextDeclReference) else ctx
        if ctx.name not in ("world", "spec"):
            raise TextXSemanticError(
                f"handler '{handler.name}' declares a '{ctx.name}' context -- a handler adds "
                "world and spec quantities only",
                **get_location(handler),
            )
    if motion.while_.constraints and not (handler.controllers or handler.monitors):
        raise TextXSemanticError(
            f"handler '{handler.name}' has neither controllers nor monitors -- motion "
            f"'{motion.name}' holds while constraints",
            **get_location(handler),
        )
    check_gate_names(em, motion)
    state = HandlerState(handler, motion, world_quantities, shared_specs)
    em.graph.add((state.handler_node, RDF.type, CSTR_HDL.ConstraintHandler))
    em.graph.add((state.handler_node, APP.order, Literal(handler_order)))
    em.graph.add((state.handler_node, CSTR_HDL.motion, URIRef(motion.uri)))
    if handler.runs_in is not None:
        em.graph.add((state.handler_node, CSTR_HDL_EXT["runs-in-state"], URIRef(handler.runs_in.uri)))
    for order, item in enumerate(handler.controllers):
        emit_controller(em, state, item, order)
    for monitor in handler.monitors:
        emit_monitor(em, state, monitor)
    check_monitor_coverage(state)
    for item in flatten_constraint_items(motion.while_.constraints):
        if not (item.constraint.disabled or item.constraint.uri in state.claimed_constraint_uris):
            state.emit_evaluator(em, item.constraint)
    for perturbation in handler.perturbations:
        emit_perturbation(em, state, perturbation)
