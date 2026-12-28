# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
# Author: Vamsi Kalagaturu
"""A handler's solvers, their motion drivers, and the command wrenches controllers feed them."""

from __future__ import annotations

from typing import Any, NamedTuple

from rdf_utils.namespace import NS_MM_QUDT_UNIT as QUDT_UNIT
from rdflib.collection import Collection
from rdflib.namespace import PROV, RDF, XSD, split_uri
from rdflib.term import Literal, URIRef
from textx import get_location
from textx.exceptions import TextXSemanticError

from motion_spec_dsl.classes.constraint_handler import (
    COMMANDED_SUBSPACE_BY_KIND,
    CommandForwardingSolver,
    ConstraintHandler,
    ControllerEntry,
    ControllerType,
    MobilePlatformSolver,
    SerialChainSolver,
)
from motion_spec_dsl.classes.constraints import (
    ConstraintSpecification,
    ViewForm,
)
from motion_spec_dsl.classes.context import (
    ContextQuantity,
    QuantityType,
    SubSpace,
    WorldQuantity,
    WorldQuantityType,
    geo_prop,
    scalar_type,
    seen_by_frame,
)
from motion_spec_dsl.classes.coordinates import const_value
from motion_spec_dsl.classes.motion_spec import GuardedMotion
from motion_spec_dsl.classes.views import constraint_kind
from motion_spec_dsl.rdf.common import AXIS_VECTORS
from motion_spec_dsl.rdf.emission import Emission, add_quantity
from motion_spec_dsl.rdf.geometry import (
    emit_direction_coordinate,
    emit_wrench_coordinate,
    emit_zero_position_coordinate,
)
from motion_spec_dsl.rdf.handlers import emit_saturation, error_quantity
from motion_spec_dsl.rdf.plans import resolve_constraint_quantity
from motion_spec_dsl.vocab import (
    AGN,
    ALGO_EXT,
    CSTR,
    CSTR_HDL,
    CSTR_HDL_EXT,
    GEOM_COORD,
    GEOM_ENT,
    GEOM_EXT,
    GEOM_OP,
    GEOM_OP_EXT,
    KC_OP,
    KC_OP_EXT,
    KC_STAT,
    MAP,
    MAP_EXT,
    MOT,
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

# the inverse velocity types an `ivk` method composes on its solver node
VELOCITY_IK_METHODS = {
    "pinv": (SLV_EXT.PseudoInverse, SLV_EXT.SingularValueDecomposition),
    "nso": (
        SLV_EXT.PseudoInverse,
        SLV_EXT.SingularValueDecomposition,
        SLV_EXT.NullSpaceProjection,
        SLV_EXT.JointPostureOptimization,
    ),
    "wdls": (
        SLV_EXT.WeightedLeastSquares,
        SLV_EXT.DampedLeastSquares,
        SLV_EXT.SingularValueDecomposition,
    ),
}
# the type a stated setting adds to the solver node
VELOCITY_IK_SETTING_TYPES = {
    "singular-value-threshold": SLV_EXT.SingularValueTruncation,
    "max-iterations": SLV_EXT.IterationLimited,
}
# (settings the method takes, settings it needs): nso's constructor takes its target and weights
VELOCITY_IK_SETTINGS = {
    "pinv": ({"singular-value-threshold", "max-iterations"}, set()),
    "nso": (
        {"singular-value-threshold", "max-iterations", "target", "weights", "gain"},
        {"target", "weights"},
    ),
    "wdls": (
        {
            "singular-value-threshold",
            "max-iterations",
            "damping-factor",
            "task-space-weights",
            "joint-space-weights",
        },
        set(),
    ),
}


def emit_force_command_wrench(
    em: Emission,
    controller: ControllerEntry,
    spec: ConstraintSpecification,
    quantity: Any,
) -> URIRef:
    """A force controller's command wrench, from its control signal along an axis or a runtime direction.

    Raises:
        TextXSemanticError: the controller drives a `distance between`, which states no line of
            action and no point a force acts at.
    """
    if spec.view_form == ViewForm.DistanceBetween:
        raise TextXSemanticError(
            f"force controller '{controller.name}' drives '{spec.name}', a distance between two "
            "poses -- a distance is a magnitude: it states neither the line a force acts along "
            "nor the point it acts at; drive `norm of <pose>.position` instead, with the pose of "
            "the moving point wrt the reference",
            **get_location(controller),
        )
    signal = controller.derived_uri(f"force-{controller.name}")
    add_quantity(em, signal, QuantityType.Force)
    em.graph.add((URIRef(controller.uri), CSTR_HDL["control-signal"], signal))
    axis = str(spec.view.axis) if spec.view.axis is not None else None
    constraint_quantity = em.constraint_quantities[spec]
    expression_plan = em.expression_plans.get(constraint_quantity)
    if expression_plan is not None:
        as_seen_by, direction_node = expression_plan.frame, expression_plan.gradient
        point_node = em.scene_frames[str(expression_plan.frame)].origin_uri
    else:
        as_seen_by = URIRef(seen_by_frame(quantity))
        direction_node = controller.derived_uri(f"direction-{controller.name}")
        if controller.direction is not None and axis is not None:
            raise TextXSemanticError(
                f"force controller '{controller.name}' states both an axis and 'along' -- a force "
                "has one line of action",
                **get_location(controller),
            )
        if controller.direction is not None:
            direction = controller.direction.quantity.resolved
            if seen_by_frame(direction) != str(as_seen_by):
                raise TextXSemanticError(
                    f"force controller '{controller.name}' pushes along '{direction.name}', seen by "
                    f"{seen_by_frame(direction)}, but its force is seen by {as_seen_by} -- state "
                    "the direction in the force's frame",
                    **get_location(controller),
                )
            direction_node = URIRef(direction.uri)
        elif axis is not None:
            emit_direction_coordinate(em, direction_node, as_seen_by, AXIS_VECTORS[axis])
        else:
            if spec not in em.gradient_nodes:
                raise TextXSemanticError(
                    f"force controller '{controller.name}' has no line of action -- it needs an "
                    "axis or 'along <direction>'",
                    **get_location(controller),
                )
            direction_node = em.gradient_nodes[spec]
        of_name = geo_prop(quantity.props, "of")
        if of_name is None:
            raise TextXSemanticError(
                f"force controller '{controller.name}' drives '{quantity.name}', which states no "
                "'of' -- a force is applied at a point",
                **get_location(controller),
            )
        point_node = em.scene_frames[str(of_name)].origin_uri
    position_node = controller.derived_uri(f"position-force-{controller.name}")
    emit_zero_position_coordinate(em, position_node, point_node, as_seen_by)
    is_commanded_wrench = (
        quantity is not None
        and quantity.type == WorldQuantityType.Wrench
        and any(str(pair.key) == "commanded" for pair in quantity.props.pairs)
    )
    if is_commanded_wrench:
        wrench_node = URIRef(quantity.uri)
    else:
        wrench_node = controller.derived_uri(f"wrench-force-{controller.name}")
        emit_wrench_coordinate(em, wrench_node, point_node, as_seen_by)
    op_node = controller.derived_uri(f"compute-wrench-force-{controller.name}")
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
) -> URIRef:
    """A moment controller's command wrench: one couple per commanded angular axis, summed.

    A view with no named axis, or a cone, is one couple along its expression's runtime gradient.
    A couple is reference-point independent, so no position enters the ops.
    """
    expression_plan = em.expression_plans.get(em.constraint_quantities[spec])
    if expression_plan is not None:
        as_seen_by = expression_plan.frame
    else:
        as_seen_by = URIRef(seen_by_frame(quantity))
    axes = [axis for _subspace, axis in command.controlled_axes if axis is not None]
    if expression_plan is not None or (spec.view_form == ViewForm.Alignment and not spec.alignment_is_pointwise):
        axes = []
    couples = []
    if not axes:
        if expression_plan is not None:
            gradient = expression_plan.gradient
        else:
            if spec not in em.gradient_nodes:
                raise TextXSemanticError(
                    f"moment controller '{controller.name}' has no axis of action -- it needs an axis or an angle",
                    **get_location(controller),
                )
            gradient = em.gradient_nodes[spec]
        couples.append((controller.name, gradient, handler.derived_uri(f"moment-{controller.name}")))
    for axis in axes:
        direction_node = controller.derived_uri(f"direction-moment-{controller.name}-ang-{axis}")
        emit_direction_coordinate(em, direction_node, as_seen_by, AXIS_VECTORS[axis])
        signal_name = f"moment-{controller.name}-ang-{axis}" if len(axes) > 1 else f"moment-{controller.name}"
        couples.append((f"{controller.name}-ang-{axis}", direction_node, handler.derived_uri(signal_name)))
    wrench_nodes = []
    for stem, direction_node, signal in couples:
        add_quantity(em, signal, QuantityType.Torque)
        em.graph.add((URIRef(controller.uri), CSTR_HDL["control-signal"], signal))
        wrench_node = controller.derived_uri(f"wrench-moment-{stem}")
        emit_wrench_coordinate(em, wrench_node, em.scene_frames[str(as_seen_by)].origin_uri, as_seen_by)
        op_node = controller.derived_uri(f"compute-wrench-moment-{stem}")
        em.graph.add((op_node, RDF.type, RBDYN_OP_EXT.WrenchFromDirectionAndMoment))
        em.graph.add((op_node, RBDYN_OP_EXT.moment, signal))
        em.graph.add((op_node, RBDYN_OP.direction, direction_node))
        em.graph.add((op_node, RBDYN_OP.wrench, wrench_node))
        wrench_nodes.append(wrench_node)
    total = wrench_nodes[0]
    for index, addend in enumerate(wrench_nodes[1:], start=1):
        sum_node = controller.derived_uri(f"wrench-moment-{controller.name}-sum-{index}")
        emit_wrench_coordinate(em, sum_node, em.scene_frames[str(as_seen_by)].origin_uri, as_seen_by)
        add_node = controller.derived_uri(f"add-wrench-{controller.name}-{index}")
        em.graph.add((add_node, RDF.type, RBDYN_OP.AddWrench))
        em.graph.add((add_node, RBDYN_OP.in1, total))
        em.graph.add((add_node, RBDYN_OP.in2, addend))
        em.graph.add((add_node, RBDYN_OP.out, sum_node))
        total = sum_node
    return total


def emit_cartesian_force_spec(em: Emission, controller: ControllerEntry, wrench_node: URIRef, driver_node: URIRef) -> None:
    """A commanded wrench as the driver's Cartesian force specification on the `apply at` body."""
    spec_node = controller.derived_uri(f"spec-{controller.name}")
    em.graph.add((spec_node, RDF.type, SLV.CartesianForceSpecification))
    em.graph.add((spec_node, PROV.wasDerivedFrom, URIRef(controller.uri)))
    em.graph.add((spec_node, SLV.force, wrench_node))
    if controller.apply_at is not None:
        body_node = URIRef(str(controller.apply_at.uri))
        em.graph.add((body_node, RDF.type, GEOM_ENT.SimplicialComplex))
        em.graph.add((spec_node, SLV["attached-to"], body_node))
    em.graph.add((driver_node, SLV["cartesian-force"], spec_node))


class AxisConstraintForm(NamedTuple):
    """How a solver takes per-axis commands: the specification and member classes, the member's
    payload property, and each subspace's term and payload type."""

    specification: URIRef
    member_types: tuple
    direction_member_types: tuple
    payload: URIRef
    subspaces: dict
    payload_types: dict


class DrivenAxis(NamedTuple):
    """One direction a controller drives: a frame axis, or a direction recomputed every cycle, a
    path's named by its term and a gradient unnamed."""

    subspace: str
    axis: str | None
    direction: URIRef | None


ACCELERATION_CONSTRAINT_FORM = AxisConstraintForm(
    SLV.AccelerationConstraintSpecification,
    (SLV.AccelerationConstraint, SLV.AxisAligned),
    (SLV.AccelerationConstraint, SLV_EXT.DirectionAligned),
    SLV["acceleration-energy"],
    {"linear": SLV["linear-acceleration"], "angular": SLV["angular-acceleration"]},
    {"linear": QuantityType.AccelerationEnergy, "angular": QuantityType.AccelerationEnergy},
)

# along a unit direction an acceleration energy is the acceleration there, which RNE resolves
AXIS_CONSTRAINT_FORMS = {
    "ACHD": ACCELERATION_CONSTRAINT_FORM,
    "RNE": ACCELERATION_CONSTRAINT_FORM,
    "IVK": AxisConstraintForm(
        SLV_EXT.VelocityConstraintSpecification,
        (SLV.AxisAligned,),
        (SLV_EXT.DirectionAligned,),
        SLV.velocity,
        {"linear": MAP["linear-velocity"], "angular": MAP["angular-velocity"]},
        {"linear": QuantityType.LinearVelocity, "angular": QuantityType.AngularVelocity},
    ),
}
# IPK is not one: it takes its target from the motion's pose constraints
CONTROLLER_DRIVEN_ALGORITHMS = {*AXIS_CONSTRAINT_FORMS, "ForceDistribution", "CommandForwarding"}


def emit_axis_constraint_spec(
    em: Emission, controller: ControllerEntry, quantity: Any, driver_node: URIRef, form: AxisConstraintForm
) -> None:
    """The constraints a controller's command puts on its solver, one member per driven axis, each
    member's payload the controller's control signal for that axis.

    A member is aligned with a frame axis, or acts along a direction recomputed every cycle: the
    path's tangent or normals for a path follower, the gradient of the constrained quantity
    otherwise.
    """
    command = controller.command
    constraint = command.constraint
    expression_plan = em.expression_plans.get(em.constraint_quantities.get(constraint))
    gradient = em.gradient_nodes.get(constraint)
    if gradient is None and expression_plan is not None:
        gradient = expression_plan.gradient
    followed = constraint.view.moving or constraint.view.on
    path_terms = ()
    if constraint.view.moving is not None:
        path_terms = ("tangent",)
    elif constraint.view.on is not None and constraint.view.subspace == SubSpace.Position:
        path_terms = ("normal-a", "normal-b")
    if path_terms:
        _parameter, _speed, directions = em.followed_paths[followed.path.quantity.resolved]
        axes = tuple(DrivenAxis("linear", term, directions[term]) for term in path_terms)
    elif gradient is not None:
        axes = (DrivenAxis(COMMANDED_SUBSPACE_BY_KIND[constraint_kind(constraint)], None, gradient),)
    elif command.controlled_axes:
        axes = tuple(DrivenAxis(subspace, axis, None) for subspace, axis in command.controlled_axes)
    else:
        return
    spec_node = controller.derived_uri(f"constraints-{controller.name}")
    em.graph.add((spec_node, RDF.type, form.specification))
    em.graph.add((spec_node, PROV.wasDerivedFrom, URIRef(controller.uri)))
    attached = quantity if constraint.view.moving is None else constraint.view.moving.moved
    attached_to = geo_prop(attached.props, "of") if isinstance(attached, WorldQuantity) else None
    if attached_to is None and expression_plan is not None:
        attached_to = expression_plan.frame
    if attached_to is not None:
        em.graph.add((spec_node, SLV["attached-to"], URIRef(attached_to)))
    em.graph.add((driver_node, SLV["acceleration-constraint"], spec_node))
    for subspace, axis, direction in axes:
        stem = f"{subspace}-{axis if direction is None else split_uri(direction)[1]}-{controller.name}"
        member = controller.derived_uri(f"constraint-{stem}")
        em.graph.add((member, SLV.subspace, form.subspaces[subspace]))
        if direction is None:
            for member_type in form.member_types:
                em.graph.add((member, RDF.type, member_type))
            em.graph.add((member, SLV.axis, SLV[str(axis)]))
        else:
            for member_type in form.direction_member_types:
                em.graph.add((member, RDF.type, member_type))
            em.graph.add((member, GEOM_EXT.direction, direction))
        signal = controller.derived_uri(f"signal-{stem}")
        add_quantity(em, signal, form.payload_types[subspace])
        em.signal_axes[signal] = (subspace, None if axis is None else str(axis))
        em.graph.add((member, form.payload, signal))
        em.graph.add((spec_node, SLV.constraints, member))
        em.graph.add((URIRef(controller.uri), CSTR_HDL["control-signal"], signal))


def emit_pose_constraint_spec(
    em: Emission,
    handler: ConstraintHandler,
    motion: GuardedMotion,
    solver: Any,
    driver_node: URIRef,
    world_quantities: dict,
) -> None:
    """What an IPK solver solves for: the reference pose a world pose's `.position` and
    `.orientation` are both held equal to, the pair its joint impedance drives one of or, without
    one, the pair no controller drives.

    Raises:
        TextXSemanticError: not exactly one such pair.
    """
    graph = em.graph
    parts: dict[tuple, dict] = {}
    for constraint in graph.objects(URIRef(motion.uri), MOT["while"]):
        view = graph.value(constraint, CSTR.quantity)
        reference = graph.value(constraint, CSTR["reference-value"])
        subspace = graph.value(view, MAP.subspace)
        measured = graph.value(view, MAP.superobject)
        if (
            (constraint, RDF.type, CSTR.EqualityConstraint) in graph
            and subspace in (MAP_EXT.position, MAP_EXT.orientation)
            and graph.value(view, MAP.axis) is None
            and measured is not None
            and (measured, RDF.type, GEOM_COORD.PoseCoordinate) in graph
            and graph.value(reference, MAP.subspace) == subspace
            and (target := graph.value(reference, MAP.superobject)) is not None
        ):
            parts.setdefault((measured, target), {})[subspace] = constraint
    pairs = {key: set(pair.values()) for key, pair in parts.items() if len(pair) == 2}
    controllers = [item.resolved for item in handler.controllers]
    impedances = [
        controller
        for controller in controllers
        if controller.runs_on is solver and controller.command.is_joint_impedance_command
    ]
    driven = {graph.value(URIRef(controller.uri), CSTR_HDL.constraint) for controller in impedances or controllers}
    candidates = [key for key, pair in pairs.items() if bool(pair & driven) == bool(impedances)]
    if len(candidates) != 1:
        raise TextXSemanticError(
            f"IPK solver '{solver.name}' finds {len(candidates)} pose targets in handler "
            f"'{handler.name}' -- it solves for exactly one",
            **get_location(handler),
        )
    measured, target = candidates[0]
    tip = next(
        (
            geo_prop(quantity.props, "of")
            for quantity in world_quantities.values()
            if URIRef(quantity.uri) == measured and quantity.props is not None
        ),
        None,
    )
    if tip is None:
        raise TextXSemanticError(
            f"IPK solver '{solver.name}' solves for a pose in handler '{handler.name}' that is no "
            "world pose stating 'of' -- inverse kinematics solves for a frame of the chain",
            **get_location(handler),
        )
    spec_node = handler.derived_uri(f"pose-constraint-{solver.name}-{handler.name}")
    em.graph.add((spec_node, RDF.type, SLV_EXT.PoseConstraintSpecification))
    em.graph.add((spec_node, PROV.wasDerivedFrom, URIRef(handler.uri)))
    em.graph.add((spec_node, SLV["attached-to"], URIRef(tip)))
    em.graph.add((spec_node, SLV.constraints, target))
    em.graph.add((driver_node, SLV["acceleration-constraint"], spec_node))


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
            signal = controller.derived_uri(f"cmd-{controller.name}")
            add_quantity(em, signal, scalar_type(quantity, subspace, axis) if quantity else QuantityType.Vector)
            em.graph.add((solver_node, SLV.output, signal))
            em.graph.add((URIRef(controller.uri), CSTR_HDL["control-signal"], signal))
            continue
        if command.is_force_command:
            wrench_node = emit_force_command_wrench(em, controller, spec, quantity)
            emit_cartesian_force_spec(em, controller, wrench_node, driver_node)
        elif command.is_moment_command:
            wrench_node = emit_moment_command_wrench(em, controller, spec, quantity, command, handler)
            emit_cartesian_force_spec(em, controller, wrench_node, driver_node)
        # ACHD: feed-forward torque; RNE: added to its torque
        if solver.algorithm in {"ACHD", "RNE"} and command.is_posture_torque_command:
            joint = geo_prop(quantity.props, "joint")
            if joint is None:
                raise TextXSemanticError(
                    f"'{quantity.name}' states no 'joint' -- controller '{controller.name}' commands a torque at it",
                    **get_location(quantity),
                )
            em.graph.add((solver_node, SLV.output, URIRef(quantity.uri)))
            emit_joint_force_spec(
                em,
                controller,
                handler.derived_uri(f"tau-{controller.name}"),
                URIRef(joint),
                controller.derived_uri(f"jf-spec-{controller.name}"),
                driver_node,
            )
        if solver.algorithm in AXIS_CONSTRAINT_FORMS and not (
            command.is_force_command
            or command.is_moment_command
            or command.is_posture_torque_command
            or command.is_joint_impedance_command
        ):
            emit_axis_constraint_spec(em, controller, quantity, driver_node, AXIS_CONSTRAINT_FORMS[solver.algorithm])
        if command.is_joint_impedance_command:
            stiffness, damping = controller.params.stiffness, controller.params.damping
            joints = {entry.joint.uri: entry.joint for entry in stiffness} if isinstance(stiffness, dict) else {}
            if not joints or (
                damping is not None
                and (not isinstance(damping, dict) or {entry.joint.uri for entry in damping} != set(joints))
            ):
                raise TextXSemanticError(
                    f"joint impedance '{controller.name}' does not name its joints -- an impedance "
                    "through 'ipk' commands each joint it names, so its stiffness, and its damping "
                    "when stated, name the same joints",
                    **get_location(controller),
                )
            for joint in joints.values():
                emit_joint_force_spec(
                    em,
                    controller,
                    controller.derived_uri(f"tau-{joint.name}"),
                    URIRef(str(joint.uri)),
                    controller.derived_uri(f"jf-spec-{joint.name}"),
                    driver_node,
                )
    if solver.algorithm == "RNE":
        members = [
            member
            for specification in em.graph.objects(driver_node, SLV["acceleration-constraint"])
            for member in em.graph.objects(specification, SLV.constraints)
        ]
        driven = {
            (
                em.graph.value(member, SLV.subspace),
                em.graph.value(member, SLV.axis) or em.graph.value(member, GEOM_EXT.direction),
            )
            for member in members
        }
        frame_axes = [SLV[axis] for axis in "xyz"]
        rotations = {(SLV["angular-acceleration"], axis) for axis in frame_axes}
        # a path's tangent and two normals are orthogonal, so they span the translations too
        translations = [frame_axes, *(directions.values() for _, _, directions in em.followed_paths.values())]
        if members and (
            len(members) != 6
            or not any(
                driven == rotations | {(SLV["linear-acceleration"], direction) for direction in directions}
                for directions in translations
            )
        ):
            raise TextXSemanticError(
                f"RNE solver '{solver.name}' in handler '{handler.name}' is driven along "
                f"{len(members)} directions -- inverse dynamics takes the whole acceleration, so "
                "its controllers constrain the three rotations and either linear x, y and z or a "
                "path's tangent and both normals, each once",
                **get_location(handler),
            )
    if solver.algorithm == "IPK":
        emit_pose_constraint_spec(em, handler, motion, solver, driver_node, world_quantities)


def emit_joint_force_spec(
    em: Emission,
    controller: ControllerEntry,
    torque_node: URIRef,
    joint_node: URIRef,
    spec_node: URIRef,
    driver_node: URIRef,
) -> None:
    """A controller's torque at one joint as the driver's joint force specification there."""
    em.graph.add((URIRef(controller.uri), CSTR_HDL["control-signal"], torque_node))
    for rdf_type in (QUDT_SCHEMA.Quantity, KC_STAT.JointReference, KC_STAT.JointForce, KC_STAT.JointForceCoordinate):
        em.graph.add((torque_node, RDF.type, rdf_type))
    em.graph.add((torque_node, QUDT_SCHEMA.hasQuantityKind, QUDT_QKIND.Torque))
    em.graph.add((torque_node, QUDT_SCHEMA.unit, QUDT_UNIT["N-M"]))
    em.graph.add((torque_node, KC_STAT["of-joint"], joint_node))
    em.graph.add((spec_node, RDF.type, SLV.JointForceSpecification))
    em.graph.add((spec_node, PROV.wasDerivedFrom, URIRef(controller.uri)))
    em.graph.add((spec_node, SLV.force, torque_node))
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
    driver_node = handler.derived_uri(f"driver-{solver.name}-{handler.name}")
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
            wrench_node = emit_moment_command_wrench(em, controller, spec, quantity, command, handler)
        elif command.is_force_command:
            quantity = resolve_constraint_quantity(em, spec, world_quantities)
            context_quantity = spec.view.quantity
            if quantity is None and isinstance(context_quantity, ContextQuantity) and context_quantity.resolved.props is not None:
                quantity = context_quantity.resolved
            wrench_node = emit_force_command_wrench(em, controller, spec, quantity)
        else:
            # closes on a platform component: its scalar is summed into the platform wrench
            signal = controller.derived_uri(f"signal-{controller.name}")
            add_quantity(em, signal, command.command_type)
            em.graph.add((URIRef(controller.uri), CSTR_HDL["control-signal"], signal))
            continue
        emit_cartesian_force_spec(em, controller, wrench_node, driver_node)


def emit_velocity_ik(em: Emission, solver: Any, solver_node: URIRef) -> None:
    """An inverse velocity solver typed by the method it composes, and the settings it states.

    Raises:
        TextXSemanticError: a setting the method does not take, one stated twice, a method's
            required setting missing, or task-space weights that are not six.
    """
    velocity_ik = solver.velocity_ik
    method = velocity_ik.method
    em.graph.add((solver_node, SLV.solver, KC_OP_EXT.InverseVelocityKinematics))
    em.graph.add((solver_node, RDF.type, SLV_EXT.InverseVelocitySolver))
    for method_type in VELOCITY_IK_METHODS[method]:
        em.graph.add((solver_node, RDF.type, method_type))
    keys = [setting.key for setting in velocity_ik.settings]
    allowed, required = VELOCITY_IK_SETTINGS[method]
    if len(set(keys)) != len(keys) or not set(keys) <= allowed or not required <= set(keys):
        raise TextXSemanticError(
            f"solver '{solver.name}' states {', '.join(keys) or 'no settings'} for 'ivk {method}', "
            f"which takes {', '.join(sorted(allowed)) or 'none'}"
            f"{', requires ' + ', '.join(sorted(required)) if required else ''}, each once",
            **get_location(velocity_ik),
        )
    for setting in velocity_ik.settings:
        predicate = SLV_EXT[setting.key]
        node = URIRef(f"{solver_node}-{setting.key}")
        if setting.key in VELOCITY_IK_SETTING_TYPES:
            em.graph.add((solver_node, RDF.type, VELOCITY_IK_SETTING_TYPES[setting.key]))
        if setting.key == "max-iterations":
            em.graph.add((solver_node, predicate, Literal(int(const_value(setting.value)), datatype=XSD.integer)))
        elif setting.key == "task-space-weights":
            if len(setting.weights) != 6:
                raise TextXSemanticError(
                    f"solver '{solver.name}' states {len(setting.weights)} task-space weights "
                    "-- one per task axis, linear x, y, z then angular x, y, z",
                    **get_location(setting),
                )
            Collection(em.graph, node, [Literal(const_value(weight), datatype=XSD.double) for weight in setting.weights])
            em.graph.add((solver_node, predicate, node))
        elif setting.joints:
            for entry in setting.joints:
                joint_node = URIRef(f"{node}-{entry.joint.name}")
                em.graph.add((joint_node, QUDT_SCHEMA.value, Literal(const_value(entry.value), datatype=XSD.double)))
                em.graph.add((joint_node, KC_STAT["of-joint"], URIRef(str(entry.joint.uri))))
                em.graph.add((solver_node, predicate, joint_node))
        else:
            add_quantity(em, node, QuantityType.Dimensionless)
            em.graph.add((node, QUDT_SCHEMA.value, Literal(const_value(setting.value), datatype=XSD.double)))
            em.graph.add((solver_node, predicate, node))


def emit_serial_chain_solver(em: Emission, handler: ConstraintHandler, solver: Any, solver_node: URIRef) -> None:
    """A serial-chain dynamics or kinematics solver: its algorithm and torque output limits."""
    em.graph.add((solver_node, RDF.type, SLV.SolverWithInputAndOutput))
    if solver.velocity_ik is not None:
        emit_velocity_ik(em, solver, solver_node)
    else:
        em.graph.add((solver_node, SLV.solver, SERIAL_CHAIN_ALGORITHM_RDF[solver.algorithm]))
    for entry in solver.limits.entries if solver.limits is not None else []:
        saturation = entry.saturation
        if saturation.axis_bounds or saturation.subspace_bounds or saturation.joint_bounds:
            raise TextXSemanticError(
                f"solver '{solver.name}' bounds its {entry.target} per axis or joint -- a solver's "
                f"{entry.target} limit is one bound, a 'max' or a 'lower' and 'upper'",
                **get_location(solver),
            )
        signal = handler.derived_uri(f"torque-output-{solver.name}")
        add_quantity(em, signal, QuantityType.Torque)
        emit_saturation(
            em, solver_node, handler.derived_uri(f"sat-{entry.target}-{solver.name}"), entry.saturation, signal, solver
        )


def emit_log_only_inputs(
    em: Emission, handler: ConstraintHandler, solver: SerialChainSolver, driver_node: URIRef
) -> None:
    """A log-only solver's drivers: those of the solver commanding its agent in HANDLER.

    The constraint and joint-force specifications are shared. A Cartesian force gets one of its
    own, as its wrench is re-expressed in the axes each solver reads it in. Each still derives from
    its controller, which names the commanding solver: that is what tells the two apart.

    Raises:
        TextXSemanticError: not one other solver runs on the agent, it takes other inputs, or the
            log-only one limits a torque it never sends.
    """
    if solver.limits is not None:
        raise TextXSemanticError(
            f"log-only solver '{solver.name}' limits its torque -- a limit bounds what is sent to "
            "the arm, and it sends nothing",
            **get_location(solver),
        )
    others = [
        item.resolved
        for item in handler.solvers
        if isinstance(item.resolved, SerialChainSolver)
        and not item.resolved.log_only
        and item.resolved.agent.uri == solver.agent.uri
    ]
    if len(others) != 1:
        raise TextXSemanticError(
            f"log-only solver '{solver.name}' in handler '{handler.name}' finds {len(others)} solvers "
            f"commanding '{solver.agent.name}' -- it takes the inputs of exactly one",
            **get_location(handler),
        )
    commander = others[0]
    form = AXIS_CONSTRAINT_FORMS.get(solver.algorithm)
    if form is None or AXIS_CONSTRAINT_FORMS.get(commander.algorithm) is not form:
        raise TextXSemanticError(
            f"log-only solver '{solver.name}' ({solver.algorithm}) cannot take the inputs of "
            f"'{commander.name}' ({commander.algorithm}) -- achd and rne share theirs, and so do "
            "the ivk methods",
            **get_location(handler),
        )
    graph = em.graph
    commander_driver = graph.value(em.solver_nodes[(handler, commander)], SLV["motion-drivers"])
    for predicate in (SLV["acceleration-constraint"], SLV["joint-force"]):
        for specification in graph.objects(commander_driver, predicate):
            graph.add((driver_node, predicate, specification))
    for specification in list(graph.objects(commander_driver, SLV["cartesian-force"])):
        own = URIRef(f"{specification}-{solver.name}")
        for predicate, value in list(graph.predicate_objects(specification)):
            graph.add((own, predicate, value))
        graph.add((driver_node, SLV["cartesian-force"], own))


def emit_solvers(em: Emission, handler: ConstraintHandler, motion: GuardedMotion, world_quantities: dict) -> None:
    """A handler's solvers by mechanism: serial-chain dynamics or kinematics, mobile platform, or forwarding.

    Raises:
        TextXSemanticError: a solver that commands its agent from controllers' outputs has none.
    """
    # a log-only solver takes its commander's drivers, so those are emitted first
    solvers = sorted((item.resolved for item in handler.solvers), key=lambda solver: solver.log_only)
    for solver in solvers:
        if (
            solver.algorithm in CONTROLLER_DRIVEN_ALGORITHMS
            and not solver.log_only
            and not any(item.runs_on is solver for item in handler.controllers)
        ):
            raise TextXSemanticError(
                f"solver '{solver.name}' ({solver.algorithm}) in handler '{handler.name}' has no "
                f"controller, so nothing decides what '{solver.agent.name}' is commanded -- route a "
                "controller to it, or leave it out of this handler",
                **get_location(handler),
            )
        solver_node = em.solver_nodes[(handler, solver)]
        em.graph.add((URIRef(handler.uri), CSTR_HDL_EXT["runs-solver"], solver_node))
        em.graph.add((solver_node, AGN["of-agent"], URIRef(solver.agent.uri)))
        if isinstance(solver, MobilePlatformSolver):
            emit_mobile_platform_solver(em, handler, motion, solver, solver_node, world_quantities)
            continue
        driver_stem = f"{solver.name}-{handler.name}" if len(solvers) > 1 else handler.name
        driver_node = handler.derived_uri(f"driver-{driver_stem}")
        em.graph.add((driver_node, RDF.type, SLV.MotionDrivers))
        em.graph.add((driver_node, PROV.wasDerivedFrom, URIRef(handler.uri)))
        if isinstance(solver, CommandForwardingSolver):
            em.graph.add((solver_node, RDF.type, SLV_EXT.CommandForwardingSolver))
        else:
            emit_serial_chain_solver(em, handler, solver, solver_node)
        if solver.log_only:
            emit_log_only_inputs(em, handler, solver, driver_node)
        em.graph.add((solver_node, SLV["motion-drivers"], driver_node))
        emit_solver_interfaces(em, handler, motion, solver, solver_node, driver_node, world_quantities)
    for item in handler.controllers:
        controller = item.resolved
        saturation = controller.params.output_saturation
        if saturation is None:
            continue
        controller_node = URIRef(controller.uri)
        signals = list(em.graph.objects(controller_node, CSTR_HDL["control-signal"]))
        if not signals:
            raise TextXSemanticError(
                f"controller '{controller.name}' states an output saturation but commands no signal "
                "to saturate",
                **get_location(controller),
            )
        driven = {signal: em.signal_axes[signal] for signal in signals if signal in em.signal_axes}
        if saturation.joint_bounds:
            bounds = {URIRef(str(bound.joint.uri)): bound for bound in saturation.joint_bounds}
            by_joint = {em.graph.value(signal, KC_STAT["of-joint"]): signal for signal in signals}
            if None in by_joint or len(bounds) != len(saturation.joint_bounds) or set(by_joint) != set(bounds):
                raise TextXSemanticError(
                    f"controller '{controller.name}' bounds joints "
                    f"{', '.join(bound.joint.name for bound in saturation.joint_bounds)} but commands "
                    f"{len(signals)} signals of other joints or none -- a bound per joint names each "
                    "joint an impedance through 'ipk' commands, once",
                    **get_location(controller),
                )
            for joint, signal in by_joint.items():
                node = URIRef(f"{signal}-output-saturation")
                bound = bounds[joint]
                emit_saturation(em, controller_node, node, bound, signal, controller, f"max-{bound.joint.name}")
            continue
        if saturation.axis_bounds or saturation.subspace_bounds:
            bounds = {(None, bound.axis): bound for bound in saturation.axis_bounds} | {
                (group.subspace, bound.axis): bound
                for group in saturation.subspace_bounds
                for bound in group.bounds
            }
            keys = {
                signal: (subspace if saturation.subspace_bounds else None, axis)
                for signal, (subspace, axis) in driven.items()
            }
            if len(driven) != len(signals) or None in {axis for _subspace, axis in keys.values()} or set(
                keys.values()
            ) != set(bounds):
                stated = ", ".join(":".join(part for part in key if part) for key in bounds)
                axes = ", ".join(":".join(part for part in key if part) for key in keys.values())
                raise TextXSemanticError(
                    f"controller '{controller.name}' bounds {stated} but drives {axes or 'no axis'} -- "
                    "a bound per axis names each frame or path axis the controller drives, once",
                    **get_location(controller),
                )
            for signal, key in keys.items():
                node = URIRef(f"{signal}-output-saturation")
                maximum_role = f"max-{'-'.join(filter(None, key))}"
                emit_saturation(em, controller_node, node, bounds[key], signal, controller, maximum_role)
            continue
        # the axes of one subspace a controller drives are one vector: bounded together, by norm
        by_subspace: dict = {}
        for signal in signals:
            subspace = driven[signal][0] if signal in driven else None
            by_subspace.setdefault(subspace if subspace is not None else signal, []).append(signal)
        for group in by_subspace.values():
            if len(group) > 1 and saturation.maximum is None:
                raise TextXSemanticError(
                    f"controller '{controller.name}' drives {len(group)} axes of one subspace, "
                    "whose output is bounded by its norm -- state 'max', not 'lower' and 'upper'",
                    **get_location(controller),
                )
            node = URIRef(f"{group[0]}-output-saturation")
            emit_saturation(em, controller_node, node, saturation, group[0], controller)
            for signal in group[1:]:
                em.graph.add((node, ALGO_EXT["in"], signal))
                em.graph.add((node, ALGO_EXT.out, signal))
            if len(group) > 1:
                norm = URIRef(f"{group[0]}-output-norm")
                em.graph.add((norm, RDF.type, QUDT_SCHEMA.Quantity))
                em.graph.add((norm, QUDT_SCHEMA.hasQuantityKind, em.graph.value(group[0], QUDT_SCHEMA.hasQuantityKind)))
                em.graph.add((norm, QUDT_SCHEMA.unit, em.graph.value(group[0], QUDT_SCHEMA.unit)))
                norm_op = URIRef(f"{norm}-op")
                em.graph.add((norm_op, RDF.type, GEOM_OP_EXT.EuclideanNorm))
                for signal in group:
                    em.graph.add((norm_op, GEOM_OP["in"], signal))
                em.graph.add((norm_op, GEOM_OP_EXT.norm, norm))
                em.graph.add((node, ALGO_EXT.norm, norm))
