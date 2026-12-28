# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
# Author: Vamsi Kalagaturu
"""Constraint-handler, monitor, controller, and solver model classes."""

from __future__ import annotations

from dataclasses import dataclass
from enum import StrEnum
from functools import cached_property

from rdf_utils.models.textx import IHasNamespaceDeclare
from rdflib.namespace import Namespace
from textx import get_location, get_parent_of_type
from textx.exceptions import TextXSemanticError

from motion_spec_dsl.classes.common import IDerivesNodes, NamedNamespaceObject
from motion_spec_dsl.classes.constraints import (
    ConstraintSpecification,
    EqualityConstraint,
    GoalStatusConstraint,
    ViewForm,
    expr_refs,
    flatten_constraint_items,
)
from motion_spec_dsl.classes.context import (
    GEOMETRIC_DISTANCE_SUBSPACE,
    JOINT_SCALAR_TYPES,
    AngleBetweenView,
    ContextQuantity,
    QuantityType,
    SnapshotValue,
    SubSpace,
    VectorXYZ,
    WorldGravity,
    WorldQuantities,
    WorldQuantity,
    WorldQuantityType,
    authored_enum,
    literal_xyz,
)
from motion_spec_dsl.classes.coordinates import const_value
from motion_spec_dsl.classes.motion_spec import ContextDeclReference, GuardedMotion
from motion_spec_dsl.classes.path import AdmittanceSpec, ProfileSpec
from motion_spec_dsl.classes.views import constraint_kind

COMMAND_TYPES: dict[str | None, QuantityType] = {
    SubSpace.LinVel: QuantityType.LinearVelocity,
    SubSpace.Position: QuantityType.LinearVelocity,
    SubSpace.AngVel: QuantityType.AngularVelocity,
    SubSpace.Orientation: QuantityType.AngularVelocity,
    SubSpace.Force: QuantityType.Force,
    SubSpace.Torque: QuantityType.Torque,
}

COMMANDED_SUBSPACE_BY_KIND: dict[QuantityType, str] = {
    **dict.fromkeys(
        (
            QuantityType.Distance,
            QuantityType.Length,
            QuantityType.Position,
            QuantityType.LinearVelocity,
            QuantityType.LinearAcceleration,
            QuantityType.LinearJerk,
            QuantityType.Force,
        ),
        "linear",
    ),
    **dict.fromkeys(
        (
            QuantityType.Angle,
            QuantityType.PlaneAngle,
            QuantityType.Orientation,
            QuantityType.AngularVelocity,
            QuantityType.AngularAcceleration,
            QuantityType.Torque,
        ),
        "angular",
    ),
}

LINEAR_AXES = tuple(("linear", axis) for axis in "xyz")
ANGULAR_AXES = tuple(("angular", axis) for axis in "xyz")
POSE_AXES = (*LINEAR_AXES, *ANGULAR_AXES)


def infer_command_type(subspace: SubSpace | str | None) -> QuantityType | None:
    """The command type a view subspace implies: linear or angular velocity, force, or torque."""
    if subspace == "distance" or subspace in GEOMETRIC_DISTANCE_SUBSPACE.values():
        return QuantityType.LinearVelocity
    return COMMAND_TYPES.get(subspace)


class ControllerType(StrEnum):
    PID = "PID"
    Impedance = "Impedance"
    FeedForward = "FeedForward"


class UntilMonitorRef:
    """A monitor target naming a motion's whole `until` section."""

    name = "until"

    def __init__(self, parent, motion) -> None:
        self.parent = parent
        self.motion = motion


class WhenMonitorRef:
    """A monitor target naming a motion's whole `when` section."""

    name = "when"

    def __init__(self, parent, motion) -> None:
        self.parent = parent
        self.motion = motion


class MessageMonitorRef:
    """What a message monitor watches: a subscribed topic, a field of its message, and the value that field must equal."""

    def __init__(self, parent, topic, path, value) -> None:
        self.parent = parent
        self.topic = topic
        self.path = path
        self.value = value
        self.field_path = ".".join(path)


class GoalMonitorRef:
    """What a goal monitor watches: the served action, whose status turns executing when a goal is taken."""

    def __init__(self, parent, server) -> None:
        self.parent = parent
        self.server = server


class RosMatchValue:
    """The value a message field must equal: a literal, a constant, or an IRI written `<ns.name>`."""

    def __init__(self, parent, value, ns, name) -> None:
        self.parent = parent
        self.value = value
        self.ns = ns
        self.name = name
        if value is None:
            self.iri = str(Namespace(ns.uri)[name])
            self.text = None
        else:
            self.iri = None
            self.text = value.constant or str(value.literal)


class ConstraintHandler(IHasNamespaceDeclare, IDerivesNodes):
    """Binds a motion to the controllers, monitors and solvers that realize it."""

    def __init__(
        self,
        parent,
        ns,
        name,
        context,
        motion,
        runs_in,
        monitors,
        controllers,
        solvers,
        perturbations,
    ) -> None:
        super().__init__(parent=parent, ns=ns, name=name)
        self.context = context
        self.motion = motion
        self.runs_in = runs_in
        self.monitors = monitors
        self.controllers = controllers
        self.solvers = solvers
        self.perturbations = perturbations


class PerturbationEntry(NamedNamespaceObject):
    """A wrench the simulator applies to a body while the handler's state is active.

    Its window opens once per activation when the `gate` holds (on entry without one) and
    closes after `duration` (on state exit without one).
    """

    def __init__(
        self,
        parent,
        name,
        body,
        force,
        force_direction,
        moment,
        moment_direction,
        gate_logic,
        gate,
        duration,
    ) -> None:
        super().__init__(parent=parent, name=name)
        self.body = body
        self.force = force
        self.force_direction = force_direction
        self.moment = moment
        self.moment_direction = moment_direction
        self.gate_logic = gate_logic or None
        self.gate = gate
        self.duration = duration


class StateName:
    """The FSM state a handler stays active in, for a motion meant to keep running."""

    def __init__(self, parent, ns, state) -> None:
        self.parent = parent
        self.ns = ns
        self.state = state
        self.name = state.name
        self.uri = str(Namespace(ns.uri)[state.name])


class EventName:
    """An FSM event, written `<ns.Event>`, or a bare name the monitor owns."""

    def __init__(self, parent, ns, event, standalone) -> None:
        self.parent = parent
        self.ns = ns
        self.event = event
        self.standalone = standalone
        self.name = event.name if event is not None else standalone

    @property
    def uri(self) -> str:
        if self.ns is not None and self.event is not None:
            return str(Namespace(self.ns.uri)[self.event.name])
        monitor = get_parent_of_type("MonitorEntry", self)
        if monitor is None:
            raise TextXSemanticError(
                f"event '{self.standalone}' names no namespace, which only a monitor's own event may "
                "leave out -- write it '<ns.Event>'",
                **get_location(self),
            )
        return f"{monitor.uri}.{self.standalone}"


class RosTopicDecl(NamedNamespaceObject):
    """A ROS topic: the channel it is published on and the message it carries."""

    def __init__(self, parent, name, channel_name, type_name) -> None:
        super().__init__(parent=parent, name=name)
        self.channel_name = channel_name
        self.type_name = type_name


class MonitorAction:
    """One action a monitor performs while in a state: trigger, hold, flag, publish or result."""

    def __init__(
        self, parent, event, fallback, flag, events, topic, fields, rate, value, outcome, server
    ) -> None:
        self.parent = parent
        self.event = event
        self.fallback = fallback
        self.flag = flag
        self.events = events
        self.topic = topic
        self.fields = fields
        # none: publish every active cycle
        self.rate = rate
        self.value = value
        self.outcome = outcome
        self.server = server
        if event is not None:
            self.kind = "trigger"
        elif fallback is not None:
            self.kind = "hold"
        elif server is not None:
            self.kind = "result"
        elif topic is not None:
            self.kind = "publish"
        else:
            self.kind = "flag"
        if value is not None:
            self.assignments = [("", value.constant or str(value.literal))]
        else:
            self.assignments = [
                (".".join(item.path), item.value.constant or str(item.value.literal)) for item in fields
            ]


# trigger is an edge; hold applies while failing
ALLOWED_STATES = {
    "trigger": ("satisfied",),
    "hold": ("violated",),
    "flag": ("satisfied",),
    "publish": ("satisfied", "violated"),
    "result": ("satisfied", "violated"),
}


class MonitorEntry(NamedNamespaceObject):
    """A monitor watching a constraint, a subscribed message or a served action's goal, acting per
    state; validation allows one action per kind."""

    def __init__(self, parent, name, message, goal, constraint, states) -> None:
        super().__init__(parent=parent, name=name)
        self.message = message
        self.goal = goal
        self.constraint = constraint
        self.states = states
        self.actions_by_kind: dict[str, list] = {}
        for block in states:
            for action in block.actions:
                self.actions_by_kind.setdefault(action.kind, []).append((block, action))
        first_action = {kind: pairs[0] for kind, pairs in self.actions_by_kind.items()}
        self.trigger = self.event = self.debounce = None
        if "trigger" in first_action:
            block, action = first_action["trigger"]
            self.trigger = (block.state, action.event)
            self.event = action.event
            self.debounce = block.sustain
        self.debounce_duration = None if self.debounce is None else float(self.debounce.value)
        self.debounce_unit = None if self.debounce is None else self.debounce.unit
        self.flag = first_action["flag"][1].flag if "flag" in first_action else ""
        self.fallback = first_action["hold"][1].fallback if "hold" in first_action else None
        self.result_action = first_action.get("result")
        self.publish_actions = self.actions_by_kind.get("publish", [])
        self.topic = self.publish_actions[0][1].topic if self.publish_actions else None
        announcing_action = next((action for _block, action in self.publish_actions if action.events), None)
        self.occurrence_topic = announcing_action.topic if announcing_action is not None else None
        self.announced_events = announcing_action.events if announcing_action is not None else []
        if self.fallback is not None and self.trigger is None:
            raise ValueError(
                f"monitor '{self.name}' holds a fallback motion but triggers no event -- the "
                "fallback is taken on the edge that fires"
            )
        for block in states:
            for action in block.actions:
                if block.state not in ALLOWED_STATES[action.kind]:
                    raise ValueError(
                        f"monitor '{self.name}' authors '{action.kind}' in '{block.state}' -- "
                        f"it belongs in {' or '.join(ALLOWED_STATES[action.kind])}"
                    )
        for kind in ("trigger", "hold", "flag", "result"):
            if len(self.actions_by_kind.get(kind, [])) > 1:
                raise ValueError(f"monitor '{self.name}' authors more than one '{kind}' action")
        announcing_actions = [action for _block, action in self.publish_actions if action.events]
        if announcing_actions:
            if any(action.assignments for _block, action in self.publish_actions):
                raise ValueError(
                    f"monitor '{self.name}' publishes both events and authored fields -- an "
                    "announced event is the whole payload"
                )
            if len(announcing_actions) > 1:
                raise ValueError(
                    f"monitor '{self.name}' announces events in more than one state -- the "
                    "state block does not change what is sent"
                )
        if len({action.topic.uri for _block, action in self.publish_actions}) > 1:
            raise ValueError(
                f"monitor '{self.name}' publishes to more than one topic -- every state of a "
                "monitor publishes the same channel"
            )
        published_states = [block.state for block, _action in self.publish_actions]
        if not announcing_actions and len(set(published_states)) < len(published_states):
            raise ValueError(f"monitor '{self.name}' authors more than one 'publish' in one state")
        if not announcing_actions and "violated" in published_states and "satisfied" not in published_states:
            raise ValueError(
                f"monitor '{self.name}' publishes when violated only -- the violated publish "
                "is the otherwise of a satisfied one, so author the satisfied publish too"
            )


@dataclass(frozen=True)
class ControllerCommandRecord:
    """A controller's command: the quantity and view it drives, its type, and its axes."""

    controller: ControllerEntry
    constraint: ConstraintSpecification
    quantity: WorldQuantity | None
    view_subspace: str | None
    axis: str | None
    command_type: QuantityType | None
    controlled_axes: tuple[tuple[str, str], ...]
    is_force_command: bool
    is_posture_torque_command: bool
    is_moment_command: bool
    is_joint_impedance_command: bool = False


class ControllerEntry(NamedNamespaceObject):
    """A PID, impedance or feed-forward controller driving a constraint."""

    def __init__(self, parent, type, name, params, command_type, direction, apply_at, solver) -> None:
        super().__init__(parent=parent, name=name)
        self.type = authored_enum(ControllerType, str(type))
        self.params = params
        self.command_type = authored_enum(QuantityType, command_type) if command_type else None
        self.direction = direction
        self.apply_at = apply_at
        self.solver = solver
        self.resolved = self

    @cached_property
    def runs_on(self):
        """The solver the controller runs on in the handler listing this entry: the one it names,
        else the handler's one serial-chain or forwarding solver.

        A mobile-platform solver is never an implicit target: it consumes a computed signal. Nor
        is a `log-only` one: it takes the inputs of the solver commanding its agent.
        """
        controller = self.resolved
        if controller.solver is not None:
            return controller.solver.solver.resolved
        solvers = [
            item.resolved
            for item in self.parent.solvers
            if isinstance(item.resolved, (SerialChainSolver, CommandForwardingSolver)) and not item.resolved.log_only
        ]
        if len(solvers) == 1:
            return solvers[0]
        is_forwarding = controller.type == ControllerType.FeedForward
        candidates = [
            solver for solver in solvers if isinstance(solver, CommandForwardingSolver) == is_forwarding
        ]
        return candidates[0] if len(candidates) == 1 else None

    @cached_property
    def command(self) -> ControllerCommandRecord:
        """The controller's command type and the Cartesian axes it controls."""
        controller = self.resolved
        constraint = controller.params.constraint.constraint
        quantity = constraint.world_quantity
        selected_subspace = constraint.view.subspace
        axis = constraint.view.axis
        view_subspace = constraint.view_subspace
        command_type = (
            controller.command_type
            or infer_command_type(selected_subspace)
            or infer_command_type(view_subspace)
        )
        solver = controller.runs_on
        if (
            controller.type == ControllerType.Impedance
            and isinstance(solver, SerialChainSolver)
            and solver.algorithm == "IPK"
        ):
            return ControllerCommandRecord(
                controller=controller,
                constraint=constraint,
                quantity=quantity,
                view_subspace=view_subspace,
                axis=str(axis) if axis is not None else None,
                command_type=QuantityType.Torque,
                controlled_axes=(),
                is_force_command=False,
                is_posture_torque_command=False,
                is_moment_command=False,
                is_joint_impedance_command=True,
            )
        if controller.type == ControllerType.Impedance:
            subspace = COMMANDED_SUBSPACE_BY_KIND.get(constraint_kind(constraint))
            if subspace is None:
                raise TextXSemanticError(
                    f"impedance controller '{controller.name}' drives '{constraint.name}', a "
                    f"{constraint_kind(constraint)} -- an impedance commands a force or a moment, "
                    "so it drives a linear or an angular quantity",
                    **get_location(controller),
                )
            command_type = QuantityType.Torque if subspace == "angular" else QuantityType.Force
        is_force_command = command_type == QuantityType.Force or view_subspace == "force"
        is_joint_quantity = quantity is not None and quantity.type in JOINT_SCALAR_TYPES
        is_posture_torque_command = command_type == QuantityType.Torque and is_joint_quantity
        is_moment_command = command_type == QuantityType.Torque and (
            view_subspace in ("alignment", "incident-angle", "plane-angle")
            or (quantity is not None and not is_joint_quantity)
        )
        controlled_axes: tuple[tuple[str, str], ...] = ()
        if not (is_force_command or is_posture_torque_command):
            if (
                quantity is not None
                and quantity.type == WorldQuantityType.Pose
                and selected_subspace is None
                and isinstance(constraint.expr, EqualityConstraint)
            ):
                controlled_axes = POSE_AXES
            # a norm is one scalar, driven along one direction, not per axis
            elif selected_subspace in {SubSpace.Position, SubSpace.LinVel} and constraint.view_form != ViewForm.Norm:
                controlled_axes = (("linear", axis),) if axis is not None else LINEAR_AXES
            elif selected_subspace in {SubSpace.Orientation, SubSpace.AngVel}:
                controlled_axes = (("angular", axis),) if axis is not None else ANGULAR_AXES
            elif view_subspace == "alignment":
                controlled_axes = ANGULAR_AXES
                # the reference axis spins freely
                binary = constraint.view.binary
                if isinstance(binary, AngleBetweenView):
                    reference = binary.right.resolved
                    if isinstance(reference.value, VectorXYZ):
                        values = literal_xyz(reference.value.coords)
                        # an axis-aligned reference frees exactly its axis; any other frees none
                        stated = [index for index, value in enumerate(values or ()) if value != 0.0]
                        if len(stated) == 1:
                            controlled_axes = tuple(
                                ("angular", name)
                                for index, name in enumerate("xyz")
                                if index != stated[0]
                            )
        return ControllerCommandRecord(
            controller=controller,
            constraint=constraint,
            quantity=quantity,
            view_subspace=view_subspace,
            axis=str(axis) if axis is not None else None,
            command_type=command_type,
            controlled_axes=controlled_axes,
            is_force_command=is_force_command,
            is_posture_torque_command=is_posture_torque_command,
            is_moment_command=is_moment_command,
        )


class ControllerRef:
    """A controller named by its qualified name, e.g. `handler.controller`.

    textX's default FQN scoping resolves it, so CONTROLLER is the declared entry, which may itself
    be an alias of a controller in another handler.
    """

    def __init__(self, parent, controller) -> None:
        self.parent = parent
        self.controller = controller


class ControllerAlias(ControllerEntry):
    """A local name for a controller declared in another handler, through any aliases."""

    def __init__(self, parent, name, ref) -> None:
        controller = ref.controller
        while isinstance(controller, ControllerAlias):
            controller = controller.ref.controller
        NamedNamespaceObject.__init__(self, parent=parent, name=name or ref.controller.name or controller.name)
        self.ref = ref
        self.resolved = controller
        self._uri = controller.uri
        # textX initializes the controller later
        self.type = authored_enum(ControllerType, str(controller.type))
        self.params = controller.params
        command_type = controller.command_type
        self.command_type = authored_enum(QuantityType, str(command_type)) if command_type else None
        self.apply_at = controller.apply_at
        self.solver = controller.solver


def joint_gains(gains) -> float | dict | None:
    """An authored stiffness or damping: one value, one per joint entry, or None."""
    if gains is None:
        return None
    if gains.value is not None:
        return const_value(gains.value)
    # keyed by entry: instanced-tree joints are rebound later
    return {gain: const_value(gain.value) for gain in gains.joints}


class PIDControllerParams:
    """A PID's constraint, gains, optional profile, measured derivative and limits."""

    def __init__(
        self,
        parent,
        constraint,
        profile,
        measured_derivative,
        output_saturation,
        integral_saturation,
        kp,
        ki,
        kd,
        decay,
        error_normalization,
    ) -> None:
        self.parent = parent
        self.constraint = constraint
        self.profile = profile
        self.measured_derivative = measured_derivative
        self.output_saturation = output_saturation
        self.integral_saturation = integral_saturation
        self.error_normalization = error_normalization
        self.kp = const_value(kp)
        self.ki = const_value(ki)
        self.kd = const_value(kd)
        self.decay = const_value(decay) if decay is not None else None
        self.stiffness = None
        self.damping = None


class ImpedanceControllerParams:
    """An impedance controller's constraint, stiffness, damping and optional integral gain."""

    def __init__(self, parent, constraint, output_saturation, ki, stiffness, damping) -> None:
        self.parent = parent
        self.constraint = constraint
        self.output_saturation = output_saturation
        self.profile = None
        self.measured_derivative = None
        self.integral_saturation = None
        self.error_normalization = None
        self.ki = const_value(ki) if ki is not None else None
        self.stiffness = joint_gains(stiffness)
        self.damping = joint_gains(damping)
        self.kp = None
        self.kd = None
        self.decay = None


class FeedForwardControllerParams:
    """A feed-forward controller's constraint and optional output saturation."""

    def __init__(self, parent, constraint, output_saturation) -> None:
        self.parent = parent
        self.constraint = constraint
        self.output_saturation = output_saturation
        self.profile = None
        self.measured_derivative = None
        self.integral_saturation = None
        self.error_normalization = None
        self.kp = None
        self.ki = None
        self.kd = None
        self.decay = None
        self.stiffness = None
        self.damping = None


ControllerParams = PIDControllerParams | ImpedanceControllerParams | FeedForwardControllerParams


SERIAL_CHAIN_ALGORITHMS = {
    "achd": "ACHD",
    "rne": "RNE",
    "fpk": "FPK",
    "fvk": "FVK",
    "ipk": "IPK",
    "ivk": "IVK",
}
MOBILE_PLATFORM_ALGORITHMS = {
    "velocity-composition": "VelocityComposition",
    "velocity-distribution": "VelocityDistribution",
    "force-composition": "ForceComposition",
    "force-distribution": "ForceDistribution",
}


class SerialChainSolver(NamedNamespaceObject):
    """A solver over one agent's kinematic chain, by ALGORITHM.

    Dynamics (`achd`, `rne`) turn commanded forces into joint torques; forward kinematics
    (`fpk`, `fvk`) only read the chain's pose or twist; inverse kinematics (`ipk`, `ivk`) solve
    for joint positions or velocities. The inverse solvers take no LIMITS. Gravity is the
    world's, stated once (`WorldGravity`), never per solver.

    A LOG_ONLY solver is computed and logged beside the solver commanding its agent, from the same
    inputs, and commands nothing.
    """

    def __init__(self, parent, name, agent, algorithm, limits, velocity_ik=None, log_only=False) -> None:
        super().__init__(parent=parent, name=name)
        self.agent = agent
        self.algorithm = SERIAL_CHAIN_ALGORITHMS[algorithm]
        self.limits = limits
        self.log_only = log_only
        # `ivk` alone is the damped least squares the runtime resolves itself; a KDL method names one
        self.velocity_ik = velocity_ik
        self.resolved = self


class MobilePlatformSolver(NamedNamespaceObject):
    """A platform solver: velocity or force, composed up from the drives or distributed down."""

    log_only = False

    def __init__(self, parent, name, agent, algorithm, configuration, quantity) -> None:
        super().__init__(parent=parent, name=name)
        self.agent = agent
        self.algorithm = MOBILE_PLATFORM_ALGORITHMS[algorithm]
        self.configuration = configuration
        self.quantity = quantity
        self.resolved = self


class CommandForwardingSolver(NamedNamespaceObject):
    """Passes a feed-forward controller's command straight to an agent's device."""

    algorithm = "CommandForwarding"
    log_only = False

    def __init__(self, parent, name, agent) -> None:
        super().__init__(parent=parent, name=name)
        self.agent = agent
        self.resolved = self


SolverEntry = SerialChainSolver | MobilePlatformSolver | CommandForwardingSolver


class SolverRef:
    """A solver named by its qualified name; it never names an alias."""

    def __init__(self, parent, solver) -> None:
        self.parent = parent
        self.solver = solver


class SolverAlias(NamedNamespaceObject):
    """A local name for a solver declared in another handler."""

    def __init__(self, parent, name, ref) -> None:
        super().__init__(parent=parent, name=name or ref.solver.name)
        self.ref = ref
        self.resolved = ref.solver
        self._uri = ref.solver.uri


def resolved_constraint_items(
    motion: GuardedMotion, handler: ConstraintHandler | None = None
) -> list[ConstraintSpecification]:
    """The enabled constraints of a motion's sections, then of HANDLER's perturbation gates when
    given, aliases resolved, goal statuses left out."""
    sources = [motion.when.constraints, motion.while_.constraints, motion.until.constraints]
    if handler is not None:
        sources += [perturbation.gate for perturbation in handler.perturbations]
    specs = []
    for items in sources:
        for item in flatten_constraint_items(items):
            spec = item.constraint
            if not isinstance(spec, GoalStatusConstraint) and not spec.disabled:
                specs.append(spec)
    return specs


def scoped_contexts(
    shared: list, motion: GuardedMotion, handler: ConstraintHandler
) -> tuple[list, list, list]:
    """The context blocks in scope for a motion: the SHARED specs', its own, and its handler's."""
    own = [ctx.ref if isinstance(ctx, ContextDeclReference) else ctx for ctx in motion.context]
    handler_contexts = [ctx.ref if isinstance(ctx, ContextDeclReference) else ctx for ctx in handler.context]
    return shared, own, handler_contexts


def motion_context_quantities(
    contexts: tuple[list, list, list], constraints: list[ConstraintSpecification], handler: ConstraintHandler
) -> dict[str, ContextQuantity]:
    """Every context quantity in scope for a motion, given its `scoped_contexts` and enabled
    constraints; its own declarations win."""
    shared, own, handler_contexts = contexts
    own_declared = [item for ctx in own if ctx.name != "world" for item in ctx.declaration]
    candidates = [item.resolved for ctx in shared if ctx.name != "world" for item in ctx.declaration]
    candidates += own_declared
    candidates += [item for ctx in handler_contexts if ctx.name == "spec" for item in ctx.declaration]
    refs = [ref for constraint in constraints for ref in expr_refs(constraint.expr)]
    candidates += [ref.quantity for ref in refs if ref is not None]
    for controller in handler.controllers:
        profile = controller.resolved.params.profile
        if profile is None:
            continue
        candidates.append(profile.quantity.resolved)
    own_names = {quantity.name for quantity in own_declared if isinstance(quantity, ContextQuantity)}
    quantities: dict[str, ContextQuantity] = {}
    for quantity in candidates:
        if not isinstance(quantity, ContextQuantity):
            continue
        other = quantities.setdefault(quantity.name, quantity)
        # the motion's own declaration shadows a shared one; two others cannot be told apart
        if other is not quantity and quantity.name not in own_names:
            raise TextXSemanticError(
                f"two context quantities named '{quantity.name}' are in scope here, neither "
                "declared by the motion itself -- rename one",
                **get_location(quantity),
            )
    for quantity in own_declared:
        if isinstance(quantity, ContextQuantity):
            quantities[quantity.name] = quantity
    return quantities


def context_value_views(context_quantities: dict[str, ContextQuantity]) -> list:
    """The world views context values read: a snapshot's source, a profile's measured velocity, an admittance's force."""
    views = []
    for quantity in context_quantities.values():
        if isinstance(quantity.value, SnapshotValue):
            views.append(quantity.value.source)
        elif isinstance(quantity.value, ProfileSpec):
            views.append(quantity.value.measured_velocity)
        elif isinstance(quantity.value, AdmittanceSpec):
            views.append(quantity.value.force)
    return views


def motion_world_quantities(
    contexts: tuple[list, list, list],
    constraints: list[ConstraintSpecification],
    handler: ConstraintHandler,
    context_quantities: dict[str, ContextQuantity],
) -> dict[str, WorldQuantity]:
    """Every world quantity in scope for a motion, given its `scoped_contexts` and enabled
    constraints; its own declarations win."""
    shared, own, handler_contexts = contexts
    views = [constraint.view for constraint in constraints]
    views += context_value_views(context_quantities)
    views += [controller.resolved.params.measured_derivative for controller in handler.controllers]
    own_declared = [item for ctx in own if ctx.name == "world" for item in ctx.declaration]
    handler_declared = [item for ctx in handler_contexts if ctx.name == "world" for item in ctx.declaration]
    for item in (*own_declared, *handler_declared):
        if isinstance(item, WorldGravity):
            raise TextXSemanticError(
                f"gravity '{item.name}' is stated for one motion -- the field is the world's, "
                "state it once in a shared context",
                **get_location(item),
            )
    candidates = [item for ctx in shared if ctx.name == "world" for item in ctx.declaration]
    candidates += own_declared
    candidates += handler_declared
    for view in views:
        if view is None:
            continue
        candidates.append(view.quantity)
        if view.binary is not None:
            candidates.extend((view.binary.left, view.binary.right))
    own_names = {item.resolved.name for item in own_declared if isinstance(item, WorldQuantity)}
    quantities: dict[str, WorldQuantity] = {}
    for item in candidates:
        if not isinstance(item, WorldQuantity):
            continue
        other = quantities.setdefault(item.resolved.name, item.resolved)
        if other is not item.resolved and item.resolved.name not in own_names:
            raise TextXSemanticError(
                f"two world quantities named '{item.resolved.name}' are in scope here, neither "
                "declared by the motion itself -- rename one",
                **get_location(item.resolved),
            )
    quantities.update({item.resolved.name: item.resolved for item in own_declared if isinstance(item, WorldQuantity)})
    return WorldQuantities(quantities)
