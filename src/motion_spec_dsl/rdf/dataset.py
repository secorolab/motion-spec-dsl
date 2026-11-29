# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
# Author: Vamsi Kalagaturu
"""The motion-specification graph of a parsed model."""

from __future__ import annotations

from typing import Any

from rdflib.graph import Graph
from rdflib.namespace import RDF, XSD
from rdflib.term import Literal, URIRef
from textx import get_location
from textx.exceptions import TextXSemanticError

from motion_spec_dsl.classes.constraint_handler import (
    motion_context_quantities,
    motion_world_quantities,
    resolved_constraint_items,
    scoped_contexts,
)
from motion_spec_dsl.classes.context import QuantityType, WorldGravity
from motion_spec_dsl.classes.motion_spec import ContextSpec, ExecutionContext, Model
from motion_spec_dsl.classes.ros import Ros
from motion_spec_dsl.classes.units import DSL_UNITS
from motion_spec_dsl.classes.views import constraint_kind
from motion_spec_dsl.rdf.constraints import (
    emit_constraints,
    emit_detect_acts,
    emit_guarded_motion,
    world_constraint_node,
)
from motion_spec_dsl.rdf.emission import Emission, add_quantity
from motion_spec_dsl.rdf.execution import (
    emit_execution_context,
    emit_ros_action_server,
    emit_ros_standing_publisher,
    emit_ros_subscription,
)
from motion_spec_dsl.rdf.geometry import emit_coord_policies
from motion_spec_dsl.rdf.handlers import emit_constraint_handler
from motion_spec_dsl.rdf.plans import derived_scalar_quantity, derived_scalar_spec
from motion_spec_dsl.rdf.quantities import (
    emit_context_member,
    emit_context_quantities,
    emit_world_quantities,
)
from motion_spec_dsl.rdf.solvers import emit_solvers
from motion_spec_dsl.rdf.views import emit_map_operations, emit_path_following, emit_scalar_views
from motion_spec_dsl.vocab import ALGO_EXT, GEOM_COORD, QUDT_QKIND, QUDT_SCHEMA, RBDYN_COORD


def emit_execution_spec(em: Emission, spec: ExecutionContext) -> list[tuple[str, Any]]:
    """An execution context; binds its own, its scene's and its modelled agent sets' namespaces."""
    emit_execution_context(em, spec)
    bindings = [(spec.ns_prefix, spec.ns.uri), (spec.scene.ns_prefix, spec.scene.ns.uri)]
    for modelled_agent in spec.scene.modelled_agns:
        agent_set = modelled_agent.agn.parent
        bindings.append((agent_set.ns_prefix, agent_set.ns.uri))
    return bindings


def emit_context_spec(em: Emission, spec: ContextSpec) -> list[tuple[str, Any]]:
    """The gravitational field a context block's world states, as its member; binds its namespace."""
    for gravity in (
        item
        for ctx in spec.context
        if ctx.name == "world"
        for item in ctx.declaration
        if isinstance(item, WorldGravity)
    ):
        node = URIRef(gravity.uri)
        emit_context_member(em, node, gravity)
        add_quantity(em, node, QuantityType.LinearAcceleration, QUDT_QKIND.AccelerationOfGravity)
        em.graph.add((node, RDF.type, GEOM_COORD.VectorXYZ))
        em.graph.add((node, RDF.type, RBDYN_COORD.UniformGravitationalFieldCoordinate))
        for label, element in zip(("x", "y", "z"), gravity.coords.values):
            em.graph.add((node, GEOM_COORD[label], Literal(float(element.value), datatype=XSD.double)))
        em.graph.set((node, QUDT_SCHEMA.unit, DSL_UNITS[gravity.unit].iri))
        em.graph.add((node, RBDYN_COORD["as-seen-by"], URIRef(str(gravity.as_seen_by.uri))))
    return [(spec.ns_prefix, spec.ns.uri)]


def emit_ros_spec(em: Emission, spec: Ros) -> list[tuple[str, Any]]:
    """The ROS block's servers, subscriptions and standing publishers; binds its namespace when it serves any."""
    for server in spec.servers:
        emit_ros_action_server(em, server)
    for subscription in spec.subscriptions:
        emit_ros_subscription(em, subscription)
    for publisher in spec.always:
        emit_ros_standing_publisher(em, publisher)
    serves_any = spec.servers or spec.subscriptions or spec.always
    return [(spec.ns.name, spec.ns.uri)] if serves_any else []


SPEC_EMITTERS = {
    ExecutionContext: emit_execution_spec,
    ContextSpec: emit_context_spec,
    Ros: emit_ros_spec,
}


def create_motion_spec_model_graph(model: Model, graph: Graph) -> Graph:
    """Fill GRAPH with MODEL's handlers, motions and deployment, binding the namespaces they use."""
    em = Emission(model, graph)
    for included in em.included_models:
        if not isinstance(included, Model):
            continue
        for spec in included.specs:
            emit_spec = SPEC_EMITTERS.get(type(spec))
            if emit_spec is None:
                continue
            for prefix, uri in emit_spec(em, spec):
                graph.bind(prefix, uri)
    motions_by_spec: dict[Any, set[str]] = {}
    for handler in em.handlers:
        for spec in resolved_constraint_items(handler.motion):
            motions_by_spec.setdefault(spec, set()).add(str(handler.motion.uri))
    shared_specs = {spec for spec, motions in motions_by_spec.items() if len(motions) > 1}
    for handler_order, handler in enumerate(em.handlers):
        motion = handler.motion
        graph.bind(handler.ns_prefix, handler.ns.uri)
        graph.bind(motion.ns_prefix, motion.ns.uri)
        contexts = scoped_contexts(em.shared_contexts, motion, handler)
        constraints = resolved_constraint_items(motion, handler)
        context_quantities = motion_context_quantities(contexts, constraints, handler)
        world_quantities = motion_world_quantities(contexts, constraints, handler, context_quantities)
        emit_world_quantities(em, world_quantities)
        emit_context_quantities(em, context_quantities, constraints, world_quantities)
        emit_path_following(em, constraints, world_quantities)
        emit_constraints(em, motion, constraints, world_quantities)
        emit_detect_acts(em, motion)
        emit_guarded_motion(em, motion)
        emit_scalar_views(em, motion, constraints, world_quantities)
        emit_map_operations(em, motion, constraints, world_quantities)
        emit_constraint_handler(em, handler, motion, world_quantities, shared_specs, handler_order)
        emit_solvers(em, handler, motion, world_quantities)
    targets: dict[URIRef, str] = {}
    for declaration, declared_node, world_quantities in em.derived_scalar_declarations:
        target = derived_scalar_quantity(em, declaration, world_quantities)
        if declared_node in targets:
            if targets[declared_node] != str(target.uri):
                raise TextXSemanticError(
                    f"'{declaration.name}' reads world quantity '{targets[declared_node]}' in one "
                    f"motion and '{target.uri}' in another -- a shared scalar reads one",
                    **get_location(declaration),
                )
            continue
        targets[declared_node] = str(target.uri)
        derived = derived_scalar_spec(em, declaration)
        owner = derived.motion
        emit_map_operations(em, owner, [derived], world_quantities)
        # the node the operator wrote, by the rule every constraint on a world quantity reads
        scalar = world_constraint_node(em, derived, owner, target, None)
        zero = owner.derived_uri(f"{declaration.name}-zero")
        add_quantity(em, zero, constraint_kind(derived))
        em.graph.add((zero, QUDT_SCHEMA.value, Literal(0.0, datatype=XSD.double)))
        copy_op = owner.derived_uri(f"compute-{declaration.name}")
        em.graph.add((copy_op, RDF.type, ALGO_EXT.Addition))
        em.graph.add((copy_op, ALGO_EXT["in"], scalar))
        em.graph.add((copy_op, ALGO_EXT["in"], zero))
        em.graph.add((copy_op, ALGO_EXT.out, declared_node))
    # last: a policy is declared only on a relation pooling several coordinates
    emit_coord_policies(em)
    return graph
