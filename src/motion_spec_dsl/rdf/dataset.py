# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
# Author: Vamsi Kalagaturu
"""The motion-specification graph of a parsed model."""

from __future__ import annotations

from typing import Any

from rdflib.graph import Graph
from rdflib.namespace import RDF, XSD
from rdflib.term import Literal, URIRef

from motion_spec_dsl.classes.constraint_handler import (
    motion_context_quantities,
    motion_world_quantities,
    resolved_constraint_items,
    scoped_contexts,
)
from motion_spec_dsl.classes.context import QuantityType
from motion_spec_dsl.classes.motion_spec import ContextSpec, ExecutionContext, GuardedMotion, Model
from motion_spec_dsl.classes.ros import Ros
from motion_spec_dsl.rdf.common import scalar_id
from motion_spec_dsl.rdf.constraints import emit_constraints, emit_detect_acts, emit_guarded_motion
from motion_spec_dsl.rdf.emission import Emission, add_quantity, owned_uri
from motion_spec_dsl.rdf.execution import (
    emit_execution_context,
    emit_ros_action_server,
    emit_ros_standing_publisher,
    emit_ros_subscription,
)
from motion_spec_dsl.rdf.handlers import emit_constraint_handler
from motion_spec_dsl.rdf.plans import derived_scalar_quantity, derived_scalar_spec
from motion_spec_dsl.rdf.quantities import (
    emit_context_members,
    emit_context_quantities,
    emit_world_quantities,
)
from motion_spec_dsl.rdf.solvers import emit_solvers
from motion_spec_dsl.rdf.views import emit_map_operations, emit_path_following, emit_scalar_views
from motion_spec_dsl.vocab import ALGO_EXT, QUDT_SCHEMA


def emit_execution_spec(em: Emission, spec: ExecutionContext) -> list[tuple[str, Any]]:
    """An execution context; binds its own, its scene's and its modelled agent sets' namespaces."""
    emit_execution_context(em, spec)
    bindings = [(spec.ns_prefix, spec.ns.uri), (spec.scene.ns_prefix, spec.scene.ns.uri)]
    for modelled_agent in spec.scene.modelled_agns:
        agent_set = modelled_agent.agn.parent
        bindings.append((agent_set.ns_prefix, agent_set.ns.uri))
    return bindings


def emit_context_spec(em: Emission, spec: ContextSpec) -> list[tuple[str, Any]]:
    """A context block's members; binds its namespace."""
    emit_context_members(em, URIRef(spec.uri), spec)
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


def shared_constraint_specs(em: Emission) -> set[Any]:
    """The constraints that more than one handled motion assembles."""
    motions_by_spec: dict[Any, set[str]] = {}
    for handler in em.handlers:
        if not isinstance(handler.motion, GuardedMotion):
            continue
        for spec in resolved_constraint_items(handler.motion):
            motions_by_spec.setdefault(spec, set()).add(str(handler.motion.uri))
    return {spec for spec, motions in motions_by_spec.items() if len(motions) > 1}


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
    shared_specs = shared_constraint_specs(em)
    all_world_quantities: dict[str, Any] = {}
    for handler_order, handler in enumerate(em.handlers):
        motion = handler.motion
        if not isinstance(motion, GuardedMotion):
            continue
        graph.bind(handler.ns_prefix, handler.ns.uri)
        graph.bind(motion.ns_prefix, motion.ns.uri)
        contexts = scoped_contexts(em.included_models, motion, handler)
        constraints = resolved_constraint_items(motion, handler)
        context_quantities = motion_context_quantities(contexts, constraints, handler)
        world_quantities = motion_world_quantities(contexts, constraints, handler, context_quantities)
        emit_world_quantities(em, world_quantities)
        emit_context_quantities(em, context_quantities, constraints, world_quantities)
        all_world_quantities.update(world_quantities)
        emit_path_following(em, constraints, world_quantities)
        emit_constraints(em, motion, constraints, world_quantities)
        emit_detect_acts(em, motion)
        emit_guarded_motion(em, motion)
        emit_scalar_views(em, motion, constraints, world_quantities)
        emit_map_operations(em, motion, constraints, world_quantities)
        emit_constraint_handler(em, handler, motion, world_quantities, shared_specs, handler_order)
        emit_solvers(em, handler, motion, world_quantities)
    for declaration, declared_node in em.derived_scalar_declarations:
        derived = derived_scalar_spec(em, declaration)
        owner = derived.motion
        emit_map_operations(em, owner, [derived], all_world_quantities)
        target = derived_scalar_quantity(em, declaration, all_world_quantities)
        scalar = owned_uri(em, scalar_id(target, derived.view_subspace, None), owner)
        zero = owned_uri(em, f"{declaration.name}-zero", owner)
        add_quantity(em, zero, QuantityType.Distance)
        em.graph.add((zero, QUDT_SCHEMA.value, Literal(0.0, datatype=XSD.double)))
        copy_op = owned_uri(em, f"compute-{declaration.name}", owner)
        em.graph.add((copy_op, RDF.type, ALGO_EXT.Addition))
        em.graph.add((copy_op, ALGO_EXT["in"], scalar))
        em.graph.add((copy_op, ALGO_EXT["in"], zero))
        em.graph.add((copy_op, ALGO_EXT.out, declared_node))
    return graph
