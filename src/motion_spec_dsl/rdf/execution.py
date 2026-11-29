# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
# Author: Vamsi Kalagaturu
"""The execution context a specification is deployed in, and the ROS interfaces it serves and reads."""

from __future__ import annotations

from pathlib import Path
from typing import Any

from rdf_utils import MediaType
from rdf_utils.models.prov import add_directory_location, add_file_entity
from rdf_utils.namespace import NS_MM_QUDT_QTY
from rdflib.namespace import PROV, RDF, RDFS, SDO, SSN, Namespace
from rdflib.term import Literal, URIRef
from textx import get_location
from textx.exceptions import TextXSemanticError

from motion_spec_dsl.classes.motion_spec import ExecutionContext, Model
from motion_spec_dsl.classes.ros import RosActionServerDecl, RosSubscriptionDecl
from motion_spec_dsl.classes.units import DSL_UNITS
from motion_spec_dsl.rdf.emission import Emission, emit_scalar_quantity
from motion_spec_dsl.rdf.geometry import view_node
from motion_spec_dsl.vocab import EXEC, ROS, SENSORS, SOSA


def emit_ros_action_server(em: Emission, server: RosActionServerDecl) -> None:
    """The action goals arrive on, a member of the exec-context serving it, and its goal status."""
    node = URIRef(server.uri)
    em.graph.add((node, RDF.type, ROS.Action))
    em.graph.add((node, ROS["channel-name"], Literal(server.channel_name)))
    em.graph.add((node, ROS["type-name"], Literal(server.type_name)))
    em.graph.add((URIRef(f"{server.uri}.status"), PROV.wasDerivedFrom, node))
    contexts = [
        spec
        for included in em.included_models
        if isinstance(included, Model)
        for spec in included.specs
        if isinstance(spec, ExecutionContext)
    ]
    if len(contexts) != 1:
        raise TextXSemanticError(
            f"action server '{server.name}' is served by {len(contexts)} exec-contexts -- a "
            "model is deployed by one",
            **get_location(server),
        )
    em.graph.add((URIRef(contexts[0].uri), RDFS.member, node))


def emit_ros_subscription(em: Emission, subscription: RosSubscriptionDecl) -> None:
    """A topic the model reads: its channel, its message, and the camera whose images it carries."""
    node = URIRef(subscription.uri)
    em.graph.add((node, RDF.type, ROS.Topic))
    em.graph.add((node, ROS["channel-name"], Literal(subscription.channel_name)))
    em.graph.add((node, ROS["type-name"], Literal(subscription.type_name)))
    for camera in subscription.cameras:
        em.graph.add((node, SOSA.hasFeatureOfInterest, URIRef(str(camera.ref.uri))))


def emit_ros_standing_publisher(em: Emission, publisher: Any) -> None:
    """A topic published for the whole run at its rate, held by the execution context, not a motion."""
    topic_uri = publisher.topic.uri
    node = URIRef(topic_uri)
    em.graph.add((node, RDF.type, ROS.Topic))
    em.graph.add((node, ROS["channel-name"], Literal(publisher.topic.channel_name)))
    em.graph.add((node, ROS["type-name"], Literal(publisher.topic.type_name)))
    for index, entry in enumerate(publisher.entries):
        row = URIRef(f"{topic_uri}.e{index}")
        em.graph.add((node, RDFS.member, row))
        em.graph.add((row, RDF.value, URIRef(entry.quantity.uri)))
        if entry.subject is not None:
            em.graph.add((row, SOSA.hasFeatureOfInterest, URIRef(entry.subject.uri)))
    rate = URIRef(f"{topic_uri}.rate")
    emit_scalar_quantity(em, rate, float(publisher.rate.value), NS_MM_QUDT_QTY["Frequency"], DSL_UNITS[publisher.rate.unit].iri)
    em.graph.add((node, SENSORS["update-rate"], rate))
    for index, assignment in enumerate(publisher.fields):
        row = URIRef(f"{topic_uri}.f{index}")
        em.graph.add((node, RDFS.member, row))
        em.graph.add((row, ROS["field-path"], Literal(assignment.field_path)))
        em.graph.add((row, RDF.value, view_node(em, assignment, publisher)))
    contexts = [
        spec
        for included in em.included_models
        if isinstance(included, Model)
        for spec in included.specs
        if isinstance(spec, ExecutionContext)
    ]
    if len(contexts) > 1:
        raise TextXSemanticError(
            f"publisher '{publisher.name}' is deployed by {len(contexts)} exec-contexts -- a "
            "model is deployed by one",
            **get_location(contexts[1]),
        )
    for context in contexts:
        em.graph.add((URIRef(context.uri), RDFS.member, node))


def emit_execution_context(em: Emission, context: ExecutionContext) -> None:
    """The deployment: its scene, control period, config resource, and the systems it deploys."""
    node = URIRef(context.uri)
    em.graph.add((node, RDF.type, EXEC.ExecutionContext))
    em.graph.add((node, RDF.type, SSN.Deployment))
    is_simulation = context.platform.kind == "simulation"
    em.graph.add((node, RDF.type, EXEC.Simulation if is_simulation else EXEC.RealWorld))
    em.graph.add((node, EXEC["runs-scene"], URIRef(context.scene.uri)))
    timestep = URIRef(f"{context.uri}.timestep")
    emit_scalar_quantity(em, timestep, float(context.timestep), NS_MM_QUDT_QTY["Time"], DSL_UNITS[context.timestep_unit].iri)
    em.graph.add((node, EXEC.timestep, timestep))
    if context.tick is not None:
        em.graph.add((node, EXEC.tick, Namespace(context.tick_ns.uri)[context.tick.name]))
    if context.config:
        path = Path(context.config).expanduser()
        root = None
        if not path.is_absolute():
            declared_in = Path(get_location(context)["filename"]).resolve()
            root = add_directory_location(em.graph, declared_in.parent)
        em.config_resource = add_file_entity(em.graph, root, path, fmt=MediaType.TOML)
    if is_simulation:
        simulator = context.namespace[context.platform.name.lower()]
        em.graph.add((simulator, RDF.type, SOSA.Platform))
        em.graph.add((simulator, SDO.name, Literal(context.platform.name)))
        em.graph.add((node, SSN.deployedOnPlatform, simulator))
        for modelled_agent in context.scene.modelled_agns:
            em.graph.add((node, SSN.deployedSystem, URIRef(modelled_agent.agn.uri)))
        return
    for binding in context.platform.devices:
        parts, element = [], binding.target
        while element is not None and getattr(element, "name", None):
            parts.append(element.name)
            element = getattr(element, "parent", None)
        # every named ancestor: two targets sharing a name and a parent's name stay apart
        device_name = "-".join(reversed(parts))
        device = URIRef(f"{context.uri}.{device_name}")
        em.graph.add((device, RDF.type, SSN.System))
        em.graph.add((device, SDO.model, Literal(binding.device)))
        em.graph.add((device, EXEC.realizes, URIRef(binding.target.uri)))
        em.graph.add((node, SSN.deployedSystem, device))
