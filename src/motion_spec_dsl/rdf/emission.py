# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
# Author: Vamsi Kalagaturu
"""The state one emission shares, and the node typing every emitter uses.

Resolution is kept apart from writing: plans and indexes are filled once and read during
emission.
"""

from __future__ import annotations

from typing import Any, NamedTuple

from rdf_utils.namespace import NS_MM_QUDT_UNIT as QUDT_UNIT
from rdflib.graph import Graph
from rdflib.namespace import RDF, XSD
from rdflib.term import Literal, URIRef
from scene_dsl.classes.geom import Frame
from scene_dsl.classes.ktree import KinematicTreeInstance, KinematicTreeTemplate
from textx import get_children, get_children_of_type, get_location, get_parent_of_type
from textx.exceptions import TextXSemanticError
from textx.scoping import get_included_models

from motion_spec_dsl.classes.constraint_handler import ConstraintHandler, ControllerEntry
from motion_spec_dsl.classes.constraints import (
    ConstraintSpecification,
    EqualityConstraint,
    ViewForm,
)
from motion_spec_dsl.classes.context import (
    ContextQuantity,
    QuantityType,
    ReferenceGeneratorType,
    WorldGravity,
    WorldQuantities,
    WorldQuantity,
    WorldQuantityType,
)
from motion_spec_dsl.classes.motion_spec import ContextSpec, ExecutionContext, Model, ToleranceDefaults
from motion_spec_dsl.classes.units import QUDT_KIND_BY_QUANTITY_TYPE, STRUCTURAL_KIND_BY_QUANTITY_TYPE
from motion_spec_dsl.rdf.model import GRAPH_BINDINGS, SCALAR_UNIT
from motion_spec_dsl.vocab import GEOM_COORD, GEOM_ENT, QUDT_QKIND, QUDT_SCHEMA, ROS


class DerivedScalarDeclaration(NamedTuple):
    """A derived scalar declared in a motion's scope, with that scope's world quantities."""

    declaration: ContextQuantity
    node: URIRef
    world_quantities: WorldQuantities


class OperandKey(NamedTuple):
    """An operand of an expression's op tree: the tree's stem and its depth-first path."""

    stem: URIRef
    path: str


class Emission:
    """What one graph's emission resolves once and remembers: plans, indexes, emitted nodes."""

    def __init__(self, model: Model, graph: Graph) -> None:
        self.included_models = get_included_models(model)
        self.graph = graph
        for prefix, namespace in GRAPH_BINDINGS:
            graph.bind(prefix, namespace)
        specs = [spec for included in self.included_models if isinstance(included, Model) for spec in included.specs]
        self.handlers = [spec for spec in specs if isinstance(spec, ConstraintHandler)]
        self.execution_contexts = [spec for spec in specs if isinstance(spec, ExecutionContext)]
        # by IRI: emitters hold the frames they name as IRIs; scene-dsl states their origins
        # an instanced tree's frames are copied from its template, so no parse reaches them
        self.scene_frames: dict[str, Frame] = {
            str(frame.uri): frame
            for included in self.included_models
            for frame in [
                *(
                    frame
                    for frame in get_children(lambda obj: isinstance(obj, Frame), included)
                    if get_parent_of_type(KinematicTreeTemplate, frame) is None
                ),
                *(
                    frame
                    for tree in get_children_of_type(KinematicTreeInstance, included)
                    for body in tree.bodies
                    for frame in body.frames
                ),
            ]
        }
        self.shared_contexts = [
            ctx for spec in specs if isinstance(spec, ContextSpec) for ctx in spec.context
        ]
        gravities = [
            item
            for ctx in self.shared_contexts
            if ctx.name == "world"
            for item in ctx.declaration
            if isinstance(item, WorldGravity)
        ]
        if len(gravities) > 1:
            raise TextXSemanticError(
                f"gravity is stated {len(gravities)} times -- the world is in one field",
                **get_location(gravities[1]),
            )
        self.tolerance_defaults = {
            entry.kind: entry.band
            for spec in specs
            if isinstance(spec, ToleranceDefaults)
            for entry in spec.defaults
        }
        self.view_plans: dict[ConstraintSpecification, Any] = {}
        self.derived_scalar_carriers: dict[ContextQuantity, WorldQuantity] = {}
        self.derived_scalar_specs: dict[Any, ConstraintSpecification] = {}
        self.derived_scalar_declarations: list[DerivedScalarDeclaration] = []
        # shared context quantities whose triples no motion's world quantities shape: once each
        self.emitted_context_quantities: set[URIRef] = set()
        self.direction_poses: dict[URIRef, URIRef] = {}
        self.pose_frames: dict[URIRef, tuple[URIRef, URIRef, URIRef]] = {}
        # relations pool by frame pair
        self.component_relations: dict[tuple[URIRef, str], URIRef] = {}
        self.component_views: dict[tuple[URIRef, str], URIRef] = {}
        self.config_resource: URIRef | None = None
        self.controller_by_spec: dict[ConstraintSpecification, ControllerEntry] = {}
        self.profiled_controller_by_spec: dict[ConstraintSpecification, ControllerEntry] = {}
        self.generated_references: dict[ConstraintSpecification, URIRef] = {}
        self.constraint_quantities: dict[ConstraintSpecification, URIRef] = {}
        self.driven_quantities: set[Any] = set()
        for handler in self.handlers:
            for item in handler.controllers:
                controller = item.resolved
                spec = controller.params.constraint.constraint
                # one constraint node: a controller-made reference cannot be stated twice
                other = self.controller_by_spec.setdefault(spec, controller)
                reference_quantity = (
                    spec.expr.reference.quantity if isinstance(spec.expr, EqualityConstraint) else None
                )
                generates_reference = controller.params.profile is not None or (
                    isinstance(reference_quantity, ContextQuantity)
                    and reference_quantity.resolved.type == ReferenceGeneratorType.Admittance
                )
                if other is not controller and (generates_reference or other.params.profile is not None):
                    raise TextXSemanticError(
                        f"constraint '{spec.name}' is driven by controllers '{other.name}' and "
                        f"'{controller.name}', and its reference comes from a controller's profile "
                        "or admittance -- the constraint states one reference; alias one controller",
                        **get_location(item),
                    )
                normed = spec.view.quantity if spec.view_form == ViewForm.Norm else None
                if (
                    other is not controller
                    and isinstance(normed, WorldQuantity)
                    and normed.type == WorldQuantityType.VelocityTwist
                ):
                    raise TextXSemanticError(
                        f"speed '{spec.name}' is driven by controllers '{other.name}' and "
                        f"'{controller.name}' -- a speed is driven along one controller's "
                        "`along` direction; drive it with one controller, or alias it",
                        **get_location(item),
                    )
                if controller.params.profile is not None:
                    self.profiled_controller_by_spec[spec] = controller
                driven_quantity = spec.view.quantity
                self.driven_quantities.add(driven_quantity.resolved if isinstance(driven_quantity, ContextQuantity) else driven_quantity)
        # position and orientation relations only: a pose relation's coordinates need no policy
        self.relation_coordinates: dict[URIRef, set[URIRef]] = {}
        # controllers name it before the solver is emitted
        self.solver_nodes: dict[tuple[ConstraintHandler, Any], URIRef] = {
            (handler, item.resolved): handler.derived_uri(f"{item.resolved.name}-{handler.name}")
            for handler in self.handlers
            for item in handler.solvers
        }
        self.expression_plans: dict[URIRef, Any] = {}
        self.emitted_angle_ops: dict[URIRef, URIRef | None] = {}
        self.emitted_geometric_distance_ops: dict[str, URIRef] = {}
        # the gradient a constraint's scalar is driven along: a force's line of action, a moment's axis
        self.gradient_nodes: dict[ConstraintSpecification, URIRef] = {}
        self.signal_axes: dict[URIRef, tuple[str, str | None]] = {}
        # by norm scalar: the direction a pose position's distance grows along
        self.norm_directions: dict[URIRef, URIRef] = {}
        self.pose_parts: dict[tuple[URIRef, str], URIRef] = {}
        self.path_references: dict[Any, URIRef] = {}
        self.followed_paths: dict[Any, tuple[URIRef, URIRef, dict[str, URIRef]]] = {}
        self.operand_outputs: dict[OperandKey, URIRef] = {}
        self.linear_distance_relations: dict[tuple[str, str], URIRef] = {}
        self.angular_distance_relations: dict[tuple[str, str], URIRef] = {}


def emit_quantity_kind(em: Emission, node: URIRef, qkind: URIRef) -> None:
    """Link NODE's QUDT kind, an individual."""
    # angle shapes check kinds with sh:class
    if qkind == QUDT_QKIND.PlaneAngle:
        em.graph.add((node, RDF.type, qkind))
    em.graph.add((node, QUDT_SCHEMA.hasQuantityKind, qkind))


def emit_quantity_type_kind(em: Emission, node: URIRef, quantity_type: Any) -> None:
    """Link NODE's kind for QUANTITY_TYPE: a composite's structural kind, a class NODE is an
    instance of too, else its QUDT kind."""
    structural_kind = STRUCTURAL_KIND_BY_QUANTITY_TYPE.get(quantity_type)
    if structural_kind is None:
        emit_quantity_kind(em, node, QUDT_KIND_BY_QUANTITY_TYPE[quantity_type])
        return
    em.graph.add((node, RDF.type, structural_kind))
    em.graph.add((node, QUDT_SCHEMA.hasQuantityKind, structural_kind))


def emit_scalar_quantity(
    em: Emission, node: URIRef, value: float, qkind: URIRef | None, unit: URIRef
) -> URIRef:
    """A unit-bearing qudt:Quantity holding one number."""
    em.graph.add((node, RDF.type, QUDT_SCHEMA.Quantity))
    if qkind is not None:
        emit_quantity_kind(em, node, qkind)
    em.graph.add((node, QUDT_SCHEMA.unit, unit))
    em.graph.add((node, QUDT_SCHEMA.value, Literal(float(value), datatype=XSD.double)))
    return node


def add_quantity(em: Emission, node: URIRef, scalar_type: Any, qkind: URIRef | None = None) -> None:
    """Type NODE as a quantity of SCALAR_TYPE, with its kind (QKIND, a QUDT kind, if given) and
    canonical unit."""
    em.graph.add((node, RDF.type, QUDT_SCHEMA.Quantity))
    if scalar_type == QuantityType.Distance:
        em.graph.add((node, RDF.type, GEOM_COORD.LinearDistanceCoordinate))
    if scalar_type == QuantityType.Vector:
        em.graph.add((node, RDF.type, GEOM_ENT.Vector))
    if qkind is None:
        emit_quantity_type_kind(em, node, scalar_type)
    else:
        emit_quantity_kind(em, node, qkind)
    em.graph.add((node, QUDT_SCHEMA.unit, SCALAR_UNIT.get(scalar_type, QUDT_UNIT.UNITLESS)))


def emit_ros_interface(em: Emission, node: URIRef, rdf_type: URIRef, interface: Any) -> None:
    """NODE as a ROS action or topic on INTERFACE's channel, carrying its message type."""
    em.graph.add((node, RDF.type, rdf_type))
    em.graph.add((node, ROS["channel-name"], Literal(interface.channel_name)))
    em.graph.add((node, ROS["type-name"], Literal(interface.type_name)))
