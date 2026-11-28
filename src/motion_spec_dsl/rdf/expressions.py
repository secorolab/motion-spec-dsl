# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
# Author: Vamsi Kalagaturu
"""Quantity expressions as ALGO operator chains, and the nodes context references resolve to."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any

from rdf_utils.namespace import NS_MM_QUDT_UNIT as QUDT_UNIT
from rdflib.namespace import RDF
from rdflib.term import Node, URIRef
from textx import get_location
from textx.exceptions import TextXSemanticError

from motion_spec_dsl.classes.constraints import ANGLE_VIEW_FORMS
from motion_spec_dsl.classes.context import (
    BODY_LINE_DISTANCE_OP,
    ConfigValue,
    ContextDeclarationType,
    ContextQuantity,
    ContextRef,
    Measure,
    QOpNode,
    QuantityType,
    ReferenceGeneratorType,
    ReferenceValue,
    WorldQuantity,
    op_tree,
)
from motion_spec_dsl.classes.coordinates import PoseCoordinate
from motion_spec_dsl.classes.dimensions import VECTOR_COMPONENT_TYPE, infer, leaf_type
from motion_spec_dsl.classes.units import DSL_UNITS, QUDT_KIND_BY_QUANTITY_TYPE
from motion_spec_dsl.classes.views import (
    POSE_KINDS,
    context_subspace_kind,
    leaf_gradient,
)
from motion_spec_dsl.rdf.common import AXIS_VECTORS, alignment_id, scalar_id
from motion_spec_dsl.rdf.emission import (
    Emission,
    OperandKey,
    add_quantity,
    emit_quantity_kind,
    emit_scalar_quantity,
)
from motion_spec_dsl.rdf.geometry import emit_direction_coordinate, map_view, view_node
from motion_spec_dsl.rdf.model import SCALAR_UNIT
from motion_spec_dsl.rdf.plans import (
    GeometricDistancePlan,
    derived_scalar_quantity,
    derived_scalar_spec,
)
from motion_spec_dsl.vocab import (
    ALGO_EXT,
    GEOM_COORD,
    GEOM_OP,
    GEOM_OP_EXT,
    MAP,
    MAP_EXT,
    QUDT_SCHEMA,
)

POSE_PART_SUBSPACES = {"position": MAP_EXT.position, "orientation": MAP_EXT.orientation}
COMPOSITE_PART_VIEWS: dict[tuple[ContextDeclarationType, str], tuple[URIRef, URIRef]] = {
    (QuantityType.VelocityTwist, "linvel"): (MAP_EXT.VelocityTwistCoordinateView, MAP["linear-velocity"]),
    (QuantityType.VelocityTwist, "angvel"): (MAP_EXT.VelocityTwistCoordinateView, MAP["angular-velocity"]),
    (QuantityType.AccelerationTwist, "linacc"): (
        MAP_EXT.AccelerationTwistCoordinateView,
        MAP["linear-acceleration"],
    ),
    (QuantityType.AccelerationTwist, "angacc"): (
        MAP_EXT.AccelerationTwistCoordinateView,
        MAP["angular-acceleration"],
    ),
    (QuantityType.Wrench, "force"): (MAP_EXT.WrenchCoordinateView, MAP.force),
    (QuantityType.Wrench, "torque"): (MAP_EXT.WrenchCoordinateView, MAP.torque),
}
OP_TYPES = {
    "add": ALGO_EXT.Addition,
    "multiply": ALGO_EXT.Multiplication,
    "subtract": ALGO_EXT.Subtraction,
    "divide": ALGO_EXT.Division,
}


@dataclass(frozen=True)
class ExpressionPlan:
    """A controlled expression's unit gradient and angular companion, the norm both were divided by,
    and the frame they are stated in."""

    gradient: URIRef
    moment: URIRef | None
    norm: URIRef
    frame: Node


def emit_op_tree(
    em: Emission, tree: QOpNode, owner: Any, stem: URIRef, out_node: URIRef, path: str = ""
) -> None:
    """The operator chain computing TREE into OUT_NODE; interior results are named by DFS position."""
    op_node = URIRef(f"{stem}-{tree.op}-{path}" if path else f"{stem}-{tree.op}")
    operand_nodes = []
    for index, operand in enumerate(tree.operands):
        child_path = f"{path}-{index}" if path else str(index)
        if not isinstance(operand, QOpNode):
            operand_nodes.append(emit_expr_leaf(em, operand, owner, f"expr-{child_path}"))
            continue
        operand_out = URIRef(f"{stem}-{operand.op}-{child_path}-out")
        em.operand_outputs[OperandKey(stem, child_path)] = operand_out
        emit_op_tree(em, operand, owner, stem, operand_out, child_path)
        quantity_type = infer(operand)
        em.graph.add((operand_out, RDF.type, QUDT_SCHEMA.Quantity))
        emit_quantity_kind(em, operand_out, QUDT_KIND_BY_QUANTITY_TYPE[quantity_type])
        em.graph.add((operand_out, QUDT_SCHEMA.unit, SCALAR_UNIT.get(quantity_type, QUDT_UNIT.UNITLESS)))
        operand_nodes.append(operand_out)
    em.graph.add((op_node, RDF.type, OP_TYPES[tree.op]))
    if tree.op == "subtract":
        em.graph.add((op_node, ALGO_EXT.minuend, operand_nodes[0]))
        em.graph.add((op_node, ALGO_EXT.subtrahend, operand_nodes[1]))
    elif tree.op == "divide":
        em.graph.add((op_node, ALGO_EXT.dividend, operand_nodes[0]))
        em.graph.add((op_node, ALGO_EXT.divisor, operand_nodes[1]))
    else:
        for operand_node in operand_nodes:
            em.graph.add((op_node, ALGO_EXT["in"], operand_node))
    em.graph.add((op_node, ALGO_EXT.out, out_node))


def emit_expr_leaf(em: Emission, leaf: Any, owner: Any, suffix: str) -> URIRef:
    """An expression leaf's node: a world quantity's view, or a context reference typed as inferred."""
    if isinstance(leaf.quantity, WorldQuantity):
        return view_node(em, leaf, owner)
    return emit_context_ref_node(em, leaf, owner, suffix, leaf_type(leaf))


def emit_context_ref_view_node(em: Emission, quantity: ContextQuantity, subspace: str | None, axis: str | None) -> URIRef:
    """The scalar and map:View for a subspace of a context quantity, emitted once.

    A whole position or orientation is named by its view; every other subspace by its scalar.
    """
    scalar_kind = context_subspace_kind(quantity, subspace, axis)
    if scalar_kind is None:
        raise TextXSemanticError(
            f"'{quantity.name}' is a {quantity.type}, which has no '{subspace}' to read",
            **get_location(quantity),
        )
    is_pose_part = quantity.type in POSE_KINDS and subspace in POSE_PART_SUBSPACES
    part = None
    if subspace is None:
        view_type, view_subspace = None, None
    elif is_pose_part:
        view_type, view_subspace = MAP_EXT.PoseCoordinateView, POSE_PART_SUBSPACES[subspace]
        part = subspace
    else:
        view_type, view_subspace = COMPOSITE_PART_VIEWS[(quantity.type, subspace)]
    suffix = ".".join(part for part in (subspace, axis) if part is not None)
    node = URIRef(f"{quantity.uri}.{suffix}")
    position = quantity.value.position if isinstance(quantity.value, PoseCoordinate) else None
    if (
        is_pose_part
        and subspace == "position"
        and axis is not None
        and position is not None
        and position.ref is None
        and any(element.ref is not None for element in position.coords.values)
    ):
        element = position.coords.values["xyz".index(axis)]
        if element.ref is not None:
            return emit_context_ref_node(em, element.ref, quantity, axis)
        return node
    path = quantity.type == ReferenceGeneratorType.Path
    super_node = URIRef(f"{quantity.uri}/reference") if path else URIRef(quantity.uri)
    view_target = node
    component = None
    if part is not None and axis is None:
        owns_parts = isinstance(quantity.value, (PoseCoordinate, ConfigValue))
        component = (em.pose_parts[(URIRef(quantity.uri), part)] if owns_parts else super_node, part)
        if component in em.component_views:
            return em.component_views[component]
        view_target = em.component_relations[component]
    if view_target == node:
        add_quantity(em, node, scalar_kind)
    view = URIRef(f"{quantity.uri}.view-{suffix}")
    if view not in em.emitted_views:
        typed = view_type if axis is None or quantity.type not in POSE_KINDS else None
        map_view(em, view, typed, super_node, view_target, view_subspace, axis)
    if component is not None:
        em.component_views.setdefault(component, view)
        return view
    return view_target


def emit_context_ref_node(
    em: Emission, ref: ContextRef, owner: Any, suffix: str, scalar_kind: Any = None
) -> URIRef:
    """A context reference's node: its literal, its expression, a subspace view, or the quantity.

    SCALAR_KIND types a literal when OWNER is no typed quantity, a motion for a threshold.
    """
    if isinstance(ref.bare, Measure):
        kind = scalar_kind if scalar_kind is not None else owner.type
        return emit_scalar_quantity(
            em,
            owner.derived_uri(suffix),
            ref.bare.value,
            QUDT_KIND_BY_QUANTITY_TYPE[kind],
            DSL_UNITS[ref.bare.unit].iri,
        )
    if isinstance(ref, ContextRef) and ref.expr is not None:
        tree = op_tree(ref.expr)
        if not isinstance(tree, QOpNode):
            return emit_expr_leaf(em, tree, owner, suffix)
        inferred = infer(tree)
        root = owner.derived_uri(suffix)
        emit_op_tree(em, tree, owner, root, root)
        em.graph.add((root, RDF.type, QUDT_SCHEMA.Quantity))
        emit_quantity_kind(em, root, QUDT_KIND_BY_QUANTITY_TYPE[inferred])
        em.graph.add((root, QUDT_SCHEMA.unit, SCALAR_UNIT.get(inferred, QUDT_UNIT.UNITLESS)))
        return root
    # a world quantity read through a reference value's single leaf, its selector kept
    if not isinstance(ref.quantity, ContextQuantity):
        if ref.subspace is not None or ref.axis is not None:
            return view_node(em, ref, owner)
        return URIRef(ref.quantity.uri)
    quantity = ref.quantity.resolved
    axis = str(ref.axis) if ref.axis is not None else None
    if ref.subspace is None and axis is not None and quantity.type not in VECTOR_COMPONENT_TYPE:
        raise TextXSemanticError(
            f"'{quantity.name}' is a {quantity.type} with no axis components -- a bare "
            f"'.{axis}' selects one axis of a direction, vector, position, "
            "linear-velocity, force or torque",
            **get_location(ref),
        )
    if ref.subspace is not None or axis is not None:
        subspace = str(ref.subspace) if ref.subspace is not None else None
        return emit_context_ref_view_node(em, quantity, subspace, axis)
    value = quantity.value
    if isinstance(value, ReferenceValue) and not isinstance(op_tree(value.expr), QOpNode):
        return emit_context_ref_node(em, value.source, owner, suffix, scalar_kind)
    if quantity.type == ReferenceGeneratorType.Path:
        return URIRef(f"{quantity.uri}/reference")
    return URIRef(quantity.uri)


def vector_op(em: Emission, op_type: URIRef, inputs: list, out: URIRef) -> URIRef:
    """OUT as the result of one ALGO operator over INPUTS, a direction in the one frame the
    directions among them are seen in.

    Raises:
        TextXSemanticError: the directions are seen in different frames, so combining their
            coordinates would add vectors of different bases.
    """
    frames = {
        frame for _predicate, node in inputs if (frame := em.graph.value(node, GEOM_COORD["as-seen-by"]))
    }
    if len(frames) != 1:
        raise TextXSemanticError(
            f"the gradient terms combined into '{out}' are seen in {len(frames)} frames "
            f"({', '.join(frames)}) -- an expression's terms are moved in one frame"
        )
    (frame,) = frames
    emit_direction_coordinate(em, out, frame)
    op_node = URIRef(f"{out}-op")
    em.graph.add((op_node, RDF.type, op_type))
    for predicate, node in inputs:
        em.graph.add((op_node, predicate, node))
    em.graph.add((op_node, ALGO_EXT.out, out))
    return out


def leaf_gradient_term(em: Emission, node: Any, part: str, name: URIRef, owner: Any, world_quantities: dict):
    """A leaf's gradient (or angular companion), None where the motion does not move it.

    A world-quantity leaf's gradient is its axis as NAME; a spec scalar's is its derived view's
    gradient, whose moment only a body-line distance has.
    """
    gradient = leaf_gradient(node, world_quantities)
    if gradient is None:
        return None
    frame = URIRef(gradient[0])
    quantity = node.quantity.resolved
    if not isinstance(quantity, ContextQuantity):
        if part == "moment":
            return None
        emit_direction_coordinate(em, name, frame, AXIS_VECTORS[str(node.axis)])
        return name
    derived = derived_scalar_spec(em, quantity)
    target = derived_scalar_quantity(em, quantity, world_quantities)
    if derived.view_form in ANGLE_VIEW_FORMS:
        gradient_id = f"{alignment_id(target, derived)}-gradient"
    else:
        gradient_id = f"{scalar_id(target, derived.view_subspace, None)}-gradient"
    plan = em.view_plans.get(derived)
    is_body_line = isinstance(plan, GeometricDistancePlan) and plan.op_type == BODY_LINE_DISTANCE_OP
    if part == "moment" and not is_body_line:
        return None
    term = derived.motion.derived_uri(gradient_id if part == "gradient" else f"{gradient_id}-moment")
    emit_direction_coordinate(em, term, frame)
    return term


def gradient_term(em: Emission, node: Any, part: str, stem: URIRef, path: str, owner: Any, world_quantities: dict):
    """NODE's gradient, or for PART `moment` its angular companion, emitted under STEM; None where
    the motion does not move NODE."""
    name = URIRef(f"{stem}-{part}-{path or 'root'}")
    if not isinstance(node, QOpNode):
        return leaf_gradient_term(em, node, part, name, owner, world_quantities)
    operand_paths = [f"{path}-{index}" if path else str(index) for index in range(len(node.operands))]
    gradients = [
        gradient_term(em, operand, part, stem, operand_path, owner, world_quantities)
        for operand, operand_path in zip(node.operands, operand_paths)
    ]
    values = [
        em.operand_outputs[OperandKey(stem, operand_path)]
        if isinstance(operand, QOpNode)
        else emit_expr_leaf(em, operand, owner, f"expr-{operand_path}")
        for operand, operand_path in zip(node.operands, operand_paths)
    ]
    if node.op == "multiply":
        # product rule
        terms = [
            vector_op(
                em,
                ALGO_EXT.Multiplication,
                [(ALGO_EXT["in"], other) for other in values[:index] + values[index + 1 :]]
                + [(ALGO_EXT["in"], gradient)],
                URIRef(f"{name}-product-{index}"),
            )
            for index, gradient in enumerate(gradients)
            if gradient is not None
        ]
    elif node.op == "divide" and gradients[0] is not None:
        terms = [
            vector_op(
                em,
                ALGO_EXT.Division,
                [(ALGO_EXT.dividend, gradients[0]), (ALGO_EXT.divisor, values[1])],
                URIRef(f"{name}-quotient"),
            )
        ]
    elif node.op == "subtract" and gradients[1] is not None:
        minus_one = emit_scalar_quantity(
            em,
            URIRef(f"{stem}-minus-one"),
            -1.0,
            QUDT_KIND_BY_QUANTITY_TYPE[QuantityType.Dimensionless],
            QUDT_UNIT.UNITLESS,
        )
        negated = vector_op(
            em,
            ALGO_EXT.Multiplication,
            [(ALGO_EXT["in"], minus_one), (ALGO_EXT["in"], gradients[1])],
            URIRef(f"{name}-negated"),
        )
        terms = [term for term in (gradients[0], negated) if term is not None]
    else:
        terms = [gradient for gradient in gradients if gradient is not None]
    if len(terms) < 2:
        return next(iter(terms), None)
    return vector_op(em, ALGO_EXT.Addition, [(ALGO_EXT["in"], term) for term in terms], name)


def emit_expression_gradient(em: Emission, tree: QOpNode, stem: URIRef, owner: Any, world_quantities: dict) -> None:
    """The unit gradient a controlled expression is driven along, and the norm it was divided by.

    An expression's gradient is the same arithmetic over its terms' gradients -- a sum's is the sum
    of its terms', a product's the product rule's, a quotient's the dividend's over the divisor --
    so it is emitted as that arithmetic and recomputed every cycle: a derived scalar's own gradient
    moves with the robot. A body-fixed line also sweeps an angular term, combined the same way. The
    expression's top operator names the result, as a geometric operator names the gradient of the
    value it writes.
    """
    if stem in em.expression_plans:
        return
    gradient = gradient_term(em, tree, "gradient", stem, "", owner, world_quantities)
    if gradient is None:
        raise TextXSemanticError(
            f"'{owner.name}' controls an expression with no term the motion moves -- it is driven "
            "along its terms' gradient",
            **get_location(owner),
        )
    moment = gradient_term(em, tree, "moment", stem, "", owner, world_quantities)
    frame = next(em.graph.objects(gradient, GEOM_COORD["as-seen-by"]))
    norm = URIRef(f"{stem}-gradient-norm")
    add_quantity(em, norm, QuantityType.Dimensionless)
    norm_op = URIRef(f"{norm}-op")
    em.graph.add((norm_op, RDF.type, GEOM_OP_EXT.VectorNorm))
    em.graph.add((norm_op, GEOM_OP["in"], gradient))
    em.graph.add((norm_op, GEOM_OP_EXT.norm, norm))
    top_op = URIRef(f"{stem}-{tree.op}")
    em.graph.add((top_op, GEOM_OP_EXT.norm, norm))
    units = {}
    for suffix, total in (("gradient", gradient), ("gradient-moment", moment)):
        if total is None:
            continue
        units[suffix] = vector_op(
            em,
            ALGO_EXT.Division,
            [(ALGO_EXT.dividend, total), (ALGO_EXT.divisor, norm)],
            URIRef(f"{stem}-{suffix}"),
        )
        em.graph.add((top_op, GEOM_OP_EXT[suffix], units[suffix]))
    em.expression_plans[stem] = ExpressionPlan(
        units["gradient"], units.get("gradient-moment"), norm, frame
    )
