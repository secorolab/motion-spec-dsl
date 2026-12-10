# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
# Author: Vamsi Kalagaturu
"""Coordinate-selection policies the DSL declares on its pooled relations
(`geom-coord:has-coordinate-policy`), resolved by rdf-utils `select_coords`."""

from __future__ import annotations

from typing import Any

from rdf_utils.constraints import ConstraintViolation
from rdf_utils.models.geom_rel import OrientationModel, PoseModel, PositionModel
from rdflib.graph import Graph
from rdflib.term import URIRef

from motion_spec_dsl.vocab import GEOM_COORD

COMPONENT_LINKS: dict[str, URIRef] = {
    "position": GEOM_COORD["has-position-coordinate"],
    "orientation": GEOM_COORD["has-orientation-coordinate"],
}


def linked_component_coordinate(
    relation: PositionModel | OrientationModel | PoseModel,
    *,
    graph: Graph,
    coord_id: URIRef | None = None,
    component: str | None = None,
    **kwargs: Any,
) -> list[URIRef]:
    """The coordinate of RELATION the asking pose coordinate COORD_ID links to as its COMPONENT
    ("position" or "orientation").

    A pooled relation's coordinates belong to different poses over the same frames; the pose
    coordinate states its own through `geom-coord:has-position-coordinate` or
    `geom-coord:has-orientation-coordinate`.

    Raises:
        ConstraintViolation: no asking pose coordinate or component, no link, or the linked
            coordinate is not one of the relation's
    """
    if coord_id is None or component not in COMPONENT_LINKS:
        raise ConstraintViolation(
            "geometry",
            f"relation '{relation.id}' chooses among {relation.coordinate_ids} for the pose "
            f"coordinate that asks -- called for '{coord_id}' and component '{component}'",
        )
    chosen = graph.value(coord_id, COMPONENT_LINKS[component], any=False)
    if chosen not in relation.coordinate_ids:
        raise ConstraintViolation(
            "geometry",
            f"pose coordinate '{coord_id}' links {component} coordinate '{chosen}', which is not "
            f"one of relation '{relation.id}': {relation.coordinate_ids}",
        )
    return [chosen]
