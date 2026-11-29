# SPDX-License-Identifier: MPL-2.0
"""Every shipped example parses, generates, and conforms to the metamodels' SHACL shapes."""

from __future__ import annotations

from pathlib import Path

import pytest
import rdflib
from coord_dsl.rdf.fsm import get_fsm_graph
from rdf_utils.constraints import check_shacl_constraints
from rdf_utils.resolver import install_resolver
from scene_dsl.rdf.scenex import create_scenex_model_graph

from motion_spec_dsl.gens import generate
from motion_spec_dsl.langs import motion_spec_metamodel
from motion_spec_dsl.vocab import APP

MODELS = Path(__file__).parents[1] / "src" / "motion_spec_dsl" / "models"
NEEDS_ROS = {"07_mobile_base_driving", "08_mobile_base_table_alignment"}


@pytest.mark.parametrize(
    "robmot", list(MODELS.glob("*/*.robmot")), ids=lambda robmot: robmot.parent.name
)
def test_an_example_generates_a_conforming_graph(robmot: Path, tmp_path: Path) -> None:
    if robmot.parent.name in NEEDS_ROS:
        pytest.skip("its base model is in the ROS package eddie_description")
    authored = motion_spec_metamodel().model_from_file(str(robmot))
    dataset = generate(authored, tmp_path / f"{robmot.stem}.ld.json")
    # The shapes span documents: a frame or an event is typed by the scene or FSM graph.
    for imported in authored.imports:
        for document in imported._tx_loaded_models:
            source = Path(document._tx_filename).resolve()
            if source.suffix == ".scenex":
                graph = create_scenex_model_graph(document)
            elif source.suffix == ".fsm":
                graph = get_fsm_graph(document)[0]
            else:
                continue
            named = dataset.graph(rdflib.URIRef(source.as_uri()))
            named += graph

    shapes = {str(o) for _, _, o, _ in dataset.quads((None, APP["constraints"], None, None))}
    install_resolver()
    check_shacl_constraints(dataset, dict.fromkeys(shapes, "turtle"))
