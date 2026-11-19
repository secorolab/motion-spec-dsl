# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
# Author: Vamsi Kalagaturu
"""The DSL's provenance bundle, carried in the document it generates."""

from __future__ import annotations

from datetime import UTC, datetime
from pathlib import Path

from rdf_utils.models.prov import capture_file_prov, create_pkg_bundle, load_transformation_prov
from rdf_utils.models.textx import add_model_prov
from rdflib import Dataset, Graph, URIRef
from textx import get_model

from motion_spec_dsl.classes.motion_spec import ExecutionContext, Model


def record_generation(document: Dataset, model: Model, graph_id: URIRef, started: datetime) -> Graph:
    """Add the DSL's bundle to DOCUMENT: GRAPH_ID generated, from STARTED until now, from MODEL,
    everything it imports and its deployment configs.

    The bundle travels in the document holding GRAPH_ID, which a file named by its content cannot
    name, so it states the graph and not that document.

    Returns:
        The bundle, attributed to the motion_spec_dsl package
    """
    bundle_id, info = create_pkg_bundle(document, "motion_spec_dsl")
    bundle = document.graph(bundle_id)
    roots: dict[Path, URIRef] = {}
    sources = add_model_prov(bundle, model, roots=roots)
    # A deployment config is an authored input, stated relative to the model naming it.
    for spec in model.specs:
        if isinstance(spec, ExecutionContext) and spec.config:
            config = Path(get_model(spec)._tx_filename).parent / Path(spec.config).expanduser()
            sources.add(capture_file_prov(bundle, config, roots=roots))
    load_transformation_prov(
        bundle, sources, [graph_id], info.purl, started=started, ended=datetime.now(UTC)
    )
    return bundle
