# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
# Author: Vamsi Kalagaturu
"""The DSL's provenance graph, and the graph name it carries in the generated document."""

from __future__ import annotations

import os
import pwd
import re
from datetime import datetime, timezone
from pathlib import Path

from rdf_utils.models.prov import (
    add_agent,
    add_file_entity,
    add_relative_location,
    get_pkg_info,
    load_pkg_prov,
    load_transformation_prov,
)
from rdf_utils.models.vocab import URI_PROV_EXT_TYPE_SPECIFICATION
from rdflib import Graph, Literal, URIRef
from rdflib.namespace import PROV, RDF, Namespace
from textx import get_model
from textx.scoping import get_included_models

from motion_spec_dsl.classes.motion_spec import ExecutionContext, Model

_UNSLUGGED = re.compile(r"[^A-Za-z0-9_.-]+")

DSLPROV = Namespace("https://secorolab.github.io/motion-spec-dsl/provenance/")
# Agents and files are one IRI each across coord-dsl's, motion-spec's and this document.
MSPROV = Namespace("https://secorolab.github.io/motion-spec/provenance/")
PROVENANCE_GRAPH = MSPROV["graph/dsl"]


def file_mtime(path: Path) -> datetime | None:
    """When the file last changed, or None while it is still being written."""
    if not path.exists():
        return None
    return datetime.fromtimestamp(path.stat().st_mtime, timezone.utc)


def build_provenance_document(
    model: Model,
    artifact_names: list[str],
    output_dir: Path,
    root: Path,
    span: tuple[datetime, datetime],
) -> Graph:
    """The DSL's own provenance: who authored each source and what motion-spec-dsl made of them."""
    paths = {Path(included._tx_filename).resolve(): None for included in get_included_models(model)}
    # A deployment config is an authored input, stated relative to the model naming it.
    for spec in model.specs:
        if isinstance(spec, ExecutionContext) and spec.config:
            paths[(Path(get_model(spec)._tx_filename).resolve().parent / spec.config).resolve()] = None
    graph = Graph()
    source_ids = []
    for source in paths:
        source_id = MSPROV[f"entity/source/{_UNSLUGGED.sub('_', source.name).strip('_') or 'item'}"]
        source_ids.append(source_id)
        activity = MSPROV[f"activity/specification/{_UNSLUGGED.sub('_', source.name).strip('_') or 'item'}"]
        uid = source.stat().st_uid
        try:
            owner = pwd.getpwuid(uid).pw_name
        except KeyError:
            owner = str(uid)
        # The file's OS account is all a source file can say of its author.
        person = MSPROV[f"agent/os-account/{_UNSLUGGED.sub('_', owner).strip('_') or 'item'}"]
        add_agent(graph, person, (PROV.Person,), name=owner)
        location = URIRef(f"{source_id}/location")
        add_relative_location(graph, location, os.path.relpath(source, root.resolve()), root)
        add_file_entity(graph, source_id, location=location, generated_by=activity)
        graph.add((activity, RDF.type, PROV.Activity))
        graph.add((activity, RDF.type, URI_PROV_EXT_TYPE_SPECIFICATION))
        graph.add((activity, PROV.wasAssociatedWith, person))
        graph.add((activity, PROV.endedAtTime, Literal(file_mtime(source))))
    agent = MSPROV["agent/motion_spec_dsl"]
    load_pkg_prov(graph, agent, *get_pkg_info("motion_spec_dsl"))
    stem = _UNSLUGGED.sub("_", Path(model._tx_filename).stem).strip("_") or "item"
    activity = DSLPROV[f"activity/jsonld_generation/{stem}"]
    target_ids = []
    for name in artifact_names:
        path = (output_dir / name).resolve()
        target_id = MSPROV[f"entity/generated/{_UNSLUGGED.sub('_', path.name).strip('_') or 'item'}"]
        # The document carries this graph, so its own write time is not yet known.
        location = URIRef(f"{target_id}/location")
        add_relative_location(graph, location, os.path.relpath(path, root.resolve()), root)
        add_file_entity(graph, target_id, location=location, generated_by=activity)
        target_ids.append(target_id)
    load_transformation_prov(graph, activity, source_ids, target_ids, agent, *span)
    return graph
