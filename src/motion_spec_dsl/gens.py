# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
# Author: Vamsi Kalagaturu
"""Generate a motion specification's one RDF document: its manifest, model and provenance."""

from __future__ import annotations

import json
import logging
import os
import re
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

from rdflib import Dataset, Graph, URIRef

from motion_spec_dsl.rdf.dataset import build_dataset
from motion_spec_dsl.rdf.provenance import PROVENANCE_GRAPH, build_provenance_document
from motion_spec_dsl.rdf_parser.check import validate_provenance
from motion_spec_dsl.rdf_parser.vocab import SHAPES

log = logging.getLogger(__name__)

_ANSI = re.compile("\x1b\\[[0-9;]*m")

# What the caller calls a level. Python's own "warning" is a word wider than the column.
_LEVEL_NAMES = {"WARNING": "warn", "CRITICAL": "error"}

# The model graph is named by this base plus the document's file name.
IMPORT_BASE = "https://secorolab.github.io/"
# Formats that hold named graphs and keep doubles exact; rdflib's TriG rounds them to 7 digits.
GRAPH_FORMATS = {"json-ld": "ld.json", "nquads": "nq"}


class LevelNameFilter(logging.Filter):
    """Gives each record the caller's word for its level, as the caller writes it."""

    def __init__(self, labels: dict[str, str]) -> None:
        super().__init__()
        self.labels = labels

    def filter(self, record: logging.LogRecord) -> bool:
        level = _LEVEL_NAMES.get(record.levelname, record.levelname.lower())
        record.levelname = self.labels.get(level, level)
        return True


def stamp_lines() -> None:
    """Log in the caller's format when it names one, so a toolchain reads as one stream."""
    # textx gives the root logger the bare message and runs the generator in its own process.
    pattern = os.environ.get("MOTION_SPEC_LOG_FORMAT")
    if not pattern or any(isinstance(h, logging.StreamHandler) for h in log.handlers):
        return
    handler = logging.StreamHandler()
    labels = json.loads(os.environ.get("MOTION_SPEC_LOG_LEVELS") or "{}")
    if not handler.stream.isatty():
        pattern = _ANSI.sub("", pattern)
        labels = {level: _ANSI.sub("", label) for level, label in labels.items()}
    handler.setFormatter(logging.Formatter(pattern, datefmt=os.environ.get("MOTION_SPEC_LOG_DATEFMT") or None))
    handler.addFilter(LevelNameFilter(labels))
    log.addHandler(handler)
    log.setLevel(logging.INFO)
    log.propagate = False


def build_manifest(graph: Graph) -> dict[str, Any]:
    """The app manifest: the shapes the model graph is checked against.

    The shapes are those of every vocabulary GRAPH uses, so a model is checked against what it
    states and nothing else.
    """
    terms = {term for triple in graph for term in triple if isinstance(term, URIRef)}
    shapes = {
        shape
        for namespace, files in SHAPES.items()
        if any(term in namespace for term in terms)
        for shape in files
    }
    # Metamodel prefixes resolve through rdf-utils, so the manifest carries no machine paths.
    return {
        "@context": {
            "@version": 1.1,
            "app": "https://comp-rob2b.github.io/metamodels/application/",
            "constraints": {
                "@id": "app:constraints",
                "@type": "@id",
                "@container": "@set",
                "@context": {"@base": "https://comp-rob2b.github.io/metamodels/"},
            },
        },
        "@id": "https://secorolab.github.io/models/generated/",
        "@graph": [{"constraints": list(shapes)}],
    }


def gen_graph(metamodel, model, output_path, overwrite, debug, **kwargs) -> None:
    """textx generator: write the model's document in `format`, JSON-LD by default."""
    del metamodel, overwrite, debug
    stamp_lines()
    output_dir = Path(output_path) if output_path else Path(model._tx_filename).parent
    generate(model, output_dir, kwargs.get("format", "json-ld"))


def generate(
    model, output_dir: Path, graph_format: str = "json-ld", root: Path | None = None
) -> Dataset:
    """Write the model's one RDF document into OUTPUT_DIR and return it as a dataset.

    The document's named graphs are the application manifest, the model and the DSL's
    provenance. GRAPH_FORMAT is one of `GRAPH_FORMATS`. Every file the provenance names is a
    location relative to ROOT, the output directory unless given; a JSON-LD document writes
    ROOT's path once, as the `root` prefix.
    """
    if graph_format not in GRAPH_FORMATS:
        raise ValueError(f"graph format '{graph_format}' is not supported -- use one of {list(GRAPH_FORMATS)}")
    started = datetime.now(timezone.utc)
    dataset, context = build_dataset(model)
    output_dir.mkdir(parents=True, exist_ok=True)
    path = output_dir / f"{Path(model._tx_filename).stem}.{GRAPH_FORMATS[graph_format]}"
    root = (root or output_dir).resolve()
    provenance = build_provenance_document(
        model, [path.name], output_dir, root, (started, datetime.now(timezone.utc))
    )
    validate_provenance(provenance)
    manifest = build_manifest(dataset.default_graph)
    document = Dataset(default_union=True)
    document.parse(data=json.dumps(manifest), format="json-ld")
    model_graph = document.graph(URIRef(IMPORT_BASE + path.name))
    model_graph += dataset.default_graph
    provenance_graph = document.graph(PROVENANCE_GRAPH)
    provenance_graph += provenance
    if graph_format == "json-ld":
        # PROV's published context loses the model's qualified-usage nodes when compacting this graph.
        # The root's path is written once, as a prefix every location compacts to.
        prefixes = [manifest["@context"], context, {"root": f"{root.as_uri()}/"}]
        serialized = document.serialize(format="json-ld", indent=2, context=prefixes)
    else:
        serialized = document.serialize(format=graph_format)
    path.write_text(serialized.decode() if isinstance(serialized, bytes) else serialized)
    log.info("wrote %s", path)
    return document
