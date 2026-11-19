# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
# Author: Vamsi Kalagaturu
"""Generate a motion specification's one RDF document: its manifest, model and provenance."""

from __future__ import annotations

import json
import logging
import os
import re
from datetime import UTC, datetime
from pathlib import Path
from typing import Any
from uuid import uuid4

from rdf_utils import DatasetFormat
from rdf_utils.constraints import check_shacl_constraints
from rdf_utils.namespace import URL_MM_PROV_EXT_SHACL, URL_MM_PROV_SHACL
from rdflib import Dataset, Graph, URIRef

from motion_spec_dsl.rdf.dataset import build_dataset
from motion_spec_dsl.rdf.provenance import record_generation
from motion_spec_dsl.rdf_parser.manifest import install_metamodel_resolver
from motion_spec_dsl.rdf_parser.vocab import SHAPES

log = logging.getLogger(__name__)

_ANSI = re.compile("\x1b\\[[0-9;]*m")

# What the caller calls a level. Python's own "warning" is a word wider than the column.
_LEVEL_NAMES = {"WARNING": "warn", "CRITICAL": "error"}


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
    dataset_format = DatasetFormat(kwargs.get("format", DatasetFormat.JSON_LD))
    generate(
        model,
        output_dir / f"{Path(model._tx_filename).stem}.{dataset_format.extension}",
        dataset_format,
    )


def generate(model, path: Path, dataset_format: str = DatasetFormat.JSON_LD) -> Dataset:
    """Write the model's one RDF document to PATH and return it as a dataset.

    The document's named graphs are the application manifest, the model and the DSL's
    provenance bundle. DATASET_FORMAT is one of `DatasetFormat`.
    """
    dataset_format = DatasetFormat(dataset_format)
    started = datetime.now(UTC)
    dataset, context = build_dataset(model)
    path.parent.mkdir(parents=True, exist_ok=True)
    manifest = build_manifest(dataset.default_graph)
    document = Dataset(default_union=True)
    document.parse(data=json.dumps(manifest), format="json-ld")
    model_name = URIRef(uuid4().urn)
    model_graph = document.graph(model_name)
    model_graph += dataset.default_graph
    install_metamodel_resolver()
    check_shacl_constraints(
        record_generation(document, model, model_name, started),
        {URL_MM_PROV_SHACL: "turtle", URL_MM_PROV_EXT_SHACL: "turtle"},
    )
    # PROV's published context loses the model's qualified-usage nodes when compacting this graph.
    path.write_text(
        document.serialize(format=dataset_format, indent=2, context=[manifest["@context"], context])
    )
    log.info("wrote %s", path)
    return document
