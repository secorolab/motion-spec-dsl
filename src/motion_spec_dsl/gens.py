# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
# Author: Vamsi Kalagaturu
"""Generate a motion specification's one RDF document: its manifest, model and provenance."""

from __future__ import annotations

import json
import logging
import os
import re
from pathlib import Path

from rdf_utils import DatasetFormat
from rdf_utils.constraints import check_shacl_constraints
from rdf_utils.models.prov import capture_file_prov, create_pkg_bundle, load_transformation_prov
from rdf_utils.models.textx import record_model_to_graph
from rdf_utils.namespace import URL_MM_PROV_EXT_SHACL, URL_MM_PROV_SHACL
from rdf_utils.resolver import install_resolver
from rdflib import PROV, TIME, Dataset, URIRef
from textx import get_location

from motion_spec_dsl.classes.motion_spec import ExecutionContext
from motion_spec_dsl.rdf.dataset import create_motion_spec_model_graph
from motion_spec_dsl.vocab import SHAPES

log = logging.getLogger(__name__)

ANSI = re.compile("\x1b\\[[0-9;]*m")

# "warning" is wider than the level column
LEVEL_NAMES = {"WARNING": "warn", "CRITICAL": "error"}


class LevelNameFilter(logging.Filter):
    """Gives each record the caller's word for its level, as the caller writes it."""

    def __init__(self, labels: dict[str, str]) -> None:
        super().__init__()
        self.labels = labels

    def filter(self, record: logging.LogRecord) -> bool:
        level = LEVEL_NAMES.get(record.levelname, record.levelname.lower())
        record.levelname = self.labels.get(level, level)
        return True


def gen_graph(metamodel, model, output_path, overwrite, debug, **kwargs) -> None:
    """textx generator: write the model's document in `format`, JSON-LD by default."""
    del metamodel, overwrite, debug
    # textx runs this in its own process with a bare root logger
    pattern = os.environ.get("MOTION_SPEC_LOG_FORMAT")
    if pattern and not any(isinstance(h, logging.StreamHandler) for h in log.handlers):
        handler = logging.StreamHandler()
        labels = json.loads(os.environ.get("MOTION_SPEC_LOG_LEVELS") or "{}")
        if not handler.stream.isatty():
            pattern = ANSI.sub("", pattern)
            labels = {level: ANSI.sub("", label) for level, label in labels.items()}
        handler.setFormatter(logging.Formatter(pattern, datefmt=os.environ.get("MOTION_SPEC_LOG_DATEFMT") or None))
        handler.addFilter(LevelNameFilter(labels))
        log.addHandler(handler)
        log.setLevel(logging.INFO)
        log.propagate = False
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
    document = Dataset(default_union=True)
    bundle_id, info = create_pkg_bundle(document, "motion_spec_dsl")
    graph_id = record_model_to_graph(model, document, bundle_id, info.purl, create_motion_spec_model_graph)
    bundle = document.graph(bundle_id)
    roots: dict[Path, URIRef] = {}
    configs = {
        capture_file_prov(
            bundle, Path(get_location(spec)["filename"]).parent / Path(spec.config).expanduser(), roots=roots
        )
        for spec in model.specs
        if isinstance(spec, ExecutionContext) and spec.config
    }
    activity = bundle.value(graph_id, PROV.wasGeneratedBy)
    started = bundle.value(activity, TIME.hasBeginning)
    ended = bundle.value(activity, TIME.hasEnd)
    assert isinstance(activity, URIRef) and isinstance(started, URIRef) and isinstance(ended, URIRef)
    load_transformation_prov(
        bundle, configs, [graph_id], info.purl, activity_id=activity, started=started, ended=ended
    )
    path.parent.mkdir(parents=True, exist_ok=True)
    terms = {term for triple in document.graph(graph_id) for term in triple if isinstance(term, URIRef)}
    shapes = {
        shape
        for namespace, files in SHAPES.items()
        if any(term in namespace for term in terms)
        for shape in files
    }
    manifest = {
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
    document.parse(data=json.dumps(manifest), format="json-ld")
    install_resolver()
    check_shacl_constraints(bundle, {URL_MM_PROV_SHACL: "turtle", URL_MM_PROV_EXT_SHACL: "turtle"})
    path.write_text(document.serialize(format=dataset_format, indent=2, auto_compact=True))
    log.info("wrote %s", path)
    return document
