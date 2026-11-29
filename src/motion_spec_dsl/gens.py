# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
# Author: Vamsi Kalagaturu
"""Generate a motion specification's one RDF document: its model and provenance."""

from __future__ import annotations

import json
import logging
import os
import re
from pathlib import Path

from rdf_utils import DatasetFormat
from rdf_utils.constraints import check_shacl_constraints
from rdf_utils.models.prov import (
    add_agent,
    add_directory_location,
    create_pkg_bundle,
    get_py_pkg_info,
    load_pkg_prov,
)
from rdf_utils.models.textx import iter_model_paths, package_import, record_model_to_graph
from rdf_utils.namespace import URL_MM_PROV_EXT_SHACL, URL_MM_PROV_SHACL
from rdf_utils.resolver import install_resolver
from rdflib import PROV, Dataset, URIRef

from motion_spec_dsl.rdf.dataset import create_motion_spec_model_graph
from motion_spec_dsl.vocab import APP, SHAPES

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
    install_resolver()
    generate(
        model,
        output_dir / f"{Path(model._tx_filename).stem}.{dataset_format.extension}",
        dataset_format,
    )


def model_root(model) -> Path:
    """The directory every file of MODEL and its imports shares, leaving out files imported from a
    package: the one root its sources are located under."""
    return Path(
        os.path.commonpath(
            [
                path.parent
                for path, import_uri, _ in iter_model_paths(model)
                if import_uri is None or package_import(import_uri) == import_uri
            ]
        )
    )


def model_dataset(model) -> Dataset:
    """The model's RDF as a dataset, written nowhere.

    Its named graphs are the model, which names the SHACL shapes it must conform to
    (`app:constraints`), and the DSL's provenance bundle. A tool that joins the model with
    other graphs adds them here and writes the one dataset itself.
    """
    document = Dataset(default_union=True)
    bundle_id, info = create_pkg_bundle(document, "motion_spec_dsl")
    shared = model_root(model)
    graph_id = record_model_to_graph(
        model,
        document,
        bundle_id,
        info.purl,
        create_motion_spec_model_graph,
        roots={shared: add_directory_location(document.graph(bundle_id), shared)},
    )
    bundle = document.graph(bundle_id)
    # scene-dsl's model processor and scope provider build the scene part of the model
    scene_dsl = get_py_pkg_info("scene_dsl")
    load_pkg_prov(bundle, scene_dsl)
    add_agent(bundle, scene_dsl.purl, (), acted_on_behalf_of=info.purl)
    for activity in bundle.objects(graph_id, PROV.wasGeneratedBy):
        bundle.add((activity, PROV.wasAssociatedWith, scene_dsl.purl))
    model_graph = document.graph(graph_id)
    terms = {term for triple in model_graph for term in triple if isinstance(term, URIRef)}
    # the shapes of every vocabulary the model uses: it is checked against what it states
    for shape in {
        shape
        for namespace, files in SHAPES.items()
        if any(term in namespace for term in terms)
        for shape in files
    }:
        model_graph.add((graph_id, APP["constraints"], URIRef(shape)))
    check_shacl_constraints(bundle, {URL_MM_PROV_SHACL: "turtle", URL_MM_PROV_EXT_SHACL: "turtle"})
    return document


def generate(model, path: Path, dataset_format: str = DatasetFormat.JSON_LD) -> Dataset:
    """Write the model's one RDF document, `model_dataset`, to PATH and return it.

    DATASET_FORMAT is one of `DatasetFormat`.
    """
    document = model_dataset(model)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(document.serialize(format=DatasetFormat(dataset_format), indent=2, auto_compact=True))
    log.info("wrote %s", path)
    return document
