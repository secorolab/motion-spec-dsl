# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
# Author: Vamsi Kalagaturu
"""Validate generated motion-spec RDF against its declared SHACL constraints."""

import os
from pathlib import Path

import pyshacl
import rdflib
from rdf_utils.namespace import URL_MM_PROV_EXT_SHACL, URL_MM_PROV_SHACL
from rdflib.util import guess_format

from motion_spec_dsl.rdf_parser.manifest import install_metamodel_resolver
from motion_spec_dsl.rdf_parser.vocab import APP

PROVENANCE_SHAPES = (URL_MM_PROV_SHACL, URL_MM_PROV_EXT_SHACL)


def validate_manifest(app_model: str | Path, *, meta_shacl: bool = False) -> tuple[bool, str]:
    """Validate one generated document and return conformance plus the SHACL report."""
    install_metamodel_resolver()
    dataset = rdflib.Dataset(default_union=True)
    dataset.parse(str(app_model), format=guess_format(str(app_model)))
    return validate_dataset(dataset, meta_shacl=meta_shacl)


def validate_dataset(dataset: rdflib.Dataset, *, meta_shacl: bool = False) -> tuple[bool, str]:
    """Validate DATASET against the shapes its manifest lists under `app:constraints`.

    Returns conformance and the SHACL report. The dataset is validated as the union of its
    graphs, so a shape may span the model and its imports. Raises ValueError when the manifest
    lists no shapes, and the parser's error when a listed shape cannot be loaded.
    """
    locations = {o for _, _, o, _ in dataset.quads((None, APP["constraints"], None, None))}
    if not locations:
        raise ValueError("the dataset lists no SHACL shapes -- its manifest names none under 'app:constraints'")
    shapes = rdflib.Graph()
    for location in locations:
        shapes.parse(location=str(location), format="turtle")
    # pyshacl validates a dataset as the union of its graphs, so a shape may span documents.
    conforms, _report_graph, report = pyshacl.validate(
        data_graph=dataset, shacl_graph=shapes, inference="none", meta_shacl=meta_shacl
    )
    return bool(conforms), report


def validate_provenance(graph: rdflib.Graph) -> None:
    """Check the provenance document against the PROV shapes, from METAMODELS_PATH when set."""
    override = os.environ.get("METAMODELS_PATH")
    install_metamodel_resolver()
    shapes = rdflib.Graph()
    for url in PROVENANCE_SHAPES:
        source: str | Path = url
        if override:
            source = Path(override) / url.rsplit("/", 1)[-1]
            if not source.is_file():
                raise RuntimeError(f"METAMODELS_PATH={override} does not contain {source.name}")
        shapes.parse(str(source), format="turtle")
    conforms, _graph, report = pyshacl.validate(data_graph=graph, shacl_graph=shapes, inference="rdfs")
    if not conforms:
        raise RuntimeError(f"the DSL's provenance failed PROV SHACL validation\n{report}")
