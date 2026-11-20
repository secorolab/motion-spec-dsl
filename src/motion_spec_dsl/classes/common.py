# SPDX-License-Identifier: MPL-2.0
"""Namespace foundation for IRI-bearing DSL objects, after scene-dsl's classes/common.py."""

from __future__ import annotations

from rdf_utils.models.textx import IHasParent
from rdflib import Namespace, URIRef


class NamedNamespaceObject(IHasParent):
    """A named DSL object whose IRI is its parent's namespace plus its parent's and its own name."""

    # aliases may read this before textX init
    _uri: URIRef | None = None

    def __init__(self, parent, name: str) -> None:
        super().__init__(parent=parent)
        self.name = name

    @property
    def namespace(self) -> Namespace:
        return Namespace(self.parent.namespace + self.parent.name + "/")

    @property
    def uri(self) -> URIRef:
        if self._uri is None:
            self._uri = self.namespace[self.name]
        return self._uri
