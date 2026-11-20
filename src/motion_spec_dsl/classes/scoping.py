# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
# Author: Vamsi Kalagaturu
"""Resolve source-model references into imported executable scenes."""

from __future__ import annotations

from scene_dsl.classes.ktree import KinematicTreeTemplate
from scene_dsl.langs import InstancedRefScopeProvider
from textx import get_children, get_location, get_model, get_parent_of_type, textx_isinstance
from textx.exceptions import TextXSemanticError
from textx.scoping import get_included_models


def fqn(obj) -> str:
    """Dotted path of named ancestors, textX FQN style (unnamed containers are transparent)."""
    parts = []
    while obj is not None:
        name = getattr(obj, "name", None)
        if isinstance(name, str) and name:
            parts.append(name)
        obj = getattr(obj, "parent", None)
    return ".".join(reversed(parts))


class SceneRefProvider(InstancedRefScopeProvider):
    """Resolve short references from motion specs into imported executable scenes.

    scene-dsl resolves a fully qualified or instanced-tree reference; a short name falls back to
    the one element anywhere in the loaded scenes whose qualified name ends with it.
    """

    def __call__(self, obj, attr, obj_ref):
        target = super().__call__(obj, attr, obj_ref)
        if target is not None:
            return target
        name = obj_ref.obj_name
        tail = f".{name}"
        model = get_model(obj)
        loaded = get_included_models(model)
        # one walk per class and import set, not one per reference
        indexes = model.__dict__.setdefault("_scene_ref_index", {})
        key = (obj_ref.cls, tuple(id(included) for included in loaded))
        if key not in indexes:
            index = indexes[key] = {}
            for included in loaded:
                for node in get_children(lambda node: textx_isinstance(node, obj_ref.cls), included):
                    # instances, not template internals, carry world identity
                    if get_parent_of_type(KinematicTreeTemplate, node) is None:
                        qualified = fqn(node)
                        index.setdefault(qualified.rpartition(".")[2], []).append((qualified, node))
        matched_nodes = [
            node
            for qualified, node in indexes[key].get(name.rpartition(".")[2], [])
            if f".{qualified}".endswith(tail)
        ]
        if not matched_nodes:
            return None
        if len(matched_nodes) > 1:
            names = ", ".join(fqn(node) for node in matched_nodes)
            raise TextXSemanticError(
                f"'{name}' is ambiguous, qualify it further: {names}",
                **get_location(obj),
            )
        (target,) = matched_nodes
        return target
