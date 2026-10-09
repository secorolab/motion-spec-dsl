# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
# Author: Vamsi Kalagaturu
"""Resolve application-manifest IRIs to local model and metamodel files."""

import os
from pathlib import Path

from rdf_utils.namespace import URL_COMP_ROB2B, URL_SECORO
from rdf_utils.resolver import PKG_CACHE_ROOT, IriToFileResolver, install_resolver

PACKAGE_ROOT = Path(__file__).resolve().parents[3]
METAMODELS_URL = "https://secorolab.github.io/metamodels/"
COMP_ROB2B_URL = "https://comp-rob2b.github.io/metamodels/"

_resolver = None


def metamodels_root() -> Path | None:
    """Locate the local secorolab metamodels checkout (honours METAMODELS_PATH)."""
    roots = []
    env_path = os.environ.get("METAMODELS_PATH")
    if env_path:
        roots.append(Path(env_path))
    for start in (PACKAGE_ROOT, Path.cwd()):
        roots.extend([start, *start.parents])
    for root in roots:
        for candidate in (root, root / "src" / "metamodels", root / "metamodels"):
            if (candidate / "prov.json").exists():
                return candidate
    return None


def metamodel_url_map() -> dict[str, str]:
    """Map the metamodel IRI prefixes to their local checkouts, longest prefix first.

    Without a checkout (an installed deployment) this is rdf-utils' own cache, read and filled
    exactly as plain rdf-utils does.
    """
    root = metamodels_root()
    if root is None:
        # The metamodel prefixes are listed before the hosts: rdf-utils takes the first matching prefix.
        return {
            METAMODELS_URL: str(Path(PKG_CACHE_ROOT) / "secoro" / "metamodels"),
            COMP_ROB2B_URL: str(Path(PKG_CACHE_ROOT) / "comp-rob2b" / "metamodels"),
            URL_SECORO: str(Path(PKG_CACHE_ROOT) / "secoro"),
            URL_COMP_ROB2B: str(Path(PKG_CACHE_ROOT) / "comp-rob2b"),
        }
    url_map = {METAMODELS_URL: str(root)}
    comp_rob2b = root.parent / "comp-rob2b" / "metamodels"
    if comp_rob2b.exists():
        url_map[COMP_ROB2B_URL] = str(comp_rob2b)
    return url_map


def install_metamodel_resolver() -> None:
    """Point the process-wide resolver at the metamodels.

    Dev checkouts never download; the cache downloads a file on its first miss. The one urllib
    opener lives here: callers swap only its map.
    """
    global _resolver
    url_map = metamodel_url_map()
    if _resolver is None:
        _resolver = IriToFileResolver(url_map, download=metamodels_root() is None)
    else:
        _resolver.url_map = url_map
    install_resolver(_resolver)
