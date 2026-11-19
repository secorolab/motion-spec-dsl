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


def install_metamodel_resolver() -> None:
    """Point the process-wide resolver at the metamodels.

    Dev checkouts never download; the cache downloads a file on its first miss. The one urllib
    opener lives here: callers swap only its map.
    """
    global _resolver
    env_path = os.environ.get("METAMODELS_PATH")
    searched = [Path(env_path)] if env_path else []
    for start in (PACKAGE_ROOT, Path.cwd()):
        searched.extend([start, *start.parents])
    root = next(
        (
            candidate
            for directory in searched
            for candidate in (directory, directory / "src" / "metamodels", directory / "metamodels")
            if (candidate / "prov.json").exists()
        ),
        None,
    )
    if root is None:
        # An installed deployment reads and fills rdf-utils' own cache, as plain rdf-utils does. The
        # metamodel prefixes are listed before the hosts: rdf-utils takes the first matching prefix.
        url_map = {
            METAMODELS_URL: str(Path(PKG_CACHE_ROOT) / "secoro" / "metamodels"),
            COMP_ROB2B_URL: str(Path(PKG_CACHE_ROOT) / "comp-rob2b" / "metamodels"),
            URL_SECORO: str(Path(PKG_CACHE_ROOT) / "secoro"),
            URL_COMP_ROB2B: str(Path(PKG_CACHE_ROOT) / "comp-rob2b"),
        }
    else:
        url_map = {METAMODELS_URL: str(root)}
        comp_rob2b = root.parent / "comp-rob2b" / "metamodels"
        if comp_rob2b.exists():
            url_map[COMP_ROB2B_URL] = str(comp_rob2b)
    if _resolver is None:
        _resolver = IriToFileResolver(url_map, download=root is None)
    else:
        _resolver.url_map = url_map
    install_resolver(_resolver)
