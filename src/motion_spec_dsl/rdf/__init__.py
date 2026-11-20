# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 SECORO AG (secoro.uni-bremen.de)
# Author: Vamsi Kalagaturu
"""Motion-specification RDF/JSON-LD emission package."""

from motion_spec_dsl.rdf.dataset import create_motion_spec_model_graph

__all__ = ["create_motion_spec_model_graph"]
