"""Standalone Hermes plugin for Samsung or an existing mapping checkout."""

import os
from pathlib import Path
import sys

project = os.environ.get("ROBOT_MEMORY_PROJECT") or os.environ.get("ROVER_PROJECT_DIR")
if project and project not in sys.path:
    sys.path.append(project)

from robot_memory_tools import TOOLS, MAP_TOOLS, handler, standalone_context


def register(ctx):
    read_maps = os.environ.get("ROBOT_MEMORY_MAP_READS") == "1"
    if read_maps and not (
        os.environ.get("ROVER_PROJECT_DIR") and os.environ.get("ROVER_RUNTIME_DIR")
    ):
        raise ValueError("map reads require explicit ROVER_PROJECT_DIR and ROVER_RUNTIME_DIR")

    def context():
        root, _, resolver = standalone_context()
        if read_maps:
            return (
                Path(os.environ["ROVER_RUNTIME_DIR"]),
                Path(os.environ["ROVER_PROJECT_DIR"]),
                resolver,
            )
        return root, None, resolver

    for name, schema in TOOLS.items():
        if name not in MAP_TOOLS or read_maps:
            ctx.register_tool(
                name=name, toolset="robot_memory", schema=schema, handler=handler(name, context)
            )
