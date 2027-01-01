# __init__.py - Hermes plugin entry point. register(ctx) is called once
# when the plugin loads; it wires each schema in schemas.py to its handler
# of the same name in tools.py.

import os
import logging

from .schemas import TOOL_SCHEMAS
from . import tools as tool_impl
from . import semantic_tools
from robot_memory_tools import TOOLS as MEMORY_TOOLS, handler as memory_handler

from . import advanced_tools, autonomy_tools, scan_tools, training_tools, first_map_tools, gps_navigation_tools, mission_navigation_tools

TOOL_SCHEMAS.update(MEMORY_TOOLS)
TOOL_SCHEMAS.update(scan_tools.TOOLS)
TOOL_SCHEMAS.update(training_tools.TOOLS)


def register(ctx):
    recording = training_tools.install()
    observer = None
    if os.environ.get("ROBOT_EXPERIENCE_HOOKS") == "1":
        try:
            from .experience_hooks import Observer
            observer = Observer()
        except Exception:
            logging.getLogger(__name__).warning("Experience hooks unavailable; using original handlers")
    for name, schema in TOOL_SCHEMAS.items():
        if name in training_tools.TOOLS:
            ctx.register_tool(
                name=name,
                toolset="rover_control",
                schema=schema,
                handler=tool_impl.guarded_handler(name, training_tools.handler(recording, name)),
            )
            continue
        handler = (
            memory_handler(name, semantic_tools.memory_context)
            if name in MEMORY_TOOLS
            else (
                getattr(semantic_tools, name, None)
                or getattr(tool_impl, name, None)
                or getattr(advanced_tools, name, None)
                or getattr(autonomy_tools, name, None)
                or getattr(first_map_tools, name, None)
                or getattr(gps_navigation_tools, name, None)
                or getattr(mission_navigation_tools, name, None)
                or getattr(scan_tools, name)
            )
        )
        if observer is not None:
            handler = observer.wrap(name, handler)
        if recording is not None:
            handler = recording.wrap(name, handler)
        ctx.register_tool(
            name=name,
            toolset="rover_control",
            schema=schema,
            handler=tool_impl.guarded_handler(name, handler),
        )
