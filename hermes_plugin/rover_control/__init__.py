# __init__.py - Hermes plugin entry point. register(ctx) is called once
# when the plugin loads; it wires each schema in schemas.py to its handler
# of the same name in tools.py.

import os
import logging

from .schemas import TOOL_SCHEMAS
from . import tools as tool_impl


def register(ctx):
    observer = None
    if os.environ.get("ROBOT_EXPERIENCE_HOOKS") == "1":
        try:
            from .experience_hooks import Observer
            observer = Observer()
        except Exception:
            logging.getLogger(__name__).warning("Experience hooks unavailable; using original handlers")
    for name, schema in TOOL_SCHEMAS.items():
        handler = getattr(tool_impl, name)
        if observer is not None:
            handler = observer.wrap(name, handler)
        ctx.register_tool(
            name=name,
            toolset="rover_control",
            schema=schema,
            handler=handler,
        )
