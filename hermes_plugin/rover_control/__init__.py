# __init__.py - Hermes plugin entry point. register(ctx) is called once
# when the plugin loads; it wires each schema in schemas.py to its handler
# of the same name in tools.py.

from .schemas import TOOL_SCHEMAS
from . import tools as tool_impl
from . import advanced_tools, autonomy_tools, mapping_tools


def register(ctx):
    for name, schema in TOOL_SCHEMAS.items():
        handler = (
            getattr(tool_impl, name, None)
            or getattr(advanced_tools, name, None)
            or getattr(autonomy_tools, name, None)
            or getattr(mapping_tools, name)
        )
        ctx.register_tool(
            name=name,
            toolset="rover_control",
            schema=schema,
            handler=handler,
        )
