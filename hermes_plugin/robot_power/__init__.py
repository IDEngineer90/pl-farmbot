# __init__.py - Hermes plugin entry point, same register(ctx) pattern as
# rover_control's/robot_firmware's own __init__.py.

from .schemas import TOOL_SCHEMAS
from . import tools as tool_impl


def register(ctx):
    for name, schema in TOOL_SCHEMAS.items():
        handler = getattr(tool_impl, name)
        ctx.register_tool(
            name=name,
            toolset="robot_power",
            schema=schema,
            handler=handler,
        )
