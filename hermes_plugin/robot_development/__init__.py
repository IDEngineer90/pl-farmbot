from .schemas import TOOL_SCHEMAS
from . import tools

def register(ctx):
    for name, schema in TOOL_SCHEMAS.items():
        ctx.register_tool(name=name, toolset="robot_development",
                          schema=schema, handler=getattr(tools, name))
