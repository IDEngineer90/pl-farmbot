import os
from .schemas import TOOL_SCHEMAS
from . import tools

def register(ctx):
    for name, schema in TOOL_SCHEMAS.items():
        ctx.register_tool(name=name, toolset="robot_development",
                          schema=schema, handler=getattr(tools, name))

    if os.environ.get("ROBOT_EXPERIENCE_HOOKS") == "1" and os.environ.get("ROBOT_IDLE_HOOK") == "1":
        from .task_hooks import start_idle_monitor
        start_idle_monitor(tools._connect,tools._inspect)
