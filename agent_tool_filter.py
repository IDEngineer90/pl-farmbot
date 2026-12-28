"""Small registration adapter copied into generated, profile-scoped packages."""

class FilteredRegistration:
    """Collect original registrations; publish only exact allowlisted names.

    No handler is invoked. Schemas and handler objects are passed through.
    The original plugin can still access other ctx attributes if needed.
    """
    def __init__(self, ctx, allowed):
        self.ctx = ctx
        self.allowed = frozenset(allowed)
        self.pending = {}

    def __getattr__(self, name):
        return getattr(self.ctx, name)

    def register_tool(self, *, name, **kwargs):
        if name not in self.allowed:
            return None
        if name in self.pending:
            raise ValueError(f"duplicate registration for {name}")
        self.pending[name] = kwargs
        return None

    def publish(self):
        missing = self.allowed - self.pending.keys()
        if missing:
            raise RuntimeError("Selected tools not registered: " + ", ".join(sorted(missing)))
        for name, kwargs in self.pending.items():
            self.ctx.register_tool(name=name, **kwargs)
