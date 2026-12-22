class ConfigErrorAdapter:
    """Turn rejected config actions into ValueError so MCP returns a JSON-RPC error."""

    def __init__(self, plugin):
        self._plugin = plugin

    def __getattr__(self, name):
        return getattr(self._plugin, name)

    def dispatch(self, action, args):
        result = self._plugin.dispatch(action, args)
        if (action == "config" and isinstance(result, dict)
                and (result.get("ok") is False or result.get("state") == "error")):
            tool_name = args.get("_tool_name", "tool") if isinstance(args, dict) else "tool"
            raise ValueError(result.get("message") or f"{tool_name} configuration failed")
        return result
