"""Resolve shared launch inputs for navigation nodes."""


def launch_bool(value: str, name: str) -> bool:
    normalized = value.strip().lower()
    if normalized not in {"true", "false"}:
        raise RuntimeError(f"{name} must be 'true' or 'false', got {value!r}")
    return normalized == "true"


def require_topic(value: str, name: str) -> str:
    if not value:
        raise RuntimeError(f"{name} must not be empty")
    return value


def resolve_node_settings(arguments):
    """Validate the deployment mode, effective namespace and TF remaps."""
    mode = arguments["mode"].strip().lower()
    if mode not in {"sim", "real"}:
        raise RuntimeError("mode must be either 'sim' or 'real'")
    use_namespace = launch_bool(arguments["use_namespace"], "use_namespace")
    namespace = arguments["namespace"].strip("/") if use_namespace else ""
    if use_namespace and not namespace:
        raise RuntimeError("namespace must not be empty when use_namespace=true")
    namespaced_tf = launch_bool(arguments["use_namespaced_tf"], "use_namespaced_tf")
    remaps = [("/tf", "tf"), ("/tf_static", "tf_static")] if namespace and namespaced_tf else []
    return mode, namespace, remaps


def resolve_safety_mode(value: str, mode: str, *, start_controller: bool = True) -> str:
    """Keep integrated and standalone tracking on the same command path."""
    selected = value.strip().lower()
    if selected == "auto":
        selected = "full" if mode == "real" else "direct"
    if selected not in {"direct", "limiter", "full"}:
        raise RuntimeError("safety_mode must be one of: auto, direct, limiter, full")
    if mode == "real" and start_controller and selected != "full":
        raise RuntimeError("Real tracking requires safety_mode=full. Select auto or full.")
    return selected


def use_sim_clock(arguments, mode):
    clock = arguments["use_sim_time"].strip().lower()
    return mode == "sim" if clock == "auto" else launch_bool(clock, "use_sim_time")
