"""Portable locations for user data and the optional ROS workspace."""
import os
from pathlib import Path

DEFAULT_MOVEIT_SCRIPTS = {
    "moveit_sim": "src/openarmx_ros2/openarmx_bimanual_moveit_config/run_bimanual_moveit_sim.sh",
    "moveit_can": "src/openarmx_ros2/openarmx_bimanual_moveit_config/run_bimanual_moveit_with_can2.0.sh",
}


def _user_directory(override, xdg_variable, fallback):
    explicit = os.environ.get(override)
    if explicit:
        return Path(explicit).expanduser()
    configured = os.environ.get(xdg_variable)
    base = Path(configured).expanduser() if configured else Path.home() / fallback
    if not base.is_absolute():
        base = Path.home() / fallback
    return base / "openarmx"


def config_directory():
    return _user_directory("OPENARMX_CONFIG_DIR", "XDG_CONFIG_HOME", ".config")


def state_directory():
    return _user_directory("OPENARMX_STATE_DIR", "XDG_STATE_HOME", ".local/state")


def parameter_backup_directory():
    return state_directory() / "motor_parameter_backups"


def workspace_root():
    """Return the enclosing colcon/ROS workspace root without hardcoded paths."""
    explicit = os.environ.get("OPENARMX_WS")
    if explicit:
        return Path(explicit).expanduser().resolve()
    parents = tuple(Path(__file__).resolve().parents)
    # Prefer the colcon workspace root over an incidental install/ directory
    # inside its source tree (for example ws/src/install during local tests).
    for parent in parents:
        if (parent / "src").is_dir() and (parent / "install" / "setup.bash").is_file():
            return parent
    for parent in parents:
        if (parent / "src").is_dir() and (parent / "src" / "openarmx_ros2").is_dir():
            return parent
    for parent in parents:
        if (parent / "install" / "setup.bash").is_file():
            return parent
    for parent in parents:
        if (parent / "src").is_dir():
            return parent
    return parents[3] if len(parents) > 3 else parents[-1]


def workspace_setup_path():
    return workspace_root() / "install" / "setup.bash"


def default_moveit_script_path(script_type):
    return DEFAULT_MOVEIT_SCRIPTS.get(script_type, "")


def resolve_workspace_path(path_str):
    """Resolve a workspace-relative (or absolute/~) path string to a Path."""
    text = str(path_str or "").strip()
    if not text:
        return Path()
    candidate = Path(text).expanduser()
    if candidate.is_absolute():
        return candidate
    return (workspace_root() / candidate).resolve()


def to_workspace_relative_path(path_str):
    """Convert paths inside workspace_root() to clean POSIX relative paths."""
    text = str(path_str or "").strip()
    if not text:
        return ""
    candidate = Path(text).expanduser()
    if not candidate.is_absolute():
        rel = candidate.as_posix()
        while rel.startswith("./"):
            rel = rel[2:]
        return rel
    ws_root = workspace_root().resolve()
    try:
        return candidate.resolve().relative_to(ws_root).as_posix()
    except ValueError:
        return str(candidate)
