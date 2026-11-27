import json
from enum import Enum
from pathlib import Path


class OutputSignalType(Enum):
    DIRECT = "direct"
    DIFFERENTIATED = "differentiated"
    FUSED = "fused"


class OutputSignalRole(Enum):
    OPERATIONAL = "operational"
    DIAGNOSTIC = "diagnostic"
    DISTURBANCE = "disturbance"
    AUXILIARY = "auxiliary"


def read_project_config(config_path):
    return read_project_config_with_stack(Path(config_path).resolve(), [])


def read_project_config_with_stack(config_path, config_stack):
    if not config_path.exists():
        raise ValueError(f"Plant config file is required: {config_path}")

    if config_path in config_stack:
        raise ValueError(f"Plant config extends cycle includes: {config_path}")

    config = json.loads(config_path.read_text())
    if not isinstance(config, dict):
        raise ValueError(f"{config_path}: plant config must be a JSON object")

    extends_path = config.pop("extends", None)
    if extends_path is None:
        return config

    base_path = resolve_config_extends_path(config_path, extends_path)
    base_config = read_project_config_with_stack(
        base_path,
        [*config_stack, config_path])
    return merge_project_config(base_config, config)


def resolve_config_extends_path(config_path, extends_path):
    if not isinstance(extends_path, str) or not extends_path.strip():
        raise ValueError(f"{config_path}: extends must be a nonempty path")

    resolved_path = Path(extends_path.strip())
    if not resolved_path.is_absolute():
        resolved_path = config_path.parent / resolved_path

    return resolved_path.resolve()


def merge_project_config(base_config, overlay_config):
    merged_config = dict(base_config)
    for key, value in overlay_config.items():
        base_value = merged_config.get(key)
        if isinstance(base_value, dict) and isinstance(value, dict):
            merged_config[key] = merge_project_config(base_value, value)
        elif can_merge_object_lists(base_value, value):
            merged_config[key] = merge_object_lists(base_value, value)
        else:
            merged_config[key] = value

    return merged_config


def can_merge_object_lists(base_value, overlay_value):
    if not isinstance(base_value, list) or not isinstance(overlay_value, list):
        return False

    if len(base_value) != len(overlay_value):
        return False

    return all(
        isinstance(base_item, dict) and isinstance(overlay_item, dict)
        for base_item, overlay_item in zip(base_value, overlay_value))


def merge_object_lists(base_value, overlay_value):
    return [
        merge_project_config(base_item, overlay_item)
        for base_item, overlay_item in zip(base_value, overlay_value)
    ]
