import sys
from math import isfinite
from pathlib import Path

Import("env")

platformio_scripts_dir = (
    Path(env.subst("$PROJECT_DIR")) / "../../../platformio_scripts")
sys.path.insert(0, str(platformio_scripts_dir.resolve()))
from project_config import read_project_config


def get_required_project_option(name):
    value = env.GetProjectOption(name)
    if value is None:
        raise ValueError(f"PlatformIO option {name} is required")

    value = str(value).strip()
    if not value:
        raise ValueError(f"PlatformIO option {name} is required")

    return value


def resolve_project_path(raw_path):
    path = Path(raw_path)

    if path.is_absolute():
        return path.resolve()

    return (Path(env.subst("$PROJECT_DIR")) / path).resolve()


def read_object(config_path, config, key):
    if key not in config:
        raise ValueError(f"{config_path}: missing {key} object")

    value = config[key]
    if not isinstance(value, dict):
        raise ValueError(f"{config_path}: {key} must be an object")

    return value


def read_output_configs(config_path, project_config):
    if "outputs" not in project_config:
        raise ValueError(f"{config_path}: missing outputs array")

    output_configs = project_config["outputs"]
    if not isinstance(output_configs, list) or not output_configs:
        raise ValueError(
            f"{config_path}: outputs must be a nonempty array of objects")

    for output_index, output_config in enumerate(output_configs, start=1):
        if isinstance(output_config, dict):
            continue

        raise ValueError(f"{config_path}: outputs[{output_index}] must be an object")

    return output_configs


def read_finite_scalar(config_path, config, key):
    if key not in config:
        raise ValueError(f"{config_path}: missing {key}")

    value = config[key]

    if isinstance(value, bool):
        raise ValueError(f"{config_path}: {key} must be numeric")

    try:
        numeric_value = float(value)
    except (TypeError, ValueError) as error:
        raise ValueError(
            f"{config_path}: {key} must be numeric") from error

    if not isfinite(numeric_value):
        raise ValueError(f"{config_path}: {key} must be finite")

    return numeric_value


def read_encoder_firmware_config(config_path, encoder_config, output_index):
    counts_per_revolution = read_finite_scalar(
        config_path,
        encoder_config,
        "countsPerRevolution")

    if counts_per_revolution <= 0:
        raise ValueError(
            f"{config_path}: outputs[{output_index}].encoder.countsPerRevolution must be positive")

    return {
        "counts_per_revolution": counts_per_revolution,
    }


def format_float_literal(value):
    literal = f"{value:.9g}"

    if "." not in literal and "e" not in literal.lower():
        literal = f"{literal}.0"

    return f"{literal}f"


def append_define(name, value):
    env.Append(CPPDEFINES=[(name, value)])


def append_encoder_defines(define_prefix, config_path, output_configs):
    encoder_count = 0
    for output_index, output_config in enumerate(output_configs, start=1):
        if "encoder" not in output_config:
            continue

        encoder_config = read_object(config_path, output_config, "encoder")
        encoder_firmware_config = read_encoder_firmware_config(
            config_path,
            encoder_config,
            output_index)
        define_value = format_float_literal(
            encoder_firmware_config["counts_per_revolution"])
        append_define(
            f"{define_prefix}_OUTPUT_{output_index}_ENCODER_COUNTS_PER_REVOLUTION",
            define_value)
        append_define(
            f"SYS_ID_OUTPUT_{output_index}_ENCODER_COUNTS_PER_REVOLUTION",
            define_value)
        encoder_count += 1

    if encoder_count > 0:
        return

    raise ValueError(f"{config_path}: outputs must include at least one encoder object")


config_file = resolve_project_path(
    get_required_project_option("custom_plant_config_file"))
define_prefix = get_required_project_option("custom_cpp_define_prefix")
project_config = read_project_config(config_file)
output_configs = read_output_configs(config_file, project_config)
append_encoder_defines(define_prefix, config_file, output_configs)

print(f"Loaded encoder config from {config_file}")
