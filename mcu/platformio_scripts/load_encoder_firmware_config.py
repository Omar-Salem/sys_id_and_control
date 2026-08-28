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


def read_encoder_firmware_config(config_path, encoder_config):
    counts_per_revolution = read_finite_scalar(
        config_path,
        encoder_config,
        "countsPerRevolution")

    if counts_per_revolution <= 0:
        raise ValueError(
            f"{config_path}: output.encoder.countsPerRevolution must be positive")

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


config_file = resolve_project_path(
    get_required_project_option("custom_plant_config_file"))
define_prefix = get_required_project_option("custom_cpp_define_prefix")
project_config = read_project_config(config_file)
output_config = read_object(config_file, project_config, "output")
encoder_config = read_object(config_file, output_config, "encoder")
encoder_firmware_config = read_encoder_firmware_config(
    config_file,
    encoder_config)

append_define(
    f"{define_prefix}_ENCODER_COUNTS_PER_REVOLUTION",
    format_float_literal(
        encoder_firmware_config["counts_per_revolution"]))
append_define(
    "SYS_ID_ENCODER_COUNTS_PER_REVOLUTION",
    format_float_literal(
        encoder_firmware_config["counts_per_revolution"]))

print(f"Loaded encoder config from {config_file}")
