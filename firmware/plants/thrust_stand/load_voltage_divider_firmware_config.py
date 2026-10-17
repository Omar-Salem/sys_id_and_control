import math
import sys
from pathlib import Path

Import("env")

platformio_scripts_dir = (
    Path(env.subst("$PROJECT_DIR")) / "../../../platformio_scripts")
sys.path.insert(0, str(platformio_scripts_dir.resolve()))
from project_config import read_project_config


def read_positive_resistance(config_path, config, key):
    if key not in config:
        raise ValueError(
            f"{config_path}: missing sensors.voltageDivider.{key}")

    value = config[key]
    if isinstance(value, bool):
        raise ValueError(
            f"{config_path}: sensors.voltageDivider.{key} must be numeric")

    try:
        resistance_ohms = float(value)
    except (TypeError, ValueError) as error:
        raise ValueError(
            f"{config_path}: sensors.voltageDivider.{key} must be numeric") from error

    if not math.isfinite(resistance_ohms) or resistance_ohms <= 0:
        raise ValueError(
            f"{config_path}: sensors.voltageDivider.{key} must be finite and positive")

    return resistance_ohms


def append_define(name, value):
    env.Append(CPPDEFINES=[(name, value)])


def format_float_literal(value):
    literal = f"{value:.9g}"
    if "." not in literal and "e" not in literal.lower():
        literal = f"{literal}.0"

    return f"{literal}f"


project_dir = Path(env.subst("$PROJECT_DIR"))
config_path = Path(env.GetProjectOption("custom_plant_config_file"))
if not config_path.is_absolute():
    config_path = project_dir / config_path
config_path = config_path.resolve()
project_config = read_project_config(config_path)

if "sensors" not in project_config or "voltageDivider" not in project_config["sensors"]:
    raise ValueError(f"{config_path}: sensors.voltageDivider is required")

voltage_divider_config = project_config["sensors"]["voltageDivider"]
r1_ohms = read_positive_resistance(config_path, voltage_divider_config, "r1Ohms")
r2_ohms = read_positive_resistance(config_path, voltage_divider_config, "r2Ohms")

define_prefix = str(env.GetProjectOption("custom_cpp_define_prefix")).strip()
if not define_prefix:
    raise ValueError("PlatformIO option custom_cpp_define_prefix is required")

append_define(
    f"{define_prefix}_VOLTAGE_DIVIDER_R1_OHMS",
    format_float_literal(r1_ohms))
append_define(
    f"{define_prefix}_VOLTAGE_DIVIDER_R2_OHMS",
    format_float_literal(r2_ohms))

print(f"Loaded voltage-divider resistor settings from {config_path}")
