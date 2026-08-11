import json
from math import isfinite
from pathlib import Path

Import("env")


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


def read_json_config(config_path):
    if not config_path.exists():
        raise ValueError(f"Aeropendulum config file is required: {config_path}")

    return json.loads(config_path.read_text())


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
        raise ValueError(f"{config_path}: {key} must be numeric") from error

    if not isfinite(numeric_value):
        raise ValueError(f"{config_path}: {key} must be finite")

    return numeric_value


def read_positive_integer(config_path, config, key):
    value = read_finite_scalar(config_path, config, key)
    rounded_value = round(value)

    if value <= 0 or abs(value - rounded_value) > 1e-9:
        raise ValueError(f"{config_path}: {key} must be a positive integer")

    return int(rounded_value)


def read_pulse_width_us(config_path, config, key):
    value = read_finite_scalar(config_path, config, key)
    rounded_value = round(value)

    if value <= 0 or abs(value - rounded_value) > 1e-9:
        raise ValueError(f"{config_path}: {key} must be a positive integer pulse width")

    return int(rounded_value)


def append_uint_define(name, value):
    env.Append(CPPDEFINES=[(name, f"{value}u")])


config_file = resolve_project_path(
    get_required_project_option("custom_plant_config_file"))
project_config = read_json_config(config_file)
mcu_config = read_object(config_file, project_config, "mcu")
actuator_config = read_object(config_file, project_config, "actuator")

control_loop_rate_hz = read_positive_integer(
    config_file,
    mcu_config,
    "sampleRateHz")
command_lower_limit_us = read_pulse_width_us(
    config_file,
    actuator_config,
    "lowerLimit")
command_upper_limit_us = read_pulse_width_us(
    config_file,
    actuator_config,
    "upperLimit")
full_scale_lower_limit_us = read_pulse_width_us(
    config_file,
    actuator_config,
    "fullScaleLowerLimit")
full_scale_upper_limit_us = read_pulse_width_us(
    config_file,
    actuator_config,
    "fullScaleUpperLimit")

if command_upper_limit_us < command_lower_limit_us:
    raise ValueError(f"{config_file}: actuator.upperLimit must be >= lowerLimit")

if full_scale_upper_limit_us < full_scale_lower_limit_us:
    raise ValueError(
        f"{config_file}: actuator.fullScaleUpperLimit must be >= fullScaleLowerLimit")

if command_lower_limit_us < full_scale_lower_limit_us:
    raise ValueError(
        f"{config_file}: actuator.lowerLimit must be inside the full-scale pulse range")

if command_upper_limit_us > full_scale_upper_limit_us:
    raise ValueError(
        f"{config_file}: actuator.upperLimit must be inside the full-scale pulse range")

append_uint_define(
    "AEROPENDULUM_CONTROL_LOOP_RATE_HZ",
    control_loop_rate_hz)
append_uint_define(
    "AEROPENDULUM_ESC_COMMAND_LOWER_LIMIT_US",
    command_lower_limit_us)
append_uint_define(
    "AEROPENDULUM_ESC_COMMAND_UPPER_LIMIT_US",
    command_upper_limit_us)
append_uint_define(
    "AEROPENDULUM_ESC_FULL_SCALE_LOWER_LIMIT_US",
    full_scale_lower_limit_us)
append_uint_define(
    "AEROPENDULUM_ESC_FULL_SCALE_UPPER_LIMIT_US",
    full_scale_upper_limit_us)

print(f"Loaded aeropendulum actuator limits and loop rate from {config_file}")
