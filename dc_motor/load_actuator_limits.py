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


def read_actuator_limits(config_path):
    if not config_path.exists():
        raise ValueError(f"Actuator config file is required: {config_path}")

    project_config = json.loads(config_path.read_text())
    try:
        actuator_config = project_config["actuator"]
    except KeyError as error:
        raise ValueError(f"{config_path}: missing actuator config object") from error

    if not isinstance(actuator_config, dict):
        raise ValueError(f"{config_path}: missing actuator config object")

    lower_limit = read_finite_scalar(
        config_path,
        actuator_config,
        "lowerLimit")
    upper_limit = read_finite_scalar(
        config_path,
        actuator_config,
        "upperLimit")

    if upper_limit < lower_limit:
        raise ValueError(
            f"{config_path}: actuator.upperLimit must be >= lowerLimit")

    return lower_limit, upper_limit


def read_sample_rate_hz(config_path):
    project_config = json.loads(config_path.read_text())
    try:
        mcu_config = project_config["mcu"]
    except KeyError as error:
        raise ValueError(f"{config_path}: missing mcu config object") from error

    if not isinstance(mcu_config, dict):
        raise ValueError(f"{config_path}: missing mcu config object")

    sample_rate_hz = read_finite_scalar(
        config_path,
        mcu_config,
        "sampleRateHz")

    if sample_rate_hz <= 0:
        raise ValueError(f"{config_path}: mcu.sampleRateHz must be positive")

    rounded_sample_rate_hz = round(sample_rate_hz)
    if abs(sample_rate_hz - rounded_sample_rate_hz) > 1e-9:
        raise ValueError(
            f"{config_path}: mcu.sampleRateHz must be an integer Hz value")

    return int(rounded_sample_rate_hz)


def read_finite_scalar(config_path, actuator_config, key):
    if key not in actuator_config:
        raise ValueError(f"{config_path}: missing {key}")

    value = actuator_config[key]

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


def format_float_literal(value):
    literal = f"{value:.9g}"

    if "." not in literal and "e" not in literal.lower():
        literal = f"{literal}.0"

    return f"{literal}f"


def append_float_define(name, value):
    env.Append(CPPDEFINES=[(name, format_float_literal(value))])


def append_uint32_define(name, value):
    env.Append(CPPDEFINES=[(name, f"{int(value)}u")])


config_file = resolve_project_path(
    get_required_project_option("custom_actuator_config_file"))
actuator_lower_limit, actuator_upper_limit = read_actuator_limits(config_file)
control_loop_rate_hz = read_sample_rate_hz(config_file)

append_float_define(
    "DC_MOTOR_ACTUATOR_INPUT_LOWER_LIMIT",
    actuator_lower_limit)
append_float_define(
    "DC_MOTOR_ACTUATOR_INPUT_UPPER_LIMIT",
    actuator_upper_limit)
append_uint32_define(
    "DC_MOTOR_CONTROL_LOOP_RATE_HZ",
    control_loop_rate_hz)

print(f"Loaded actuator limits and loop rate from {config_file}")
