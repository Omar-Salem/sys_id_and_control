import sys
from math import isfinite
from pathlib import Path

Import("env")

platformio_scripts_dir = (
    Path(env.subst("$PROJECT_DIR")) / "../../../platformio_scripts")
sys.path.insert(0, str(platformio_scripts_dir.resolve()))
from project_config import read_project_config


INTEGER_TYPE_RANGES = {
    "uint8": (0, 255),
    "uint16": (0, 65535),
    "uint32": (0, 4294967295),
    "int8": (-128, 127),
    "int16": (-32768, 32767),
    "int32": (-2147483648, 2147483647),
}
ACTUATOR_DEFINE_FIELDS = (
    ("INPUT_LOWER_LIMIT", "lowerLimit", "input_lower_limit"),
    ("INPUT_UPPER_LIMIT", "upperLimit", "input_upper_limit"),
    ("FULL_SCALE_LOWER_LIMIT", "fullScaleLowerLimit", "full_scale_lower_limit"),
    ("FULL_SCALE_UPPER_LIMIT", "fullScaleUpperLimit", "full_scale_upper_limit"),
)
GRAVITY_METERS_PER_SECOND_SQUARED = 9.80665
CENTER_OF_MASS_ARM_MARGIN_FRACTION = 0.10


def get_required_project_option(name):
    value = env.GetProjectOption(name)
    if value is None:
        raise ValueError(f"PlatformIO option {name} is required")

    value = str(value).strip()
    if not value:
        raise ValueError(f"PlatformIO option {name} is required")

    return value


def get_project_option(name, default_value):
    value = env.GetProjectOption(name, default_value)
    if value is None:
        return default_value

    value = str(value).strip()
    if not value:
        return default_value

    return value


def read_project_option_choice(name, allowed_values, default_value):
    value = get_project_option(name, default_value).lower()
    if value in allowed_values:
        return value

    allowed_text = ", ".join(sorted(allowed_values))
    raise ValueError(
        f"PlatformIO option {name} must be one of: {allowed_text}")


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


def read_actuator_configs(config_path, project_config):
    if "actuators" not in project_config:
        raise ValueError(f"{config_path}: missing actuators array")

    actuator_configs = project_config["actuators"]
    if not isinstance(actuator_configs, list) or not actuator_configs:
        raise ValueError(
            f"{config_path}: actuators must be a nonempty array of objects")

    for actuator_index, actuator_config in enumerate(actuator_configs, start=1):
        if isinstance(actuator_config, dict):
            continue

        raise ValueError(
            f"{config_path}: actuators[{actuator_index}] must be an object")

    return actuator_configs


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


def read_positive_integer(config_path, config, key):
    value = read_finite_scalar(config_path, config, key)
    rounded_value = round(value)

    if value <= 0 or abs(value - rounded_value) > 1e-9:
        raise ValueError(f"{config_path}: {key} must be a positive integer")

    return int(rounded_value)


def read_positive_scalar(config_path, config, key):
    value = read_finite_scalar(config_path, config, key)
    if value <= 0:
        raise ValueError(f"{config_path}: {key} must be positive")

    return value


def read_integer(config_path, config, key):
    value = read_finite_scalar(config_path, config, key)
    rounded_value = round(value)

    if abs(value - rounded_value) > 1e-9:
        raise ValueError(f"{config_path}: {key} must be an integer")

    return int(rounded_value)


def resolve_actuator_limits(
        config_path,
        actuator_config,
        actuator_data_type,
        full_scale_lower_limit,
        full_scale_upper_limit):
    if "operatingLimitPercent" in actuator_config:
        if "lowerLimit" in actuator_config or "upperLimit" in actuator_config:
            raise ValueError(
                f"{config_path}: use actuators[].operatingLimitPercent or explicit limits, not both")

        validate_full_scale_operating_span(
            config_path,
            full_scale_lower_limit,
            full_scale_upper_limit)
        operating_scale = read_operating_scale(config_path, actuator_config)
        lower_limit, upper_limit = calculate_operating_limits(
            full_scale_lower_limit,
            full_scale_upper_limit,
            operating_scale)

        if actuator_data_type in INTEGER_TYPE_RANGES:
            lower_limit = round(lower_limit)
            upper_limit = round(upper_limit)

        return lower_limit, upper_limit

    has_lower_limit = "lowerLimit" in actuator_config
    has_upper_limit = "upperLimit" in actuator_config
    if not has_lower_limit and not has_upper_limit:
        raise ValueError(
            f"{config_path}: actuators[].operatingLimitPercent or explicit lowerLimit/upperLimit is required")

    if not has_lower_limit or not has_upper_limit:
        raise ValueError(
            f"{config_path}: use both lowerLimit and upperLimit, or neither")

    lower_limit = read_finite_scalar(config_path, actuator_config, "lowerLimit")
    upper_limit = read_finite_scalar(config_path, actuator_config, "upperLimit")
    return lower_limit, upper_limit


def validate_full_scale_operating_span(
        config_path, full_scale_lower_limit, full_scale_upper_limit):
    if full_scale_upper_limit <= full_scale_lower_limit:
        raise ValueError(
            f"{config_path}: actuators[].fullScaleUpperLimit must be greater than fullScaleLowerLimit")


def calculate_operating_limits(
        full_scale_lower_limit,
        full_scale_upper_limit,
        operating_scale):
    if is_symmetric_signed_range(
            full_scale_lower_limit,
            full_scale_upper_limit):
        return (
            full_scale_lower_limit * operating_scale,
            full_scale_upper_limit * operating_scale)

    return (
        full_scale_lower_limit,
        full_scale_lower_limit
        + (full_scale_upper_limit - full_scale_lower_limit) * operating_scale)


def is_symmetric_signed_range(full_scale_lower_limit, full_scale_upper_limit):
    full_scale_tolerance = 1e-9
    return (
        full_scale_lower_limit < 0
        and full_scale_upper_limit > 0
        and abs(full_scale_lower_limit + full_scale_upper_limit)
        <= full_scale_tolerance)


def read_operating_scale(config_path, actuator_config):
    operating_limit_percent = read_finite_scalar(
        config_path,
        actuator_config,
        "operatingLimitPercent")

    if operating_limit_percent <= 0 or operating_limit_percent > 100:
        raise ValueError(
            f"{config_path}: actuators[].operatingLimitPercent must be inside (0, 100]")

    return operating_limit_percent / 100


def read_actuator_firmware_config(
        config_path, actuator_config, use_full_scale_input_limits):
    actuator_data_type = canonical_actuator_data_type(
        config_path,
        actuator_config)
    full_scale_lower_limit = read_finite_scalar(
        config_path,
        actuator_config,
        "fullScaleLowerLimit")
    full_scale_upper_limit = read_finite_scalar(
        config_path,
        actuator_config,
        "fullScaleUpperLimit")
    if use_full_scale_input_limits:
        lower_limit = full_scale_lower_limit
        upper_limit = full_scale_upper_limit
    else:
        lower_limit, upper_limit = resolve_actuator_limits(
            config_path,
            actuator_config,
            actuator_data_type,
            full_scale_lower_limit,
            full_scale_upper_limit)

    if upper_limit < lower_limit:
        raise ValueError(
            f"{config_path}: actuators[].upperLimit must be >= lowerLimit")

    if full_scale_upper_limit < full_scale_lower_limit:
        raise ValueError(
            f"{config_path}: actuators[].fullScaleUpperLimit must be >= fullScaleLowerLimit")

    if lower_limit < full_scale_lower_limit:
        raise ValueError(
            f"{config_path}: actuators[].lowerLimit must be inside the full-scale range")

    if upper_limit > full_scale_upper_limit:
        raise ValueError(
            f"{config_path}: actuators[].upperLimit must be inside the full-scale range")

    return {
        "data_type": actuator_data_type,
        "input_lower_limit": lower_limit,
        "input_upper_limit": upper_limit,
        "full_scale_lower_limit": full_scale_lower_limit,
        "full_scale_upper_limit": full_scale_upper_limit,
    }


def read_actuator_firmware_configs(
        config_path, actuator_configs, use_full_scale_input_limits):
    return [
        read_actuator_firmware_config(
            config_path,
            actuator_config,
            use_full_scale_input_limits)
        for actuator_config in actuator_configs
    ]


def common_actuator_data_type(config_path, actuator_firmware_configs):
    actuator_data_type = actuator_firmware_configs[0]["data_type"]

    for actuator_index, actuator_firmware_config in enumerate(
            actuator_firmware_configs,
            start=1):
        if actuator_firmware_config["data_type"] == actuator_data_type:
            continue

        raise ValueError(
            f"{config_path}: actuators[{actuator_index}] uses "
            "a different dataType; MIMO command channels must share one wire type")

    return actuator_data_type


def canonical_actuator_data_type(config_path, actuator_config):
    if "dataType" not in actuator_config:
        raise ValueError(f"{config_path}: missing actuators[].dataType")

    data_type = str(actuator_config["dataType"]).strip().lower()

    if data_type in INTEGER_TYPE_RANGES or data_type in {"single", "double"}:
        return data_type

    if data_type in {"float", "float32"}:
        return "single"

    raise ValueError(f"{config_path}: unsupported actuators[].dataType {data_type!r}")


def format_actuator_literal(config_path, actuator_data_type, key, value):
    if actuator_data_type in INTEGER_TYPE_RANGES:
        return format_integer_literal(config_path, actuator_data_type, key, value)

    return format_float_literal(value, actuator_data_type)


def format_integer_literal(config_path, actuator_data_type, key, value):
    rounded_value = round(value)

    if abs(value - rounded_value) > 1e-9:
        raise ValueError(f"{config_path}: actuators[].{key} must be an integer")

    lower_bound, upper_bound = INTEGER_TYPE_RANGES[actuator_data_type]
    integer_value = int(rounded_value)

    if integer_value < lower_bound or integer_value > upper_bound:
        raise ValueError(
            f"{config_path}: actuators[].{key} does not fit {actuator_data_type}")

    if actuator_data_type.startswith("uint"):
        return f"{integer_value}u"

    return str(integer_value)


def format_float_literal(value, data_type):
    literal = f"{value:.9g}"

    if "." not in literal and "e" not in literal.lower():
        literal = f"{literal}.0"

    if data_type == "single":
        return f"{literal}f"

    return literal


def append_define(name, value):
    env.Append(CPPDEFINES=[(name, value)])


def append_indexed_actuator_define(
        prefix,
        actuator_index,
        define_suffix,
        config_key,
        value,
        actuator_data_type,
        config_path):
    append_define(
        f"{prefix}_ACTUATOR_{actuator_index}_{define_suffix}",
        format_actuator_literal(config_path, actuator_data_type, config_key, value))


def append_actuator_defines(
        prefix, actuator_firmware_configs, actuator_data_type, config_path):
    append_define(
        f"{prefix}_ACTUATOR_COUNT",
        f"{len(actuator_firmware_configs)}u")

    for actuator_index, actuator_firmware_config in enumerate(
            actuator_firmware_configs,
            start=1):
        for define_suffix, config_key, firmware_key in ACTUATOR_DEFINE_FIELDS:
            append_indexed_actuator_define(
                prefix,
                actuator_index,
                define_suffix,
                config_key,
                actuator_firmware_config[firmware_key],
                actuator_data_type,
                config_path)


def pin_define_suffix(pin_name):
    suffix = ""
    for char in pin_name:
        if char.isupper() and suffix:
            suffix += "_"

        suffix += char.upper()

    return suffix


def append_pin_defines(prefix, config_path, mcu_config):
    pins_config = read_object(config_path, mcu_config, "pins")

    for pin_name in pins_config:
        append_define(
            f"{prefix}_{pin_define_suffix(pin_name)}_PIN",
            str(read_integer(config_path, pins_config, pin_name)))


def derived_horizon_threshold_rad(config_path, project_config):
    mcu_config = read_object(config_path, project_config, "mcu")
    rig_config = read_object(config_path, project_config, "rig")
    sample_rate_hz = read_positive_scalar(config_path, mcu_config, "sampleRateHz")
    center_of_mass_arm_estimate_m = read_positive_scalar(
        config_path,
        rig_config,
        "centerOfMassArmEstimateMeters")
    minimum_center_of_mass_arm_m = (
        center_of_mass_arm_estimate_m
        * (1.0 - CENTER_OF_MASS_ARM_MARGIN_FRACTION))
    detection_to_stop_seconds = 2.0 / sample_rate_hz
    return (
        0.5 * GRAVITY_METERS_PER_SECOND_SQUARED
        / minimum_center_of_mass_arm_m
        * (detection_to_stop_seconds ** 2))


def read_actuator_limit_source():
    return read_project_option_choice(
        "custom_actuator_limit_source",
        {"configured", "full_scale"},
        "configured")


def read_horizon_threshold_source(define_prefix):
    default_value = "none"
    if define_prefix != "AEROPENDULUM":
        return read_project_option_choice(
            "custom_horizon_threshold_source",
            {"none"},
            default_value)

    return read_project_option_choice(
        "custom_horizon_threshold_source",
        {"derived", "none"},
        "derived")


def should_emit_horizon_threshold(horizon_threshold_source):
    return horizon_threshold_source == "derived"


def use_full_scale_input_limits(actuator_limit_source):
    return actuator_limit_source == "full_scale"


config_file = resolve_project_path(
    get_required_project_option("custom_plant_config_file"))
define_prefix = get_required_project_option("custom_cpp_define_prefix")
project_config = read_project_config(config_file)
mcu_config = read_object(config_file, project_config, "mcu")
actuator_configs = read_actuator_configs(config_file, project_config)
actuator_limit_source = read_actuator_limit_source()
horizon_threshold_source = read_horizon_threshold_source(define_prefix)

control_loop_rate_hz = read_positive_integer(
    config_file,
    mcu_config,
    "sampleRateHz")
actuator_firmware_configs = read_actuator_firmware_configs(
    config_file,
    actuator_configs,
    use_full_scale_input_limits(actuator_limit_source))
actuator_data_type = common_actuator_data_type(
    config_file,
    actuator_firmware_configs)

append_define(
    f"{define_prefix}_CONTROL_LOOP_RATE_HZ",
    f"{control_loop_rate_hz}u")
append_pin_defines(define_prefix, config_file, mcu_config)
append_actuator_defines(
    define_prefix,
    actuator_firmware_configs,
    actuator_data_type,
    config_file)
append_actuator_defines(
    "SYS_ID",
    actuator_firmware_configs,
    actuator_data_type,
    config_file)

if should_emit_horizon_threshold(horizon_threshold_source):
    horizon_threshold_rad = derived_horizon_threshold_rad(
        config_file,
        project_config)
    append_define(
        f"{define_prefix}_HORIZON_THRESHOLD_RAD",
        format_float_literal(horizon_threshold_rad, "single"))

print(f"Loaded plant firmware config from {config_file}")
