from math import isfinite
from pathlib import Path

Import("env")


PARAMETER_KEYS = {
    "motion_window_samples": "DC_MOTOR_MOTION_WINDOW_SAMPLES",
    "forward_breakaway_pwm": "DC_MOTOR_FORWARD_BREAKAWAY_PWM",
    "forward_coulomb_pwm": "DC_MOTOR_FORWARD_COULOMB_PWM",
    "reverse_breakaway_pwm": "DC_MOTOR_REVERSE_BREAKAWAY_PWM",
    "reverse_coulomb_pwm": "DC_MOTOR_REVERSE_COULOMB_PWM",
    "minimum_meaningful_forward_velocity_rad_per_sec":
        "DC_MOTOR_MINIMUM_MEANINGFUL_FORWARD_VELOCITY_RAD_PER_SEC",
    "minimum_meaningful_reverse_velocity_rad_per_sec":
        "DC_MOTOR_MINIMUM_MEANINGFUL_REVERSE_VELOCITY_RAD_PER_SEC",
    "stopped_velocity_threshold_rad_per_sec":
        "DC_MOTOR_STOPPED_VELOCITY_THRESHOLD_RAD_PER_SEC",
}

REQUIRED_KEYS = set(PARAMETER_KEYS)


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


def parse_deadzone_parameters_file(path):
    if not path.exists():
        raise ValueError(
            f"Motor deadzone/stiction parameter file is required: {path}")

    values = {}

    for line_number, raw_line in enumerate(path.read_text().splitlines(), 1):
        line = raw_line.strip()

        if not line or line.startswith("#"):
            continue

        if "=" not in line:
            raise ValueError(
                f"{path}:{line_number}: expected KEY=VALUE format")

        key, value = line.split("=", 1)
        normalized_key = key.strip().lower()

        if normalized_key not in PARAMETER_KEYS:
            expected_keys = ", ".join(sorted(PARAMETER_KEYS))
            raise ValueError(
                f"{path}:{line_number}: unknown key {key.strip()!r}; "
                f"expected one of: {expected_keys}")

        if normalized_key == "motion_window_samples":
            count = int(value.strip())
            if count <= 0:
                raise ValueError(f"{path}:{line_number}: motion window must be positive")
            values[normalized_key] = str(count)
            continue
        values[normalized_key] = format_float_literal(
            path,
            line_number,
            value.strip().strip("\"'"))

    missing_keys = sorted(REQUIRED_KEYS - set(values))

    if missing_keys:
        missing_text = ", ".join(missing_keys)
        raise ValueError(f"{path}: missing required keys: {missing_text}")

    return values


def format_float_literal(path, line_number, raw_value):
    normalized_value = raw_value.rstrip("fF")

    if not normalized_value:
        raise ValueError(f"{path}:{line_number}: value is required")

    try:
        numeric_value = float(normalized_value)
    except ValueError as error:
        raise ValueError(
            f"{path}:{line_number}: expected a numeric value") from error

    if not isfinite(numeric_value):
        raise ValueError(
            f"{path}:{line_number}: expected a finite numeric value")

    literal = f"{numeric_value:.9g}"

    if "." not in literal and "e" not in literal.lower():
        literal = f"{literal}.0"

    return f"{literal}f"


def append_float_define(name, value):
    env.Append(CPPDEFINES=[(name, value)])


parameters_file = resolve_project_path(
    get_required_project_option("custom_deadzone_parameters_file"))
parameter_values = parse_deadzone_parameters_file(parameters_file)

for parameter_key, define_name in PARAMETER_KEYS.items():
    append_float_define(define_name, parameter_values[parameter_key])

print(f"Loaded motor deadzone/stiction parameters from {parameters_file}")
