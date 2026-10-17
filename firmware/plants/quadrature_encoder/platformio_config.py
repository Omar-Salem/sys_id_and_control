import sys
from pathlib import Path

Import("env")

platformio_scripts_dir = (
    Path(env.subst("$PROJECT_DIR")) / "../../../platformio_scripts")
sys.path.insert(0, str(platformio_scripts_dir.resolve()))
from project_config import read_project_config


def get_required_project_option(name):
    value = env.GetProjectOption(name)
    if value is None or not str(value).strip():
        raise ValueError(f"PlatformIO option {name} is required")

    return str(value).strip()


def read_object(config_path, config, key):
    value = config.get(key)
    if not isinstance(value, dict):
        raise ValueError(f"{config_path}: {key} must be an object")

    return value


def read_nonnegative_integer(config_path, config, key):
    value = config.get(key)
    if isinstance(value, bool) or not isinstance(value, int) or value < 0:
        raise ValueError(f"{config_path}: {key} must be a nonnegative integer")

    return value


config_path = Path(
    get_required_project_option("custom_plant_config_file"))
if not config_path.is_absolute():
    config_path = Path(env.subst("$PROJECT_DIR")) / config_path
config_path = config_path.resolve()

define_prefix = get_required_project_option("custom_cpp_define_prefix")
project_config = read_project_config(config_path)
mcu_config = read_object(config_path, project_config, "mcu")
pins_config = read_object(config_path, mcu_config, "pins")

for pin_name, define_suffix in (
        ("encoderA", "ENCODER_A_PIN"),
        ("encoderB", "ENCODER_B_PIN")):
    pin = read_nonnegative_integer(config_path, pins_config, pin_name)
    env.Append(CPPDEFINES=[(
        f"{define_prefix}_{define_suffix}",
        str(pin))])

sample_rate_hz = read_nonnegative_integer(
    config_path,
    mcu_config,
    "sampleRateHz")
if sample_rate_hz == 0 or sample_rate_hz > 1000:
    raise ValueError(
        f"{config_path}: sampleRateHz must be inside the range [1, 1000]")

env.Append(CPPDEFINES=[(
    f"{define_prefix}_SAMPLE_RATE_HZ",
    f"{sample_rate_hz}u")])

print(f"Loaded quadrature encoder config from {config_path}")
