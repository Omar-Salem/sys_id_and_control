import math
import sys
from pathlib import Path

Import("env")

platformio_scripts_dir = (
    Path(env.subst("$PROJECT_DIR")) / "../../../platformio_scripts")
sys.path.insert(0, str(platformio_scripts_dir.resolve()))
from project_config import read_project_config


def read_required_integer(config_path, config, key, minimum):
    if key not in config:
        raise ValueError(f"{config_path}: missing {key}")

    value = config[key]
    if isinstance(value, bool):
        raise ValueError(f"{config_path}: {key} must be an integer")

    try:
        numeric_value = float(value)
    except (TypeError, ValueError) as error:
        raise ValueError(
            f"{config_path}: {key} must be an integer") from error

    if not math.isfinite(numeric_value) or numeric_value != round(numeric_value):
        raise ValueError(f"{config_path}: {key} must be an integer")

    integer_value = int(numeric_value)
    if integer_value < minimum:
        raise ValueError(
            f"{config_path}: {key} must be at least {minimum}")

    return integer_value


def read_calibration_factor(config_path, config):
    if "calibrationFactor" not in config:
        raise ValueError(
            f"{config_path}: missing sensors.hx711.calibrationFactor")

    value = config["calibrationFactor"]
    if isinstance(value, bool):
        raise ValueError(
            f"{config_path}: sensors.hx711.calibrationFactor must be numeric")

    try:
        calibration_factor = float(value)
    except (TypeError, ValueError) as error:
        raise ValueError(
            f"{config_path}: sensors.hx711.calibrationFactor must be numeric") from error

    if not math.isfinite(calibration_factor) or calibration_factor == 0:
        raise ValueError(
            f"{config_path}: set sensors.hx711.calibrationFactor to a finite, nonzero calibrated value")

    return calibration_factor


def read_pin(config_path, pins, key, forbidden_pins):
    pin = read_required_integer(config_path, pins, key, 0)
    if pin > 39:
        raise ValueError(
            f"{config_path}: mcu.pins.{key} must be an ESP32 GPIO from 0 to 39")
    if 6 <= pin <= 11:
        raise ValueError(
            f"{config_path}: mcu.pins.{key} uses a GPIO reserved for ESP32 flash")
    if key == "hx711Sck" and pin >= 34:
        raise ValueError(
            f"{config_path}: mcu.pins.hx711Sck must use an output-capable GPIO")
    if pin in forbidden_pins:
        raise ValueError(
            f"{config_path}: mcu.pins.{key} duplicates another configured pin")

    return pin


def append_define(name, value):
    env.Append(CPPDEFINES=[(name, value)])


project_dir = Path(env.subst("$PROJECT_DIR"))
config_path = Path(env.GetProjectOption("custom_plant_config_file"))
if not config_path.is_absolute():
    config_path = project_dir / config_path
config_path = config_path.resolve()
project_config = read_project_config(config_path)

if "mcu" not in project_config or "pins" not in project_config["mcu"]:
    raise ValueError(f"{config_path}: mcu.pins is required")

mcu_pins = project_config["mcu"]["pins"]
esc_pin = read_pin(config_path, mcu_pins, "esc", set())
hx711_dout_pin = read_pin(config_path, mcu_pins, "hx711Dout", {esc_pin})
read_pin(
    config_path,
    mcu_pins,
    "hx711Sck",
    {esc_pin, hx711_dout_pin})

if "sensors" not in project_config or "hx711" not in project_config["sensors"]:
    raise ValueError(f"{config_path}: sensors.hx711 is required")

hx711_config = project_config["sensors"]["hx711"]
calibration_factor = read_calibration_factor(config_path, hx711_config)
stabilization_time_ms = read_required_integer(
    config_path,
    hx711_config,
    "stabilizationTimeMs",
    1)

define_prefix = str(env.GetProjectOption("custom_cpp_define_prefix")).strip()
if not define_prefix:
    raise ValueError("PlatformIO option custom_cpp_define_prefix is required")

append_define(
    f"{define_prefix}_HX711_CALIBRATION_FACTOR",
    f"{calibration_factor:.9g}f")
append_define(
    f"{define_prefix}_HX711_STABILIZATION_TIME_MS",
    f"{stabilization_time_ms}u")

print(f"Loaded HX711 calibration and pin settings from {config_path}")
