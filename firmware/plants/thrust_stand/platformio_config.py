import math
import sys
from pathlib import Path

Import("env")

project_dir = Path(env.subst("$PROJECT_DIR"))
plant_scripts_dir = (project_dir / "../shared").resolve()
env.SConscript(
    str(plant_scripts_dir / "load_plant_firmware_config.py"),
    exports="env")

sys.path.insert(0, str((project_dir / "../../platformio_scripts").resolve()))
from project_config import read_project_config

config_path = project_dir / env.GetProjectOption("custom_plant_config_file")
sensor_config = read_project_config(config_path)["ina226"]
address = sensor_config["i2cAddress"]
if isinstance(address, bool) or not isinstance(address, int) or not 0x40 <= address <= 0x4F:
    raise ValueError("ina226.i2cAddress must be an integer in [0x40, 0x4F]")
env.Append(CPPDEFINES=[("THRUST_STAND_INA226_I2C_ADDRESS", address)])
for key, define in (
        ("maxCurrentAmps", "MAX_CURRENT_AMPS"),
        ("shuntResistanceOhms", "SHUNT_RESISTANCE_OHMS")):
    value = sensor_config[key]
    if isinstance(value, bool) or not math.isfinite(value) or value <= 0:
        raise ValueError(f"ina226.{key} must be finite and positive")
    env.Append(CPPDEFINES=[(f"THRUST_STAND_INA226_{define}", f"{float(value)}f")])
