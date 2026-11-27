import math
import sys
from pathlib import Path

Import("env")

project_dir = Path(env.subst("$PROJECT_DIR"))
env.SConscript(
    str((project_dir / "../../shared/load_plant_firmware_config.py").resolve()),
    exports="env")

sys.path.insert(0, str((project_dir / "../../../platformio_scripts").resolve()))
from project_config import read_project_config

config_path = (project_dir / env.GetProjectOption("custom_plant_config_file")).resolve()
config = read_project_config(config_path)
maximum_angle = config["controller"]["maximumAngleDegrees"]
if not math.isfinite(maximum_angle) or not 0 < maximum_angle <= 90:
    raise ValueError("controller.maximumAngleDegrees must be in (0, 90]")
env.Append(CPPDEFINES=[("AEROPENDULUM_MAXIMUM_ANGLE_RAD", f"{math.radians(maximum_angle):.10f}f")])

env.SConscript(
    str((project_dir / "../../../sensors/ina226/load_ina226_firmware_config.py").resolve()),
    exports="env")
