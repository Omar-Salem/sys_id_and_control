import sys
from pathlib import Path

Import("env")

project_dir = Path(env.subst("$PROJECT_DIR"))
plant_scripts_dir = (project_dir / "../shared").resolve()
env.SConscript(
    str(plant_scripts_dir / "load_plant_firmware_config.py"),
    exports="env")

sys.path.insert(0, str((project_dir / "../../platformio_scripts").resolve()))

env.SConscript(
    str((project_dir / "../../sensors/ina226/load_ina226_firmware_config.py").resolve()),
    exports="env")
