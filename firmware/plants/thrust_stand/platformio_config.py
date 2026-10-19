from pathlib import Path

Import("env")

project_dir = Path(env.subst("$PROJECT_DIR"))
plant_scripts_dir = (project_dir / "../shared").resolve()
env.SConscript(
    str(plant_scripts_dir / "load_plant_firmware_config.py"),
    exports="env")
