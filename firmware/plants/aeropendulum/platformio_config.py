from pathlib import Path

Import("env")

project_dir = Path(env.subst("$PROJECT_DIR"))
env.SConscript(
    str((project_dir / "../../shared/load_plant_firmware_config.py").resolve()),
    exports="env")
