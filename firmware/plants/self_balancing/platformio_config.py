from pathlib import Path

Import("env")

project_dir = Path(env.subst("$PROJECT_DIR"))
plant_scripts_dir = (project_dir / "../../shared").resolve()
encoder_scripts_dir = (project_dir / "../../../sensors/encoder").resolve()

for script_path in (
        plant_scripts_dir / "load_plant_firmware_config.py",
        encoder_scripts_dir / "load_encoder_firmware_config.py"):
    env.SConscript(
        str(script_path),
        exports="env")
