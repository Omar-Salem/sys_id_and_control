from pathlib import Path

Import("env")

project_dir = Path(env.subst("$PROJECT_DIR"))
plant_scripts_dir = (project_dir / "../../shared").resolve()
thrust_stand_scripts_dir = (project_dir / "..").resolve()

for script_path in (
        plant_scripts_dir / "load_plant_firmware_config.py",
        thrust_stand_scripts_dir / "load_hx711_firmware_config.py",
        thrust_stand_scripts_dir / "load_voltage_divider_firmware_config.py"):
    env.SConscript(
        str(script_path),
        exports="env")
