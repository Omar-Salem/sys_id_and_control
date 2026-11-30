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

# Filters belong to the active plant, even when its firmware shares motor sources.
filter_header = project_dir.parent / (project_dir.parent.name + "_common") / "src/generated_measurement_filter/GeneratedMeasurementFilter.h"
env.Append(CPPDEFINES=[("DC_MOTOR_MEASUREMENT_FILTER_HEADER", env.StringifyMacro(str(filter_header)))])
env.Append(CPPPATH=[str(project_dir / "src/generated_controller")])
