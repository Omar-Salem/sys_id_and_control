from pathlib import Path

Import("env")
project = Path(env.subst("$PROJECT_DIR"))
shared_plant = project.parent.parent / "dc_motor_velocity"
env.SConscript(str(shared_plant / "platformio_config.py"), exports="env")
source = shared_plant / project.name.replace("dc_motor_position", "dc_motor_velocity") / "src"
firmware = shared_plant.parent.parent
framework = Path(env.PioPlatform().get_package_dir("framework-arduinoespressif32"))
includes = [source, shared_plant / "dc_motor_velocity_common/src", firmware / "common/src", firmware / "sensors/encoder/src"]
includes.extend(framework / "libraries" / name / "src" for name in ("WiFi", "ArduinoOTA", "Update", "ESPmDNS"))
env.Append(CPPPATH=[str(path) for path in includes])
env.BuildSources(str(Path(env.subst("$BUILD_DIR")) / "motor_sources"), str(source), src_filter=["+<*.cpp>", "-<generated_controller/>"])
