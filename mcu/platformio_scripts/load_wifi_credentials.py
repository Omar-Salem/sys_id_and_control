import sys
from pathlib import Path

Import("env")

platformio_scripts_dir = (
    Path(env.subst("$PROJECT_DIR")) / "../../../platformio_scripts")
sys.path.insert(0, str(platformio_scripts_dir.resolve()))
from project_config import read_project_config


def parse_credentials_file(path):
    valid_keys = {"ssid", "password"}
    credentials = {}

    if not path.exists():
        raise ValueError(f"WiFi credentials file is required: {path}")

    for line_number, raw_line in enumerate(path.read_text().splitlines(), 1):
        line = raw_line.strip()

        if not line or line.startswith("#"):
            continue

        if "=" not in line:
            raise ValueError(
                f"{path}:{line_number}: expected KEY=VALUE format")

        key, value = line.split("=", 1)
        normalized_key = key.strip().lower()

        if normalized_key not in valid_keys:
            expected_keys = ", ".join(sorted(valid_keys))
            raise ValueError(
                f"{path}:{line_number}: unknown key {key.strip()!r}; "
                f"expected one of: {expected_keys}")

        credentials[normalized_key] = value.strip().strip("\"'")

    missing_keys = sorted(valid_keys - set(credentials))

    if missing_keys:
        missing_text = ", ".join(missing_keys)
        raise ValueError(f"{path}: missing required keys: {missing_text}")

    blank_keys = sorted(key for key, value in credentials.items() if not value)

    if blank_keys:
        blank_text = ", ".join(blank_keys)
        raise ValueError(f"{path}: empty values are not allowed for: {blank_text}")

    return credentials


def get_required_project_option(name):
    value = env.GetProjectOption(name)
    if value is None:
        raise ValueError(f"PlatformIO option {name} is required")

    value = str(value).strip()
    if not value:
        raise ValueError(f"PlatformIO option {name} is required")

    return value


def resolve_project_path(raw_path):
    path = Path(raw_path)

    if path.is_absolute():
        return path.resolve()

    return (Path(env.subst("$PROJECT_DIR")) / path).resolve()


def read_mcu_endpoint(config_path, project_config):
    if "mcu" not in project_config:
        raise ValueError(f"{config_path}: missing mcu config object")

    mcu_config = project_config["mcu"]
    if not isinstance(mcu_config, dict):
        raise ValueError(f"{config_path}: mcu must be an object")

    if "host" not in mcu_config:
        raise ValueError(f"{config_path}: missing mcu.host")

    if "port" not in mcu_config:
        raise ValueError(f"{config_path}: missing mcu.port")

    host = str(mcu_config["host"]).strip()
    if not host:
        raise ValueError(f"{config_path}: mcu.host must be nonempty")

    if host.lower().endswith(".local"):
        host = host[:-len(".local")]

    port = int(mcu_config["port"])
    if port <= 0 or port > 65535:
        raise ValueError(f"{config_path}: mcu.port must be a TCP port")

    return host, port


def append_define(name, value):
    env.Append(CPPDEFINES=[(name, value)])


def append_string_define(name, value):
    env.Append(CPPDEFINES=[(name, env.StringifyMacro(value))])


project_dir = Path(env.subst("$PROJECT_DIR"))
credentials_file = Path(
    get_required_project_option("custom_wifi_credentials_file"))

if not credentials_file.is_absolute():
    credentials_file = project_dir / credentials_file

credentials_file = credentials_file.resolve()
credentials = parse_credentials_file(credentials_file)

config_file = resolve_project_path(
    get_required_project_option("custom_plant_config_file"))
project_config = read_project_config(config_file)
hostname, tcp_port = read_mcu_endpoint(config_file, project_config)
define_prefix = get_required_project_option("custom_cpp_define_prefix")

append_string_define(f"{define_prefix}_WIFI_SSID", credentials["ssid"])
append_string_define(f"{define_prefix}_WIFI_PASSWORD", credentials["password"])
append_string_define(f"{define_prefix}_WIFI_HOSTNAME", hostname)
append_define(f"{define_prefix}_TCP_PORT", f"{tcp_port}u")
append_string_define("SYS_ID_WIFI_SSID", credentials["ssid"])
append_string_define("SYS_ID_WIFI_PASSWORD", credentials["password"])
append_string_define("SYS_ID_WIFI_HOSTNAME", hostname)
append_define("SYS_ID_TCP_PORT", f"{tcp_port}u")

print(f"Loaded WiFi settings from {credentials_file}")
print(f"Loaded MCU endpoint {hostname}.local:{tcp_port} from {config_file}")
