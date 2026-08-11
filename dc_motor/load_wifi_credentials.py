from pathlib import Path

Import("env")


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


def normalize_hostname(value):
    hostname = str(value).strip()

    if hostname.lower().endswith(".local"):
        return hostname[:-len(".local")]

    return hostname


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

ssid = credentials["ssid"]
password = credentials["password"]
hostname = get_required_project_option("custom_wifi_hostname")
hostname = normalize_hostname(hostname)
tcp_port = get_required_project_option("custom_tcp_port")

append_string_define("DC_MOTOR_WIFI_SSID", ssid)
append_string_define("DC_MOTOR_WIFI_PASSWORD", password)
append_string_define("DC_MOTOR_WIFI_HOSTNAME", hostname)
append_define("DC_MOTOR_TCP_PORT", tcp_port)

print(f"Loaded WiFi settings from {credentials_file}")
