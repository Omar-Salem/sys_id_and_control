from pathlib import Path

Import("env")


def parse_credentials_file(path):
    valid_keys = {"ssid", "password", "hostname", "port"}
    credentials = {}

    if not path.exists():
        return credentials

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

    return credentials


def get_project_option(name, default_value):
    value = env.GetProjectOption(name, default_value)
    return str(value).strip()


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
    get_project_option(
        "custom_wifi_credentials_file",
        "../wifi_credentials.txt"))

if not credentials_file.is_absolute():
    credentials_file = project_dir / credentials_file

credentials_file = credentials_file.resolve()
credentials = parse_credentials_file(credentials_file)

ssid = credentials.get("ssid", "")
password = credentials.get("password", "")
hostname = credentials.get(
    "hostname",
    get_project_option("custom_wifi_hostname", "dc-motor"))
hostname = normalize_hostname(hostname)
tcp_port = credentials.get(
    "port",
    get_project_option("custom_tcp_port", "4210"))

append_string_define("DC_MOTOR_WIFI_SSID", ssid)
append_string_define("DC_MOTOR_WIFI_PASSWORD", password)
append_string_define("DC_MOTOR_WIFI_HOSTNAME", hostname)
append_define("DC_MOTOR_TCP_PORT", tcp_port)

if credentials_file.exists():
    print(f"Loaded WiFi settings from {credentials_file}")
else:
    print(f"WiFi settings file not found: {credentials_file}")
