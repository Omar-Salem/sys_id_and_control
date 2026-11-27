"""Check mechanically enforceable repository rules against real source files."""
from pathlib import Path
import re
import subprocess

ROOT = Path(__file__).resolve().parents[1]
FORBIDDEN_MATLAB_CALL = re.compile(r"\b(?:isfield|nargin)\s*\(")
PLANT_SOCKET_CALL = re.compile(r"\b(?:tcpclient|tcpserver)\s*\(")
FIRMWARE_SOCKET_TYPE = re.compile(r"\b(?:WiFiClient|WiFiServer)\b")


def violations():
    files = subprocess.check_output(
        ["git", "ls-files", "--cached", "--others", "--exclude-standard"],
        cwd=ROOT, text=True,
    ).splitlines()
    for name in files:
        path = ROOT / name
        if path.suffix == ".m" and path.is_file():
            for number, line in enumerate(path.read_text().splitlines(), 1):
                if FORBIDDEN_MATLAB_CALL.search(line):
                    yield f"{name}:{number}: forbidden MATLAB call"

    # Configured actuator plants use shared acquisition. Sensor-only monitors
    # have no system-identification plant config and are outside this contract.
    for config in sorted((ROOT / "sys_id/plants").glob("*/config.json")):
        plant = config.parent
        for path in (plant / "open_loop").rglob("*.m"):
            for number, line in enumerate(path.read_text().splitlines(), 1):
                if PLANT_SOCKET_CALL.search(line):
                    yield f"{path.relative_to(ROOT)}:{number}: use acquisition.Firmware for transport"
        firmware = ROOT / "firmware/plants" / plant.name
        sources = list((firmware / "src").glob("*"))
        for project in firmware.glob("*_open_loop"):
            sources.extend((project / "src").glob("*"))
        for path in sources:
            if path.suffix not in {".cpp", ".h"}:
                continue
            for number, line in enumerate(path.read_text().splitlines(), 1):
                if FIRMWARE_SOCKET_TYPE.search(line):
                    yield f"{path.relative_to(ROOT)}:{number}: use OpenLoopCommandServer for transport"


if __name__ == "__main__":
    failures = list(violations())
    if failures:
        raise SystemExit("\n".join(failures))
    print("Repository rules passed: forbidden MATLAB calls and shared actuator acquisition transport.")
