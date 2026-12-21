"""Extra OpenPLC containers, so independent tests can run at the same time, each with its own PLC.

    python tests/plc_pool.py up 5      start 5 PLCs on 127.0.0.11 to 127.0.0.15 and load plc/solar_tracker_plc
    python tests/plc_pool.py down 5    remove them

Each PLC has its own loopback address, because openplc-cli only uploads to port 8443. The main PLC (127.0.0.1,
used by FUXA and Simulink) is not touched.
"""

from __future__ import annotations

from concurrent.futures import ThreadPoolExecutor
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile
import time

ROOT = Path(__file__).resolve().parent.parent
NAME = "fv-plc-test-"
CLI = Path(os.environ.get("LOCALAPPDATA", "")) / "Programs" / "openplc-cli" / "openplc-cli.cmd"


def image() -> str:
    """Same image as docker-compose.yml."""
    return re.search(r"image:\s*(ghcr\.io/autonomy-logic/\S+)", (ROOT / "docker-compose.yml").read_text(encoding="utf-8")).group(1)


def host(n: int) -> str:
    return f"127.0.0.{10 + n}"


def wait_scanning(address: str, timeout_s: float = 60.0) -> None:
    """Wait until the PLC answers and its scan counter (%MW35) advances."""
    from pymodbus.client import ModbusTcpClient
    t0, last = time.time(), None
    while time.time() - t0 < timeout_s:
        client = ModbusTcpClient(address, port=502, timeout=2.0)
        try:
            if client.connect():
                now = client.read_holding_registers(35, count=1).registers[0]
                if last is not None and now != last:
                    return
                last = now
        except Exception:
            pass
        finally:
            client.close()
        time.sleep(0.5)
    raise RuntimeError(f"PLC at {address} is not scanning")


def start(n: int) -> str:
    subprocess.run(["docker", "rm", "-f", f"{NAME}{n}"], capture_output=True)
    subprocess.run(["docker", "run", "-d", "--name", f"{NAME}{n}", "--cap-add", "SYS_NICE", "--cap-add", "SYS_RESOURCE",
                    "-p", f"{host(n)}:502:502", "-p", f"{host(n)}:8443:8443", image()],
                   check=True, capture_output=True)
    # Each upload builds in its own copy of the project, so parallel builds do not mix
    with tempfile.TemporaryDirectory() as tmp:
        project = Path(tmp) / "solar_tracker_plc"
        shutil.copytree(ROOT / "plc" / "solar_tracker_plc", project, ignore=shutil.ignore_patterns("build"))
        out = ""
        for _ in range(12):
            time.sleep(5)
            r = subprocess.run([str(CLI), "upload", str(project), "--host", host(n),
                                "--user", "openplc", "--password", "openplc", "--create-user", "--yes"], capture_output=True, text=True,
                               encoding="utf-8", errors="replace")
            out = r.stdout + r.stderr
            if "Upload complete" in out:
                wait_scanning(host(n))
                return f"PLC {n} ready at {host(n)}"
    raise RuntimeError(f"PLC {n}: {out[-600:]}")


def up(numbers) -> None:
    """Start the PLCs with these numbers. Each suite uses its own range, so two suites can run at the same time:
    1-8 for the normal tests, 9 for pytest and 11-13 for the fault tests."""
    numbers = list(numbers)
    with ThreadPoolExecutor(len(numbers)) as pool:
        for line in pool.map(start, numbers):
            print(line, flush=True)


def down(numbers) -> None:
    for n in numbers:
        subprocess.run(["docker", "rm", "-f", "-v", f"{NAME}{n}"], capture_output=True)


if __name__ == "__main__":
    chosen = range(1, int(sys.argv[2]) + 1)
    up(chosen) if sys.argv[1] == "up" else down(chosen)
