"""Exercise the touch and UART startup choices, then the fixed fallback."""

import os
from pathlib import Path
import re
import subprocess


HERE = Path(__file__).resolve().parent
BUILD = Path(os.environ.get("SIM_BUILD_DIR", HERE / "build")).resolve()


def frames(log, pattern):
    match = re.search(pattern, log)
    assert match, pattern
    count = int(match[1])
    assert count > 0, pattern
    return count


subprocess.run(["./run.sh", "3", "2", "TZ", "adr_start"], cwd=HERE,
               env=dict(os.environ, SIM_BUILD_DIR=str(BUILD)), check=True)
a, b = [(BUILD / "out" / f"adr_start.{node}.log").read_text() for node in ("a", "b")]
for log in (a, b):
    assert "AddressSanitizer" not in log and "runtime error" not in log
    assert "A: ADR (fixed fallback 16K)" in log
    assert "Selected ADR at startup (fixed fallback 16K)" in log
    assert log.count("Adaptive ADR listening, starting TX rung 8") == 1
    assert log.count("Fixed radio mode") == 1
    assert "500KHz SF7 917600000Hz" in log
assert frames(a, r"ADR TX end rung=1 frames=(\d+)") == frames(
    b, r"ADR RX end flag rung=1 frames=(\d+)")
assert frames(b, r"Test TX frames: (\d+)") == frames(
    a, r"Test stats: frames=(\d+) dropped=0 dup=0 corrupt=0 gaps=0")
print("ADR startup through touch and UART, ADR over, and fixed 16K fallback passed.")
