"""Check fixed-rate and ADR channel changes through the app's command queue."""

import os
from pathlib import Path
import re
import subprocess


HERE = Path(__file__).resolve().parent
BUILD = Path(os.environ.get("SIM_BUILD_DIR", HERE / "build")).resolve()


def check_node(log, channels, busy_count):
    text = log.read_text()
    # The rate menu reports the session frequency and radio init reports it again.
    assert text.count("RF 915.100000 MHz") == 2, log
    actual = re.findall(r"^RF ch (\d+) (\d+\.\d) MHz$", text, re.MULTILINE)
    expected = [(str(channel), f"{903.6 + channel:.1f}") for channel in channels]
    assert actual == expected, (log, actual, expected)
    assert text.count("Channel at limit") == 2, log
    assert text.count("Wait for idle before changing channel") == busy_count, log


env = dict(os.environ, SIM_BUILD_DIR=str(BUILD), SIM_RF_FREQ_HZ="915100000",
           SIM_BIN=str(BUILD / "sim_freq"))
subprocess.run(["./build.sh", "sim_freq"], cwd=HERE, env=env, check=True)
for flags, tag in (("TY", "freq_fixed"), ("ATY", "freq_adr")):
    subprocess.run(["./run.sh", "3", "3", flags, tag], cwd=HERE, env=env, check=True)
    check_node(BUILD / "out" / f"{tag}.a.log", [*range(11, -1, -1), 1], 1)
    check_node(BUILD / "out" / f"{tag}.b.log", [*range(12, 24), 22], 2 if "A" in flags else 1)
    print(f"{tag}: snapping, limits, busy rejection and idle retune passed")
