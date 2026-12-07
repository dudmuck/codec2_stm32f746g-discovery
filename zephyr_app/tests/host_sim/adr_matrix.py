#!/usr/bin/env python3
"""Exercise manual ADR role changes, end flags, loss and release timing."""

import os
import re
import subprocess
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path


HERE = Path(__file__).resolve().parent
BUILD = Path(os.environ.get("SIM_BUILD_DIR", HERE / "build")).resolve()
COUNTERS = re.compile(r"([a-z_]+)=(\d+)")


def read_node(tag, node):
    path = BUILD / "out" / f"{tag}.{node}.log"
    log = path.read_text()
    errors = ("AddressSanitizer", "runtime error", "ADR codec unavailable", "ADR TX start failed")
    if any(error in log for error in errors):
        raise AssertionError(path)
    summaries = re.findall(r"^ADR (?:stats|quality): (.*)", log, re.M)
    if len(summaries) != 2:
        raise AssertionError(f"Missing summary in {path}")
    stats = {key: int(value) for line in summaries for key, value in COUNTERS.findall(line)}
    tx_overs = re.findall(r"^ADR TX end rung=(\d+) frames=(\d+)", log, re.M)
    received = re.findall(r"^ADR RX announce rung=(\d+)", log, re.M)
    return stats, [(int(rung), int(frames)) for rung, frames in tx_overs], list(map(int, received))


def validate(rung, fault, release_ms):
    tag = f"adr_{rung}_{fault or 'ok'}_{release_ms}"
    env = dict(os.environ, SIM_EXTRA_MS=str(release_ms), SIM_DROP_ADR_A=fault or "")
    subprocess.run(["./run.sh", str(rung), "2", "AT", tag], cwd=HERE, env=env, check=True)
    a, a_overs, a_rungs = read_node(tag, "a")
    b, b_overs, b_rungs = read_node(tag, "b")
    reply = (rung + 1) % 9
    next_rung = (rung + 2) % 9
    missed_announce = fault in {"announce", "announce_crc", "announce_short"}
    assert [index for index, _ in a_overs] == [rung, next_rung], (tag, a_overs)
    assert [index for index, _ in b_overs] == [reply], (tag, b_overs)
    assert a_rungs == [reply] and a["announce"] == a["end"] == 1, (tag, a)
    assert a["rx"] == b["tx"] and a["concealed"] == a["headers"] == a["timeout"] == 0, (tag, a)

    assert b_rungs == ([next_rung] if missed_announce else [rung, next_rung]), (tag, b_rungs)
    assert b["announce"] == len(b_rungs), (tag, b)
    assert b["end"] == len(b_rungs) - (fault == "end"), (tag, b)
    assert b["timeout"] == (fault == "end"), (tag, b)
    assert b["headers"] == (fault == "header"), (tag, b)

    if missed_announce:
        assert b["rx"] == a_overs[-1][1] and b["concealed"] == 0, (tag, b)
    elif fault == "end":
        assert a_overs[-1][1] <= b["rx"] <= a["tx"] and b["concealed"] == 0, (tag, b)
    elif fault in {"fade", "payload", "payload_right", "check_byte", "check_end"}:
        gated = int(fault == "fade" and rung == 3)
        early = int(rung == 3 and fault != "check_end")
        corrupt_early = int(early and fault in {"fade", "payload"})
        assert b["gated"] == gated and b["concealed"] == 1 + gated, (tag, b)
        assert b["rx"] + b["concealed"] == a["tx"], (tag, b)
        assert b["wrong_played"] == corrupt_early and b["failed_packet_played"] == early, (tag, b)
        assert b["good_concealed"] == gated + int(early or fault.startswith("check")), (tag, b)
        if fault == "payload" and rung == 3:
            log = (BUILD / "out" / f"{tag}.b.log").read_text()
            assert re.search(r"^ADR RX end flag rung=3 frames=\d+ request=4\b", log, re.M), (tag, b)
    elif fault in {"gate_below", "announce_gate_below"}:
        gated = int(rung == 3)
        assert b["concealed"] == b["gated"] == b["good_concealed"] == gated, (tag, b)
        assert b["wrong_played"] == 0 and b["rx"] + gated == a["tx"], (tag, b)
    else:
        missing = {0: 1, 3: 2, 8: 16}[rung] if fault in {"header", "stream"} else 0
        assert b["concealed"] == missing and b["rx"] + missing == a["tx"], (tag, a, b)
    assert a["bad"] == a["overflow"] == b["overflow"] == 0, (tag, a, b)
    assert b["bad"] == (fault in {"fade", "payload", "payload_right"}), (tag, b)
    assert b["payload_crc_fail"] == (fault in {"fade", "payload", "payload_right", "check_byte", "check_end"}), (tag, b)
    assert a["payload_crc_fail"] == 0, (tag, a)
    assert (a["request_from_peer"] == 15) == missed_announce, (tag, a)
    assert b["request_from_peer"] != 15, (tag, b)
    print(f"PASS {tag}", flush=True)


def main():
    cases = [(rung, None, 0) for rung in range(9)]
    cases += [(rung, fault, 0) for rung in (0, 3) for fault in ("stream", "header")]
    cases += [(rung, "fade", 0) for rung in (0, 3)]
    cases += [(rung, fault, 0) for rung in (0, 3) for fault in ("gate_at", "gate_below")]
    cases += [(rung, "payload", 0) for rung in (0, 1, 2, 3)]
    cases += [(0, "payload_right", 0), (0, "check_byte", 0), (3, "check_end", -40)]
    cases += [(3, "announce", 0), (3, "end", 0)]
    cases += [(3, fault, 0) for fault in ("announce_gate_at", "announce_gate_below")]
    cases += [(8, fault, 0) for fault in ("stream", "announce_crc", "announce_short")]
    cases += [(rung, None, offset) for rung in (0, 7, 8) for offset in (-67, 73)]
    with ThreadPoolExecutor(max_workers=6) as executor:
        jobs = [executor.submit(validate, *case) for case in cases]
        for job in jobs:
            job.result()


if __name__ == "__main__":
    main()
