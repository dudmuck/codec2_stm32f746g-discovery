#!/usr/bin/env python3
"""Two radio processes with scripted quarter-dB SNR on each direction."""

import os
import re
import subprocess
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass

from adr_matrix import BUILD, HERE, read_node


@dataclass
class Station:
    transmitted: list[int]
    sent: list[tuple[int, int]]
    requests: list[int]
    received: list[tuple[int, int]]
    concealed: int


def run_case(name, snr_a, snr_b, turns=8, flags="", **fault):
    env = dict(
        os.environ,
        SIM_ADR_SNR_A=",".join(map(str, snr_a)),
        SIM_ADR_SNR_B=",".join(map(str, snr_b)),
        SIM_ADR_TURNS=str(turns),
        **fault,
    )
    tag = f"adr_adaptive_{name}"
    subprocess.run(["./run.sh", "3", "1", "NT" + flags, tag], cwd=HERE, env=env, check=True)
    result = []
    for node in "ab":
        log = (BUILD / "out" / f"{tag}.{node}.log").read_text()
        stats, ends, _ = read_node(tag, node)
        starts = re.findall(r"^ADR TX start rung=(\d+) request=(\d+) pinned=(\d+)", log, re.M)
        pinned = "P" in flags and node == "a"
        assert all(int(pin) == pinned for _, _, pin in starts), (tag, node, starts)
        tx = [int(rung) for rung, _, _ in starts]
        assert tx == [rung for rung, _ in ends], (tag, node, starts, ends)
        rx = re.findall(r"^ADR RX end \w+ rung=(\d+) frames=(\d+)", log, re.M)
        assert stats["bad"] == stats["overflow"] == 0, (tag, node, stats)
        assert tx and tx[0] == (0 if pinned else 8), (tag, node, starts)
        requests = [int(request) for _, request, _ in starts]
        result.append(Station(tx, ends, requests, [(int(rung), int(frames)) for rung, frames in rx],
                              stats["concealed"]))
    return result


def check_static(name, snr_a, snr_b, rung_a, rung_b):
    a, b = run_case(name, [snr_a], [snr_b])
    assert a.transmitted == [8, rung_a, rung_a, rung_a], (name, a, b)
    assert b.transmitted == [8, rung_b, rung_b, rung_b], (name, a, b)
    assert len(a.received) == len(b.received) == 4, (name, a, b)
    assert all(frames for _, frames in a.received + b.received), (name, a, b)
    assert a.concealed == b.concealed == 0, (name, a, b)


def check_pinned_zero():
    a, b = run_case("pinned_zero", [32], [32], flags="P")
    assert a.transmitted == [0, 0, 0, 0], (a, b)
    assert b.transmitted == [8, 1, 1, 1], (a, b)
    assert b.requests == [1, 1, 1, 1], (a, b)
    assert b.received == a.sent and a.received == b.sent, (a, b)
    assert a.concealed == b.concealed == 0, (a, b)


def check_ramp():
    ramp = [32, 8, 0, -6, -12, -18, -24, -30, -36, -42, -48, -54, -60,
            -66, -72, -76, -80, -84, -68, -60, -52, -44, -36, -28, -20, -12, -4, 4, 12, 32, 32]
    a, b = run_case("ramp", ramp, ramp, turns=2 * len(ramp))
    for node in (a, b):
        assert node.transmitted[1] == 1 and node.transmitted[-1] == 1, (a, b)
        assert 6 in node.transmitted and 7 in node.transmitted[2:] and 8 in node.transmitted[2:], (a, b)
        assert len(node.received) == len(ramp) and all(frames for _, frames in node.received), (a, b)


def check_fixed_boundary(name, snr, boundary_rung):
    a, b = run_case(name, [snr], [snr], turns=24, SIM_ADR_JITTER_QDB="4")
    for node in (a, b):
        assert len(node.transmitted) == len(node.received) == 12, (name, a, b)
        assert all(frames for _, frames in node.received), (name, a, b)
        settled = node.transmitted[2:]
        assert all(rung in (boundary_rung, boundary_rung + 1) for rung in settled), (name, a, b)
        switched = [a != b for a, b in zip(settled, settled[1:])]
        assert sum(switched) <= 2, (name, settled)
        assert not any(all(changes) for changes in zip(switched, switched[1:], switched[2:])), (name, settled)
        print(f"RATE STABILITY {name}: {sum(switched)} changes (target <=2), {settled}", flush=True)


def check_touch_commands():
    tag = "adr_touch_commands"
    subprocess.run(["./run.sh", "3", "2", "WT", tag], cwd=HERE, check=True)
    log = (BUILD / "out" / f"{tag}.a.log").read_text()
    events = re.findall(r"^(UI ADR busy|Adaptive ADR listening|Fixed radio mode)", log, re.M)
    assert events == ["UI ADR busy", "UI ADR busy", "Adaptive ADR listening",
                      "UI ADR busy", "Fixed radio mode"], events


def check_fade():
    snr = [32, 32, -29]
    a, b = run_case("fade", snr, snr, turns=10)
    for node in (a, b):
        assert node.transmitted == [8, 1, 1, 3, 3], (a, b)
        assert [rung for rung, _ in node.received] == [8, 1, 1, 3, 3], (a, b)
        assert node.received[2][1] == 0, (a, b)
        assert all(frames for _, frames in node.received[:2] + node.received[3:]), (a, b)


def check_lost(name, side):
    fault = {f"SIM_DROP_ADR_{side}": "announce", f"SIM_DROP_ADR_{side}_OVER": "3"}
    a, b = run_case(name, [32], [32], turns=10, **fault)
    affected = b if side == "A" else a
    peer = a if side == "A" else b
    assert affected.transmitted == ([8, 1, 8, 1, 1] if side == "A" else [8, 1, 1, 8, 1]), (a, b)
    assert affected.requests[2 if side == "A" else 3] == 15, (a, b)
    assert peer.transmitted[3] == 8, (a, b)
    assert len(affected.received) == 4 and all(frames for _, frames in affected.received), (a, b)
    assert all(frames for _, frames in peer.received), (a, b)


def check_lost_end():
    a, b = run_case("lost_end", [32], [32], turns=8, SIM_DROP_ADR_A="end")
    assert a.transmitted == [8, 8, 1, 1], (a, b)
    assert b.transmitted == [8, 1, 1, 1], (a, b)
    assert len(a.received) == len(b.received) == 4, (a, b)
    assert all(frames for _, frames in a.received + b.received), (a, b)


def check_early_announce():
    a, b = run_case("early_announce", [32], [32], turns=4, flags="E", SIM_DROP_ADR_A="end")
    assert a.transmitted == [8, 8, 1], (a, b)
    assert b.received[0] == (8, 16), (a, b)
    assert b.received[1:] == a.sent[1:], (a, b)


def check_collision():
    a, b = run_case("collision", [32], [32], flags="C")
    for node in (a, b):
        assert node.transmitted == [8, 8, 1, 1, 1], (a, b)
        assert len(node.received) == 4 and all(frames for _, frames in node.received), (a, b)


def main():
    cases = {
        "strong": lambda: check_static("strong", 32, 32, 1, 1),
        "pinned rung 0": check_pinned_zero,
        "weak": lambda: check_static("weak", -70, -70, 7, 7),
        "held rung 8": lambda: check_static("held_rung_8", -81, -81, 8, 8),
        "held fast boundary": lambda: check_fixed_boundary("fixed_fast", -5, 1),
        "held mid boundary": lambda: check_fixed_boundary("fixed_mid", -27, 3),
        "held Codec2 boundary": lambda: check_fixed_boundary("fixed_codec", -60, 6),
        "asymmetric": lambda: check_static("asymmetric", -45, 32, 5, 1),
        "ramp": check_ramp,
        "fade": check_fade,
        "lost announce": lambda: check_lost("lost_announce", "A"),
        "lost reply": lambda: check_lost("lost_reply", "B"),
        "lost end": check_lost_end,
        "early announce after lost end": check_early_announce,
        "collision": check_collision,
        "touch commands while idle and busy": check_touch_commands,
    }
    with ThreadPoolExecutor(max_workers=4) as executor:
        pending = {name: executor.submit(case) for name, case in cases.items()}
        for name, job in pending.items():
            job.result()
            print(f"PASS adaptive ADR {name}", flush=True)


if __name__ == "__main__":
    main()
