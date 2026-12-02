#!/usr/bin/env python3
"""Decode a Zephyr CTF trace (captured from the firmware's tracing UART) without babeltrace: parses the event
layouts out of Zephyr's TSDL metadata, decodes the stream, and reports per-thread CPU share, context switches and
the control thread's run-time distribution. Writes a JSON summary and a timeline PNG.

  python tools/ctf_report.py build/trace/channel0_0 --metadata $ZEPHYR_BASE/subsys/tracing/ctf/tsdl/metadata
"""
from __future__ import annotations

import argparse
import json
import re
import struct
from collections import defaultdict
from pathlib import Path

TYPES = {"uint8_t": "B", "int8_t": "b", "uint16_t": "H", "uint32_t": "I", "int32_t": "i", "uint64_t": "Q"}


def parse_metadata(text: str) -> dict[int, tuple[str, list[tuple[str, str, int]]]]:
    events = {}
    for m in re.finditer(r"event\s*\{(.*?)\n\};", text, re.S):
        body = m.group(1)
        name = re.search(r"name\s*=\s*(\w+);", body).group(1)
        eid = int(re.search(r"id\s*=\s*(0x[0-9a-fA-F]+|\d+);", body).group(1), 0)
        fields = []
        fm = re.search(r"fields\s*:=\s*struct\s*\{(.*?)\}", body, re.S)
        if fm:
            for line in fm.group(1).strip().splitlines():
                line = line.strip().rstrip(";")
                if not line:
                    continue
                arr = re.match(r"ctf_bounded_string_t\s+(\w+)\[(\d+)\]", line)
                if arr:
                    fields.append((arr.group(1), "str", int(arr.group(2))))
                    continue
                typ, fname = line.split()[:2]
                fields.append((fname, TYPES[typ], 0))
        events[eid] = (name, fields)
    return events


def decode(data: bytes, events: dict) -> list[dict]:
    out, i = [], 0
    while i + 5 <= len(data):
        ts, eid = struct.unpack_from("<IB", data, i)
        if eid not in events:
            raise ValueError(f"unknown event id {eid:#x} at byte {i}")
        i += 5
        name, fields = events[eid]
        ev = {"ts": ts, "event": name}
        for fname, fmt, n in fields:
            if fmt == "str":
                ev[fname] = data[i:i + n].split(b"\0", 1)[0].decode(errors="replace")
                i += n
            else:
                sz = struct.calcsize("<" + fmt)
                if i + sz > len(data):
                    return out
                ev[fname] = struct.unpack_from("<" + fmt, data, i)[0]
                i += sz
        out.append(ev)
    return out


def summarise(evs: list[dict]) -> dict:
    run = defaultdict(int)
    slices: dict[str, list[int]] = defaultdict(list)
    switches = 0
    cur, t_in = None, None
    for e in evs:
        if e["event"] == "thread_switched_in":
            cur, t_in = e.get("name") or hex(e["thread_id"]), e["ts"]
            switches += 1
        elif e["event"] == "thread_switched_out" and cur is not None and t_in is not None:
            dt = (e["ts"] - t_in) & 0xFFFFFFFF
            run[cur] += dt
            slices[cur].append(dt)
            cur = None
    total = sum(run.values()) or 1
    span = (evs[-1]["ts"] - evs[0]["ts"]) & 0xFFFFFFFF if evs else 0
    threads = {}
    for name, t in sorted(run.items(), key=lambda kv: -kv[1]):
        s = sorted(slices[name])
        threads[name] = {"share_percent": round(100 * t / total, 2), "slices": len(s),
                         "slice_p50": s[len(s) // 2], "slice_p99": s[int(len(s) * 0.99)], "slice_max": s[-1]}
    return {"events": len(evs), "span_ts": span, "context_switches": switches, "threads": threads}


def timeline(evs: list[dict], path: Path, window: int = 400) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    sel = [e for e in evs if e["event"] in ("thread_switched_in", "thread_switched_out")]
    sel = sel[len(sel) // 2: len(sel) // 2 + window]
    if not sel:
        return
    t0 = sel[0]["ts"]
    rows: dict[str, list[tuple[float, float]]] = defaultdict(list)
    cur, t_in = None, None
    for e in sel:
        if e["event"] == "thread_switched_in":
            cur, t_in = e.get("name") or hex(e["thread_id"]), (e["ts"] - t0) & 0xFFFFFFFF
        elif cur is not None:
            t = (e["ts"] - t0) & 0xFFFFFFFF
            rows[cur].append((t_in, t - t_in))
            cur = None
    fig, ax = plt.subplots(figsize=(10, 2.8), constrained_layout=True)
    for k, (_name, bars) in enumerate(sorted(rows.items())):
        ax.broken_barh(bars, (k - 0.4, 0.8))
    ax.set_yticks(range(len(rows)), sorted(rows))
    ax.set_xlabel("trace timestamp (relative)")
    ax.set_title("Zephyr CTF trace: thread activity, firmware in QEMU lock-stepped with the plant")
    fig.savefig(path, dpi=130)
    plt.close(fig)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("stream", type=Path)
    ap.add_argument("--metadata", type=Path, required=True)
    ap.add_argument("--out", type=Path, default=None)
    a = ap.parse_args()
    evs = decode(a.stream.read_bytes(), parse_metadata(a.metadata.read_text()))
    s = summarise(evs)
    out = a.out or a.stream.parent
    (out / "trace_summary.json").write_text(json.dumps(s, indent=2))
    try:
        timeline(evs, out / "trace_timeline.png")
    except ImportError:
        pass
    print(json.dumps(s, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
