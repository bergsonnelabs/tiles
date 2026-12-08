#!/usr/bin/env python3
"""Host test for sdk/core/core_control.c.

Compiles core_control.c and core_scope.c with the host C compiler against a
scripted link (tools/test_core_control_harness.c), plays Studio by feeding set
frames, and checks what the "device" sent back.

Run:  python3 tools/test_core_control.py
"""
from __future__ import annotations

import os
import shutil
import struct
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))
from scope_decode import ScopeDecoder, crc8  # noqa: E402

CC = os.environ.get("CC") or shutil.which("cc") or shutil.which("gcc") or shutil.which("clang")
_build = tempfile.TemporaryDirectory()
sys.path.insert(0, str(ROOT / "tools/coregen"))
import core_caps  # noqa: E402
core_caps.generate(str(ROOT / "sdk/status/core-w.json"), str(Path(_build.name) / "core_caps.h"))

FLAGS = ["-std=c17", "-Wall", "-Wextra", "-Wshadow", "-Wdouble-promotion", "-Werror", "-O1",
         "-I", _build.name, "-I", str(ROOT / "sdk/core"), "-I", str(ROOT / "sdk/port/stm32/core")]
_exe: Path | None = None

KINDS = {0: "button", 1: "toggle", 2: "slider"}


def harness() -> Path:
    global _exe
    if _exe is None:
        _exe = Path(_build.name) / "harness"
        subprocess.run([CC, *FLAGS, "-DCORE_SCOPE_HOST_TEST", "-o", str(_exe),
                        str(ROOT / "tools/test_core_control_harness.c"),
                        str(ROOT / "sdk/core/core_control.c"),
                        str(ROOT / "sdk/core/core_scope.c")], check=True)
    return _exe


def set_frame(seq: int, cid: int, value: int) -> str:
    body = bytes([0x20, seq, 5, cid]) + struct.pack("<i", value)
    return (b"\xA5\x53" + body + bytes([crc8(body)])).hex()


def frames(stream: bytes) -> list[tuple[int, int, bytes]]:
    """(type, seq, payload) of every CRC-valid frame in the stream."""
    out, i = [], 0
    while i + 6 <= len(stream):
        if stream[i] == 0xA5 and stream[i + 1] == 0x53:
            n = stream[i + 4]
            body = stream[i + 2:i + 5 + n]
            if len(body) == 3 + n and i + 5 + n < len(stream) + 0 and crc8(body) == stream[i + 5 + n]:
                out.append((stream[i + 2], stream[i + 3], body[3:]))
                i += 6 + n
                continue
        i += 1
    return out


def layout(payload: bytes) -> tuple[int, list[dict]]:
    lid, count, p, ctls = payload[0], payload[1], 2, []
    for _ in range(count):
        kind, cid, mn, mx, st, val, nl = struct.unpack_from("<BBiiiiB", payload, p)
        name = payload[p + 19:p + 19 + nl].decode()
        ctls.append(dict(kind=KINDS[kind], id=cid, min=mn, max=mx, step=st, value=val, name=name))
        p += 19 + nl
    return lid, ctls


class Run:
    def __init__(self, *steps: str, scenario: str = "run"):
        out = subprocess.run([str(harness()), scenario, *steps], check=True,
                             capture_output=True).stdout
        self.stream = b""
        self.callbacks: list[tuple[int, int]] = []
        self.values: list[tuple[int, int]] = []
        self.rcs: list[int] = []
        i = 0
        while i < len(out):
            tag = chr(out[i]); (n,) = struct.unpack_from("<H", out, i + 1)
            body = out[i + 3:i + 3 + n]; i += 3 + n
            if tag == "P":
                self.stream += body
            elif tag == "C":
                self.callbacks.append((body[0], struct.unpack_from("<i", body, 1)[0]))
            elif tag == "V":
                self.values.append((body[0], struct.unpack_from("<i", body, 1)[0]))
            elif tag == "R":
                self.rcs.append(struct.unpack_from("<i", body)[0])
        self.frames = frames(self.stream)

    def of(self, t: int) -> list[bytes]:
        return [p for (ft, _, p) in self.frames if ft == t]

    def values_sent(self) -> list[tuple[int, int]]:
        return [(p[0], struct.unpack_from("<i", p, 1)[0]) for p in self.of(0x07)]


@unittest.skipIf(CC is None, "no host C compiler")
class ControlTest(unittest.TestCase):
    def test_announces_on_connect(self):
        r = Run("pump")
        self.assertEqual(r.rcs, [0, 0, 0])
        lays = r.of(0x06)
        self.assertEqual(len(lays), 1)
        lid, ctls = layout(lays[0])
        self.assertEqual([c["name"] for c in ctls], ["Beep", "LED", "Speed"])
        self.assertEqual([c["kind"] for c in ctls], ["button", "toggle", "slider"])
        self.assertEqual(ctls[2], dict(kind="slider", id=3, min=0, max=10, step=2, value=4, name="Speed"))
        self.assertEqual(ctls[1]["value"], 1)
        # The id is the CRC of the descriptor as declared.
        self.assertEqual(lid, crc8(lays[0][1:]))

    def test_reannounces_once_a_second(self):
        r = Run("ms=0", "pump", "ms=500", "pump", "ms=1000", "pump", "ms=2001", "pump")
        self.assertEqual(len(r.of(0x06)), 3)

    def test_nothing_without_a_host(self):
        r = Run("unready", "pump", "set=" + set_frame(0, 2, 0), "pump")
        self.assertEqual(r.stream, b"")

    def test_set_applies_reports_and_calls_back(self):
        r = Run("pump", "set=" + set_frame(0, 3, 8), "pump", "v=3", "changed=3", "changed=3")
        self.assertEqual(r.values, [(3, 8)])
        self.assertEqual(r.callbacks, [(3, 8)])
        self.assertEqual(r.values_sent(), [(3, 8)])
        self.assertEqual(r.rcs[3:], [1, 0])

    def test_value_is_clamped_and_snapped(self):
        r = Run("pump", "set=" + set_frame(0, 3, 7), "pump", "v=3",
                "set=" + set_frame(1, 3, 99), "pump", "v=3",
                "set=" + set_frame(2, 2, 5), "set=" + set_frame(3, 1, -1), "pump", "v=2", "v=1")
        self.assertEqual(r.values, [(3, 8), (3, 10), (2, 1), (1, 1)])

    def test_bad_crc_and_unknown_id_are_ignored(self):
        bad = bytearray(bytes.fromhex(set_frame(0, 3, 6))); bad[-1] ^= 1
        r = Run("pump", "set=" + bad.hex(), "set=" + set_frame(1, 42, 1), "pump", "v=3")
        self.assertEqual(r.values, [(3, 4)])
        self.assertEqual(r.callbacks, [])

    def test_click_faster_than_the_loop_still_presses(self):
        r = Run("pump", "set=" + set_frame(0, 1, 1) + set_frame(1, 1, 0), "pump", "changed=1")
        self.assertEqual(r.callbacks, [(1, 1), (1, 0)])
        self.assertEqual(r.rcs[3:], [1])

    def test_local_change_is_reported(self):
        r = Run("pump", "local=2:0", "pump", "v=2")
        self.assertEqual(r.values, [(2, 0)])
        self.assertEqual(r.values_sent(), [(2, 0)])

    def test_shares_seq_with_scope(self):
        r = Run("scope", "update", "set=" + set_frame(0, 2, 0), "ms=5", "update", "ms=10", "update")
        seqs = [s for (_, s, _) in r.frames]
        self.assertEqual(seqs, list(range(len(seqs))))
        self.assertTrue(r.of(0x01) and r.of(0x02) and r.of(0x06) and r.of(0x07))

    def test_reference_decoder_steps_over_controls(self):
        r = Run("scope", "update", "set=" + set_frame(0, 3, 6), "ms=5", "update", "ms=10", "update")
        dec = ScopeDecoder()
        samples = dec.feed(r.stream)
        self.assertEqual(len(samples), 2)  # the first update only notices the host
        self.assertEqual((dec.dropped, bytes(dec.text)), (0, b""))
        self.assertEqual(dec.control_values, {3: 6})

    def test_limits(self):
        r = Run(scenario="limits")
        self.assertEqual(r.rcs[:3], [0, -1, -1])
        # The table holds CORE_CONTROL_MAX (8): one used, seven more fit.
        self.assertEqual(r.rcs[3:], [0] * 7 + [-1])


if __name__ == "__main__":
    unittest.main()
