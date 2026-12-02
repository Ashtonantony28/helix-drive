"""HIL-style runner: the real Zephyr firmware image in QEMU, lock-stepped against the Python plant over the
emulated UART (ADR 0004). HilDrive exposes the RefDrive/SilDrive interface, so every sim scenario runs
unchanged against the firmware: `python -m helixdrive.sim --ctrl hil --scenario step`.

Lock-step: one SENSOR frame per current-loop tick, the firmware answers with one ACTUATE frame (timer compare
values). Simulated time therefore advances exactly one tick per exchange regardless of host speed; kernel
time inside QEMU still runs on the host clock, which only the comms supervisor sees (heartbeats keep it fed).
"""
from __future__ import annotations

import math
import os
import shutil
import socket
import subprocess
import time
from pathlib import Path

from . import framing as F
from .params import ROOT, derive
from .ref_ctrl import Cmd

DEFAULT_QEMU = Path.home() / "zephyr-sdk-0.17.4/sysroots/x86_64-pokysdk-linux/usr/bin/qemu-system-arm"
MACHINES = {"mps2/an521/cpu0": ("mps2-an521", "cortex-m33"),
            "mps3/corstone300/an547": ("mps3-an547", "cortex-m55")}
HEARTBEAT_S = 0.05     # host heartbeat period (wall clock), well inside the 200 ms comms timeout


def qemu_bin() -> str:
    env = os.environ.get("HELIX_QEMU")
    if env:
        return env
    if DEFAULT_QEMU.exists():
        return str(DEFAULT_QEMU)
    found = shutil.which("qemu-system-arm")
    if not found:
        raise FileNotFoundError("qemu-system-arm not found (set HELIX_QEMU)")
    return found


class HilDrive:
    def __init__(self, elf: Path, board: str = "mps2/an521/cpu0", log_dir: Path | None = None,
                 icount: int | None = None, trace_file: Path | None = None) -> None:
        self.p = derive()
        self.log_dir = log_dir or (ROOT / "build" / "hil")
        self.log_dir.mkdir(parents=True, exist_ok=True)
        srv = socket.socket()
        srv.bind(("127.0.0.1", 0))
        port = srv.getsockname()[1]
        srv.close()
        machine, cpu = MACHINES[board]
        self.console = self.log_dir / "console.log"
        args = [qemu_bin(), "-machine", machine, "-cpu", cpu, "-nographic", "-vga", "none", "-monitor", "none",
                "-serial", f"file:{self.console}",
                "-serial", f"tcp:127.0.0.1:{port},server=on,wait=on,nodelay=on",
                "-serial", f"file:{trace_file}" if trace_file else "null",
                "-kernel", str(elf)]
        if icount is not None:
            args[1:1] = ["-icount", f"shift={icount}"]
        self.proc = subprocess.Popen(args, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
        self.sock = None
        for _ in range(100):
            try:
                self.sock = socket.create_connection(("127.0.0.1", port), timeout=10)
                break
            except OSError:
                time.sleep(0.05)
        if self.sock is None:
            raise RuntimeError("could not connect to QEMU HIL UART")
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.buf = bytearray()
        self.tick = 0
        self.state = 0
        self.faults = 0
        self.last_hb = 0.0
        self.heartbeat = True
        self.step_timeout = 10.0     # scenarios switch it off to prove the comms-timeout path
        self.hellos: list[tuple] = []
        self.acks: list[tuple] = []
        self.t = dict(ia=math.nan, ib=math.nan, id=math.nan, iq=0.0, vd=math.nan, vq=math.nan, id_ref=math.nan,
                      iq_ref=0.0, vel_ref=math.nan, q=0.0, qd=math.nan, p_ref=0.0, theta_e=math.nan,
                      iq_limit=math.nan)
        self.wait_for(F.T_HELLO)

    # -- transport --
    def _frames(self, timeout: float):
        deadline = time.monotonic() + timeout
        while True:
            idx = self.buf.find(b"\x00")
            if idx >= 0:
                raw = bytes(self.buf[:idx])
                del self.buf[: idx + 1]
                if raw:
                    try:
                        yield F.parse(F.decode(raw))
                    except ValueError:
                        continue
                continue
            left = deadline - time.monotonic()
            if left <= 0:
                raise TimeoutError("HIL: no frame from firmware")
            self.sock.settimeout(left)
            chunk = self.sock.recv(4096)
            if not chunk:
                raise ConnectionError("HIL: QEMU closed the link")
            self.buf += chunk

    def wait_for(self, ftype: int, timeout: float = 10.0) -> tuple:
        for fr in self._frames(timeout):
            if fr[0] == F.T_HELLO:
                self.hellos.append(fr)
            elif fr[0] == F.T_ACK:
                self.acks.append(fr)
            if fr[0] == ftype:
                return fr
        raise AssertionError("unreachable")

    def command(self, frame: bytes) -> tuple:
        self.sock.sendall(frame)
        return self.wait_for(F.T_ACK)

    # -- RefDrive interface --
    def enable(self, en: bool = True) -> None:
        self.command(F.cmd(F.OP_ENABLE if en else F.OP_DISABLE))

    def clear_faults(self) -> bool:
        self.command(F.cmd(F.OP_CLEAR))
        return True

    def set_cmd(self, c: Cmd) -> None:
        self.command(F.cmd_set(c.mode, c.pos_target, c.vel_target, c.tau_target, c.tau_ff))

    def inject(self, op: int) -> tuple:
        return self.command(F.cmd(op))

    def step(self, m: dict) -> tuple[bool, list[float]]:
        now = time.monotonic()
        if self.heartbeat and now - self.last_hb >= HEARTBEAT_S:
            self.command(F.cmd(F.OP_PING))
            self.last_hb = now
        self.sock.sendall(F.sensor(self.tick, m))
        while True:
            fr = self.wait_for(F.T_ACTUATE, timeout=self.step_timeout)
            if fr[1] == (self.tick & 0xFFFFFFFF):
                break
        _, _, pwm, ca, cb, cc, st, faults, q, iq, iq_ref, p_ref = fr
        self.tick += 1
        self.state, self.faults = st, faults
        self.t.update(q=q, iq=iq, iq_ref=iq_ref, p_ref=p_ref)
        per = self.p["pwm_period_ticks"]
        return bool(pwm), [ca / per, cb / per, cc / per]

    def close(self) -> None:
        try:
            if self.sock:
                self.sock.close()
        finally:
            self.proc.terminate()
            try:
                self.proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                self.proc.kill()

    def __del__(self) -> None:
        try:
            self.close()
        except Exception:  # pragma: no cover
            pass
