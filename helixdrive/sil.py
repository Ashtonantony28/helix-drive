"""Host SIL: the production C library (firmware/lib/drivectl) loaded through ctypes.

Build: `cmake -S firmware/lib/drivectl -B build/host -G Ninja && ninja -C build/host` (done on demand).
The object exposes the same interface as ref_ctrl.RefDrive so scenarios can run either controller.
"""
from __future__ import annotations

import ctypes as C
import subprocess
from pathlib import Path

from .params import ROOT
from .ref_ctrl import Cmd

LIB_DIR = ROOT / "firmware" / "lib" / "drivectl"
BUILD = ROOT / "build" / "host"
SO = BUILD / "libdrivectl_shared.so"
TELEM_KEYS = ["ia", "ib", "id", "iq", "vd", "vq", "id_ref", "iq_ref", "vel_ref", "q", "qd", "p_ref",
              "theta_e", "iq_limit"]


def build(force: bool = False) -> Path:
    srcs = list(LIB_DIR.rglob("*.c")) + list(LIB_DIR.rglob("*.h")) + [LIB_DIR / "CMakeLists.txt"]
    if force or not SO.exists() or max(s.stat().st_mtime for s in srcs) > SO.stat().st_mtime:
        subprocess.run(["cmake", "-S", str(LIB_DIR), "-B", str(BUILD), "-G", "Ninja",
                        "-DCMAKE_BUILD_TYPE=Release"], check=True, capture_output=True)
        subprocess.run(["ninja", "-C", str(BUILD)], check=True, capture_output=True)
    return SO


class SilDrive:
    def __init__(self) -> None:
        self.lib = C.CDLL(str(build()))
        L = self.lib
        L.sil_new.restype = C.c_void_p
        L.sil_free.argtypes = [C.c_void_p]
        L.sil_step.argtypes = [C.c_void_p, C.POINTER(C.c_int32), C.POINTER(C.c_float),
                               C.POINTER(C.c_float), C.POINTER(C.c_float)]
        L.sil_enable.argtypes = [C.c_void_p, C.c_int]
        L.sil_clear.argtypes = [C.c_void_p]
        L.sil_clear.restype = C.c_int
        L.sil_cmd.argtypes = [C.c_void_p, C.c_int, C.c_float, C.c_float, C.c_float, C.c_float]
        L.sil_raise.argtypes = [C.c_void_p, C.c_uint]
        self.h = L.sil_new()
        self._im = (C.c_int32 * 5)()
        self._fm = (C.c_float * 2)()
        self._out = (C.c_float * 4)()
        self._tel = (C.c_float * 18)()
        self.t: dict[str, float] = {}
        self.state = 0
        self.faults = 0

    def __del__(self) -> None:
        try:
            self.lib.sil_free(self.h)
        except Exception:  # pragma: no cover - interpreter shutdown
            pass

    def enable(self, en: bool = True) -> None:
        self.lib.sil_enable(self.h, 1 if en else 0)

    def clear_faults(self) -> bool:
        return bool(self.lib.sil_clear(self.h))

    def set_cmd(self, c: Cmd) -> None:
        self.lib.sil_cmd(self.h, c.mode, c.pos_target, c.vel_target, c.tau_target, c.tau_ff)

    def raise_fault(self, f: int) -> None:
        self.lib.sil_raise(self.h, f)

    def step(self, m: dict) -> tuple[bool, list[float]]:
        im, fm = self._im, self._fm
        im[0], im[1], im[2], im[3], im[4] = (m["adc_a"], m["adc_b"], m["enc_raw"], m["enc_out_raw"],
                                             1 if m["enc_valid"] else 0)
        fm[0], fm[1] = m["vbus"], m["temp_c"]
        self.lib.sil_step(self.h, im, fm, self._out, self._tel)
        tel = list(self._tel)
        self.t = dict(zip(TELEM_KEYS, tel[:14]))
        self.state, self.faults = int(tel[16]), int(tel[17])
        o = list(self._out)
        return o[0] > 0.5, o[1:4]
