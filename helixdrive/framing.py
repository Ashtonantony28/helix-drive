"""HIL link framing (docs/adr/0004): COBS-encoded frames, 0x00 delimited, CRC-16/CCITT-FALSE trailer.
Mirror of firmware/app/src/frame.c. Payload layouts are little-endian packed structs (FMT below)."""
from __future__ import annotations

import struct

T_SENSOR, T_CMD = 0x01, 0x02
T_ACTUATE, T_HELLO, T_ACK = 0x81, 0x82, 0x83
(OP_ENABLE, OP_DISABLE, OP_CLEAR, OP_SET, OP_INJECT_HANG, OP_PING, OP_INJECT_COMMS_FAULT,
 OP_REPORT) = 1, 2, 3, 4, 5, 6, 7, 8

FMT = {
    T_SENSOR: "<BIhhHHBff",           # type, tick, adc_a, adc_b, enc, enc_out, flags, vbus, temp
    T_ACTUATE: "<BIBHHHBHffff",       # type, tick, pwm_en, ccr a b c, state, faults, q, iq, iq_ref, p_ref
    T_HELLO: "<BBI16s",               # type, reset_reason, boot_count, version
    T_ACK: "<BBB",                    # type, op, result
}
CMD_SET_FMT = "<BBBffff"              # type, op, mode, pos, vel, tau, tau_ff
CMD_FMT = "<BB"                       # type, op


def crc16(data: bytes, crc: int = 0xFFFF) -> int:
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def cobs_encode(data: bytes) -> bytes:
    """Canonical COBS, same algorithm as frame_encode() in firmware/app/src/frame.c."""
    out = bytearray([0])
    code_idx, code = 0, 1
    for byte in data:
        if byte == 0:
            out[code_idx] = code
            code_idx, code = len(out), 1
            out.append(0)
        else:
            out.append(byte)
            code += 1
            if code == 0xFF:
                out[code_idx] = code
                code_idx, code = len(out), 1
                out.append(0)
    out[code_idx] = code
    return bytes(out)


def cobs_decode(data: bytes) -> bytes:
    out = bytearray()
    i = 0
    while i < len(data):
        code = data[i]
        if code == 0:
            raise ValueError("zero in COBS data")
        i += 1
        out += data[i:i + code - 1]
        i += code - 1
        if code < 0xFF and i < len(data):
            out.append(0)
    return bytes(out)


def encode(payload: bytes) -> bytes:
    body = payload + struct.pack("<H", crc16(payload))
    return cobs_encode(body) + b"\x00"


def decode(frame: bytes) -> bytes:
    body = cobs_decode(frame)
    if len(body) < 3:
        raise ValueError("short frame")
    payload, crc = body[:-2], struct.unpack("<H", body[-2:])[0]
    if crc16(payload) != crc:
        raise ValueError("bad crc")
    return payload


def sensor(tick: int, m: dict) -> bytes:
    return encode(struct.pack(FMT[T_SENSOR], T_SENSOR, tick & 0xFFFFFFFF, m["adc_a"], m["adc_b"], m["enc_raw"],
                              m["enc_out_raw"], 1 if m["enc_valid"] else 0, m["vbus"], m["temp_c"]))


def cmd(op: int) -> bytes:
    return encode(struct.pack(CMD_FMT, T_CMD, op))


def cmd_set(mode: int, pos: float = 0.0, vel: float = 0.0, tau: float = 0.0, tau_ff: float = 0.0) -> bytes:
    return encode(struct.pack(CMD_SET_FMT, T_CMD, OP_SET, mode, pos, vel, tau, tau_ff))


def parse(payload: bytes) -> tuple:
    t = payload[0]
    if t not in FMT:
        raise ValueError(f"unknown frame type {t:#x}")
    return struct.unpack(FMT[t], payload)
