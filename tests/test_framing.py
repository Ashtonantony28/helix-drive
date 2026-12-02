import random

import pytest

from helixdrive import framing as F


def test_crc16_ccitt_false_check_value():
    assert F.crc16(b"123456789") == 0x29B1   # catalogue check value for CRC-16/CCITT-FALSE


@pytest.mark.parametrize("n", [0, 1, 2, 253, 254, 255, 600])
def test_cobs_roundtrip(n):
    rng = random.Random(n)
    data = bytes(rng.choice([0, 0, 1, 2, 255]) for _ in range(n))
    enc = F.cobs_encode(data)
    assert 0 not in enc
    assert F.cobs_decode(enc) == data


def test_frame_crc_detects_corruption():
    fr = F.sensor(7, dict(adc_a=2050, adc_b=2040, enc_raw=123, enc_out_raw=4000, enc_valid=True, vbus=48.0,
                          temp_c=25.0))
    assert F.parse(F.decode(fr[:-1]))[1] == 7
    bad = bytearray(fr[:-1])
    bad[5] ^= 0x10
    with pytest.raises(ValueError):
        F.decode(bytes(bad))
