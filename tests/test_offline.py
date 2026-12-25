"""Light tests: no video, no ffmpeg. They run in a second on any machine."""
import math
import os
import struct
import subprocess
import sys

import pytest

from insv_stabilize import meta as M, trim as T, _ff


def _metadata(t0_us=1_000_000):
    pb = b""
    pb += b"\x0a" + bytes([5]) + b"TEST1"                      # field 1: serial
    pb += T._enc_varint((24 << 3) | 0) + T._enc_varint(t0_us)   # field 24: first frame on the sensor clock
    pb += T._enc_varint((25 << 3) | 1) + struct.pack("<d", 9.18)  # field 25: readout ms
    rng = T._enc_varint((1 << 3) | 0) + T._enc_varint(32) + T._enc_varint((2 << 3) | 0) + T._enc_varint(2000)
    pb += T._enc_varint((65 << 3) | 2) + T._enc_varint(len(rng)) + rng
    return pb


def _gyro(t0_us, n=2000, hz=1000):
    out = b""
    for k in range(n):
        acc = [0, 1024, 0]                                     # 1 g on y at +-32 g range: 32768 / 32 = 1024 per g
        gyr = [0, 0, 0]
        out += struct.pack("<Q6H", t0_us - 500_000 + k * 1000, *[v + 32768 for v in acc + gyr])
    return out


def _exposure(t0_us, n=60, per=16683):
    return b"".join(struct.pack("<Qd", t0_us + (k - 6) * per, 1 / 500) for k in range(n))


def _clip(tmp_path):
    t0 = 1_000_000
    recs = [(1, 1, _metadata(t0)), (3, 0, _gyro(t0)), (4, 0, _exposure(t0))]
    p = tmp_path / "fake.insv"
    p.write_bytes(b"\0" * 1000 + T.build_trailer(recs, 3))
    return p, t0


def test_trailer_roundtrip(tmp_path):
    p, t0 = _clip(tmp_path)
    ver, recs = M.records(str(p))
    assert ver == 3
    assert sorted(r[0] for r in recs) == [1, 3, 4]
    md = M.pb(next(d for i, f, d in recs if i == 1))
    assert next(v for fn, t, v in md if fn == 24) == t0
    n, rows = M.gyro(next(d for i, f, d in recs if i == 3), 32, 2000)
    assert n == 20 and len(rows) == 2000
    g = sorted(math.sqrt(r[1] ** 2 + r[2] ** 2 + r[3] ** 2) for r in rows)[1000]
    assert abs(g - 1.0) < 1e-3                                 # 1 g at the X5 range
    ne, ex = M.exposure(next(d for i, f, d in recs if i == 4))
    assert ne == 16 and len(ex) == 60


def test_pb_edit_keeps_other_fields():
    md = _metadata(5)
    new = T.pb_edit(md, {24: 123456789, 1: lambda v: b"X" * len(v)})
    assert T.pb_get(new, 24) == 123456789
    assert T.pb_get(new, 1) == b"XXXXX"
    assert T.pb_get(new, 65) == T.pb_get(md, 65)
    assert struct.unpack("<d", T.pb_get(new, 25))[0] == 9.18


def test_engine_time_base(tmp_path):
    """Sensor time relative to the first frame and the frame period, as the engine reads them."""
    pytest.importorskip("cv2")
    from insv_stabilize import engine as E
    p, t0 = _clip(tmp_path)
    t, acc, gyr, md = E.load_imu(str(p))
    assert abs(t[0] + 0.5) < 1e-9 and abs(t[-1] - 1.499) < 1e-9
    import numpy as np
    assert np.allclose(np.linalg.norm(acc, axis=1), 1.0)            # 1 g in camera axes
    assert abs(E.frame_period(str(p)) - 0.016683) < 1e-9


def test_cpu_backend_rewrites_qsv(monkeypatch):
    monkeypatch.setenv("INSV_HW", "cpu")
    ff = _ff.ffmpeg_path()
    dec = [ff, "-v", "error", "-hwaccel", "qsv", "-c:v", "hevc_qsv", "-ss", "1", "-i", "x.insv", "-vf", "hwdownload,format=nv12,scale=720:720",
           "-fps_mode", "passthrough", "-f", "rawvideo", "-"]
    r = _ff.rewrite(dec)
    assert "qsv" not in " ".join(r) and "hevc_qsv" not in r and "format=nv12,scale=720:720" in r and "-fps_mode" in r
    enc = [ff, "-f", "rawvideo", "-i", "-", "-i", "x.insv", "-map", "0:v", "-c:v", "h264_qsv", "-global_quality", "23", "-look_ahead", "0", "-c:a", "aac", "o.mp4"]
    r = _ff.rewrite(enc)
    assert r[r.index("-c:v") + 1] == "libx264" and r[r.index("-crf") + 1] == "23" and "-look_ahead" not in r and r[-1] == "o.mp4"
    monkeypatch.setenv("INSV_HW", "qsv")
    assert _ff.rewrite(dec) == dec


def test_cli_help():
    r = subprocess.run([sys.executable, "-m", "insv_stabilize", "--help"], capture_output=True, text=True)
    assert r.returncode == 0 and "render" in r.stdout and "check" in r.stdout
    r = subprocess.run([sys.executable, "-m", "insv_stabilize", "render", "--help"], capture_output=True, text=True)
    assert r.returncode == 0 and "--fov" in r.stdout and "--view" in r.stdout


def test_audio_map_is_optional(monkeypatch):
    monkeypatch.setenv("INSV_HW", "qsv")
    enc = [_ff.ffmpeg_path(), "-i", "-", "-i", "x.insv", "-map", "0:v", "-map", "1:a", "o.mp4"]
    assert _ff.rewrite(enc)[_ff.rewrite(enc).index("0:v") + 2] == "1:a?"
