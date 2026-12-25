"""Cut a short piece of an Insta360 .insv file and keep the telemetry the engine needs.

A plain ``ffmpeg -c copy`` cut keeps both HEVC streams and the audio, but drops the Insta360 trailer at the end of the
file (gyro/accelerometer, per-frame exposure, lens calibration). This module copies the streams with ffmpeg, starting
exactly on a keyframe, and then appends a rebuilt trailer:

* metadata (record 1): first-frame sensor time (field 24), start time, duration and frame count are moved to the cut;
  lens calibration fields are kept as they are;
* gyro/accelerometer (3), temperature (53), frame timestamps (6), GPS (7): samples inside the cut plus a margin
  (12 s by default: the engine reads the sensors 12 s before and after the range, so a cut gives the same horizon and
  gyro bias as the full file; 1 kHz gyro is about 20 kB per second);
* exposure (4), AAA (9), AAASimulation (11): one record per frame, sliced by frame index;
* thumbnail (2) and fixed-size records (22, 28): copied as is;
* anchors/marks (10), record 29 and other unknown time-dependent records: dropped (format unknown).

``anonymize=True`` replaces the camera serial number (metadata field 1) with ``X`` characters; ``audio=False`` drops the audio track.
"""
import json
import os
import struct
import subprocess

from . import _ff
from . import meta as M

FPS_NUM, FPS_DEN = 60000, 1001


# ---------- protobuf without a schema: edit fields in place ----------
def _varint(buf, i):
    r = s = 0
    while True:
        b = buf[i]; r |= (b & 0x7F) << s; i += 1; s += 7
        if b < 0x80:
            return r, i


def _enc_varint(v):
    out = bytearray()
    while True:
        b = v & 0x7F; v >>= 7
        if v:
            out.append(b | 0x80)
        else:
            out.append(b); return bytes(out)


def pb_fields(buf):
    """[(field, wire type, value, raw bytes of the whole field)] of a protobuf message."""
    out, i = [], 0
    while i < len(buf):
        st = i
        key, i = _varint(buf, i); fn, wt = key >> 3, key & 7
        if wt == 0:
            v, i = _varint(buf, i)
        elif wt == 1:
            v = buf[i:i + 8]; i += 8
        elif wt == 5:
            v = buf[i:i + 4]; i += 4
        elif wt == 2:
            n, i = _varint(buf, i); v = buf[i:i + n]; i += n
        else:
            raise ValueError(f"wire type {wt}")
        out.append((fn, wt, v, buf[st:i]))
    return out


def pb_edit(buf, changes):
    """Copy of a message with some fields replaced. changes: {field: new value or function(old value) -> new value}.
    Varint fields take int, length-delimited fields take bytes. Field order and all other bytes stay as they were."""
    out = bytearray()
    for fn, wt, v, raw in pb_fields(buf):
        if fn not in changes:
            out += raw; continue
        nv = changes[fn](v) if callable(changes[fn]) else changes[fn]
        out += _enc_varint((fn << 3) | wt)
        if wt == 0:
            out += _enc_varint(int(nv))
        elif wt == 2:
            out += _enc_varint(len(nv)) + nv
        else:
            out += nv
    return bytes(out)


def pb_get(buf, fn, default=None):
    for f, wt, v, raw in pb_fields(buf):
        if f == fn:
            return v
    return default


# ---------- trailer ----------
def build_trailer(recs, version):
    """Trailer bytes in the X5 layout: record data, each followed by its 6-byte descriptor; offsets table (record 0)
    with one 10-byte slot per record id; 72-byte footer."""
    blob = bytearray(); slots = {}
    for rid, fmt, data in recs:
        slots[rid] = (fmt, len(data), len(blob))
        blob += data + struct.pack("<BBI", fmt, rid, len(data))
    n_slots = max(31, max(slots) + 1)
    table = bytearray()
    for rid in range(n_slots):
        if rid in slots:
            fmt, size, off = slots[rid]; table += struct.pack("<BBII", rid, fmt, size, off)
        else:
            table += bytes(10)
    blob += table + struct.pack("<BBI", 0, 0, len(table))
    total = len(blob) + 72
    blob += bytes(32) + struct.pack("<II", total, version) + M.MAGIC
    return bytes(blob)


def keyframes(src, stream, t_from, t_to):
    """Keyframe times (s) of a video stream in [t_from, t_to]."""
    r = subprocess.run([_ff.ffprobe_path(), "-v", "error", "-select_streams", f"v:{stream}", "-read_intervals", f"{max(0, t_from)}%{t_to}",
                        "-skip_frame", "nokey", "-show_entries", "frame=pts_time", "-of", "csv=p=0", src], capture_output=True, text=True, check=True)
    return [float(x) for x in r.stdout.split() if x.strip()]


def probe_count(path):
    r = subprocess.run([_ff.ffprobe_path(), "-v", "error", "-count_packets", "-show_entries", "stream=index,codec_type,nb_read_packets,start_time",
                        "-of", "json", path], capture_output=True, text=True, check=True)
    return json.loads(r.stdout)["streams"]


def trim(src, t_from, t_to, out, anonymize=False, margin_s=12.0, audio=True, log=print):
    """Cut src to [keyframe <= t_from, t_to) with the trailer rebuilt. Returns a report dict."""
    fps = FPS_NUM / FPS_DEN
    ver, recs = M.records(src)
    if not recs:
        raise SystemExit("no Insta360 trailer in " + src)
    R = {rid: (fmt, data) for rid, fmt, data in recs}
    md_raw = R[1][1]
    kf = [k for k in keyframes(src, 0, t_from - 4, t_from + 0.01) if k <= t_from + 1e-6]
    kf1 = keyframes(src, 1, t_from - 4, t_from + 0.01)
    if not kf:
        raise SystemExit("no keyframe found before %.3f s" % t_from)
    k_t = kf[-1]
    if not any(abs(k - k_t) < 1e-3 for k in kf1):
        raise SystemExit("streams 0 and 1 have no common keyframe at %.3f s" % k_t)
    k0 = int(round(k_t * fps)); n = int(round((t_to - k_t) * fps))
    log(f"cut from keyframe {k_t:.3f} s (frame {k0}), {n} frames ({n / fps:.3f} s)")

    # -ss exactly on the keyframe (whole microseconds), default timestamp handling: the cut starts at pts 0 with no frame lost.
    # Checked on X5 clips: -ss slightly after the keyframe makes an edit list that hides the first frame; -avoid_negative_ts
    # make_zero shifts video by about 0.76 frame against the audio and against frame k / 59.94.
    us = k0 * FPS_DEN * 1_000_000 / FPS_NUM
    if abs(us - round(us)) > 1e-6:
        raise SystemExit(f"keyframe {k_t:.6f} s is not on a whole microsecond, pick another start")
    tmp = out + ".part.mp4"
    cmd = [_ff.ffmpeg_path(), "-v", "error", "-y", "-ss", f"{round(us) / 1e6:.6f}", "-i", src, "-map", "0:v:0", "-map", "0:v:1"] + (["-map", "0:a?"] if audio else ["-an"]) + [
           "-c", "copy", "-frames:v", str(n), "-t", f"{(n + 0.5) / fps:.6f}", "-map_metadata", "0", "-f", "mp4", tmp]
    subprocess.run(cmd, check=True)
    st = probe_count(tmp)
    vid = [x for x in st if x["codec_type"] == "video"]
    if len(vid) != 2 or any(int(x["nb_read_packets"]) != n or abs(float(x["start_time"])) > 1e-6 for x in vid):
        raise SystemExit(f"cut check failed: {st}")
    mp4_size = os.path.getsize(tmp)

    # time of the new first frame on the sensor clock: exposure records go one per frame (6 before frame 0 on X5)
    t0_old = pb_get(md_raw, 24)
    ex_fmt, ex_data = R[4]; ex_n, ex_rows = M.exposure(ex_data)
    ex_t = [int(round(r[0] * 1e6)) for r in ex_rows]
    lead = 6 if ex_n else 0
    d_us = (ex_t[k0 + lead] - ex_t[lead]) if ex_n and k0 + lead < len(ex_t) else int(round(k0 / fps * 1e6))
    t0_new = t0_old + d_us; t_end = t0_new + int(round(n / fps * 1e6))
    lo, hi = t0_new - int(margin_s * 1e6), t_end + int(margin_s * 1e6)

    def by_time(data, size, scale=1):
        keep = bytearray()
        for k in range(0, len(data) - size + 1, size):
            t = struct.unpack_from("<Q", data, k)[0] * scale
            if lo <= t <= hi:
                keep += data[k:k + size]
        return bytes(keep)

    def by_frame(data, size, first, count):
        return data[first * size:(first + count) * size]

    n_old = pb_get(pb_get(md_raw, 98, b""), 5, 0) or 0
    new, dropped, report = [], [], {}
    for rid, fmt, data in recs:
        if rid == 1:
            continue
        if rid == 3:
            gs, _ = M.gyro(data)
            nd = by_time(data, gs) if gs else b""
            report["gyro_samples"] = len(nd) // gs if gs else 0
        elif rid == 4:
            nd = by_frame(data, ex_n, k0, n + 10) if ex_n else b""
            report["exposure_rows"] = len(nd) // ex_n if ex_n else 0
        elif rid in (9, 11) and n_old and len(data) % n_old == 0:
            nd = by_frame(data, len(data) // n_old, k0, n + 1)
        elif rid == 53 and len(data) % 12 == 0:
            nd = by_time(data, 12)
        elif rid == 6 and len(data) % 8 == 0:
            nd = by_time(data, 8)
        elif rid == 7 and len(data) % 53 == 0:
            utc0 = pb_get(md_raw, 36, 0) / 1000 + k0 / fps; utc1 = utc0 + n / fps
            nd = b"".join(data[k:k + 53] for k in range(0, len(data), 53)
                          if utc0 - margin_s <= struct.unpack_from("<QH", data, k)[0] + struct.unpack_from("<QH", data, k)[1] / 1000 <= utc1 + margin_s)
        elif rid in (2, 5, 22, 28):
            nd = data
        else:
            dropped.append(rid); continue
        if nd:
            new.append((rid, fmt, nd))
        else:
            dropped.append(rid)

    d_ms = int(round(d_us / 1000))
    def f98(old):
        a1, a2 = pb_get(old, 1, 0), pb_get(old, 2, 0)
        u3 = pb_get(old, 3, 0)
        return pb_edit(old, {1: t0_new, 2: t0_new + int((a2 - a1) * n / max(n_old, 1)), 3: u3 + d_ms, 4: u3 + d_ms + int(round(n / fps * 1000)), 5: n})
    changes = {24: t0_new, 36: lambda v: v + d_ms, 98: f98, 10: int(round(n / fps)), 93: int(round(n / fps * 1000)), 9: mp4_size}
    if anonymize:
        changes[1] = lambda v: b"X" * len(v)
    present = {f for f, *_ in pb_fields(md_raw)}
    md_new = pb_edit(md_raw, {k: v for k, v in changes.items() if k in present})
    new.insert(0, (1, R[1][0], md_new))
    order = {29: 0, 28: 1, 22: 2, 11: 3, 10: 4, 9: 5, 4: 6, 3: 7, 2: 8, 1: 9}  # same order as the camera writes them
    new.sort(key=lambda r: order.get(r[0], -1))
    trailer = build_trailer(new, ver)
    with open(tmp, "ab") as f:
        f.write(trailer)
    os.replace(tmp, out)
    report.update({"src": os.path.basename(src), "out": out, "keyframe_s": k_t, "first_frame": k0, "frames": n, "duration_s": round(n / fps, 4),
                   "sensor_t0_us": [t0_old, t0_new], "mp4_bytes": mp4_size, "trailer_bytes": len(trailer), "bytes": os.path.getsize(out),
                   "records": [(r[0], len(r[2])) for r in new], "dropped": dropped, "anonymized": anonymize, "audio": audio})
    return report


def verify(path, log=print):
    """Read the cut back: streams, frame counts, trailer records, gyro time span. Returns a dict."""
    ver, recs = M.records(path)
    R = {rid: data for rid, fmt, data in recs}
    md = M.pb(R[1]) or []
    t0 = next((v for fn, t, v in md if fn == 24), None)
    rng = next((v for fn, t, v in md if fn == 65 and t == "msg"), [])
    gs, rows = M.gyro(R[3], next((v for fn, t, v in rng if fn == 1), 16), next((v for fn, t, v in rng if fn == 2), 2000))
    ex_n, ex = M.exposure(R[4])
    calib = next((v for fn, t, v in md if fn == 54 and t == "str"), "")
    res = {"trailer_version": ver, "records": sorted(R), "gyro_samples": len(rows),
           "gyro_span_s": [round((rows[0][0] * 1e6 - t0) / 1e6, 3), round((rows[-1][0] * 1e6 - t0) / 1e6, 3)] if rows and t0 else None,
           "gyro_hz": round((len(rows) - 1) / (rows[-1][0] - rows[0][0]), 1) if len(rows) > 1 else None,
           "acc_median_g": round(sorted((r[1] ** 2 + r[2] ** 2 + r[3] ** 2) ** 0.5 for r in rows)[len(rows) // 2], 3) if rows else None,
           "exposure_rows": len(ex), "shutter_s_median": sorted(r[1] for r in ex)[len(ex) // 2] if ex else None,
           "lens_calibration_field54": bool(calib), "readout_ms_field25": next((round(v, 3) for fn, t, v in md if fn == 25), None),
           "serial_field1": next((v for fn, t, v in md if fn == 1), None), "streams": probe_count(path)}
    return res
