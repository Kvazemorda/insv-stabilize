"""ffmpeg location and decoder/encoder selection for the engine.

The engine was written for Intel Quick Sync (hevc_qsv decode, h264_qsv encode). This module stands in for
``subprocess`` inside ``engine.py`` and rewrites ffmpeg command lines for the selected backend:

* ``INSV_HW=qsv``  keep the command lines as written (Intel GPU, fastest);
* ``INSV_HW=cpu``  software HEVC decode and libx264 encode (default, works everywhere, slower).

ffmpeg binary: ``INSV_FFMPEG`` if set, otherwise ``ffmpeg`` from PATH.
"""
import os
import shutil
import subprocess as _sp

PIPE = _sp.PIPE
DEVNULL = _sp.DEVNULL
CalledProcessError = _sp.CalledProcessError


def ffmpeg_path():
    return os.environ.get("INSV_FFMPEG") or shutil.which("ffmpeg") or "ffmpeg"


def ffprobe_path():
    p = os.environ.get("INSV_FFPROBE")
    if p:
        return p
    ff = ffmpeg_path()
    d, name = os.path.split(ff)
    cand = os.path.join(d, name.replace("ffmpeg", "ffprobe")) if d else None
    if cand and os.path.exists(cand):
        return cand
    return shutil.which("ffprobe") or "ffprobe"


def backend():
    return os.environ.get("INSV_HW", "cpu").lower()


def _optional_audio(cmd):
    """'-map 1:a' -> '-map 1:a?': the engine copies audio from the source, a clip without audio must still render."""
    return [("1:a?" if a == "1:a" and i > 0 and cmd[i - 1] == "-map" else a) for i, a in enumerate(cmd)]


def rewrite(cmd):
    """Return the ffmpeg argument list for the current backend (only ffmpeg calls are touched)."""
    cmd = _optional_audio(cmd) if cmd else cmd
    if not cmd or backend() == "qsv":
        return cmd
    if os.path.basename(str(cmd[0])).lower() not in ("ffmpeg", "ffmpeg.exe") and str(cmd[0]) != ffmpeg_path():
        return cmd
    out, i, seen_input = [], 0, False
    th = os.environ.get("ENG_THREADS", "3")
    while i < len(cmd):
        a = cmd[i]
        nxt = cmd[i + 1] if i + 1 < len(cmd) else None
        if a == "-hwaccel" and nxt == "qsv":
            i += 2
            continue
        if a == "-c:v" and nxt in ("hevc_qsv", "h264_qsv") and not seen_input:
            out += ["-threads", th]                                   # input decoder: software HEVC/H.264
            i += 2
            continue
        if a == "-c:v" and nxt == "h264_qsv":                           # output encoder
            q = "21"
            j = i + 2
            rest = []
            while j < len(cmd):
                if cmd[j] == "-global_quality" and j + 1 < len(cmd):
                    q = cmd[j + 1]; j += 2; continue
                if cmd[j] == "-look_ahead" and j + 1 < len(cmd):
                    j += 2; continue
                rest.append(cmd[j]); j += 1
            out += ["-c:v", "libx264", "-crf", str(q), "-preset", "medium", "-pix_fmt", "yuv420p", "-threads", th]
            cmd = cmd[:i] + ["__done__"] + rest
            i += 1
            continue
        if a == "__done__":
            i += 1
            continue
        if a == "-i":
            seen_input = True
        if isinstance(a, str) and "hwdownload,format=nv12" in a:
            a = a.replace("hwdownload,format=nv12", "format=nv12")
        out.append(a)
        i += 1
    return out


def Popen(cmd, *args, **kw):
    return _sp.Popen(rewrite(list(cmd)), *args, **kw)


def run(cmd, *args, **kw):
    return _sp.run(rewrite(list(cmd)), *args, **kw)


def check_output(cmd, *args, **kw):
    return _sp.check_output(rewrite(list(cmd)), *args, **kw)
