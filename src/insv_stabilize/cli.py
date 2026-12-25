"""Command line interface: insv-stabilize <command> ...

Commands:
  info     telemetry summary of a .insv file (gyro, exposure, lens calibration)
  meta     dump all telemetry records to CSV/JSON
  trim     cut a short .insv piece that keeps both lenses, audio and telemetry
  render   stitch + stabilize a time range into a flat mp4 (one view)
  run      run engine steps from a JSON job file (same format as examples/job.json)
  check    measure a rendered video: sway (roll jitter), tilt, seam, compare with a reference
"""
import argparse
import copy
import json
import os
import shutil
import sys
import time

from . import __version__, ENGINE_SNAPSHOT

DEFAULT_JOB = {
    "stab": {
        "lp_s": 2.0,
        "head_s": 1.0,
        "speed": 0.0,
        "iter": 3,
        "rs_sign": 1
    },
    "seam": {
        "band_deg": 25.0,
        "flow_smooth": 0.3,
        "flow_x_only": "smooth",
        "flow_y_smooth_deg": 1.5,
        "mode": "cut5",
        "feather_deg": 1.0,
        "cut_lam": 0.3,
        "cut_margin_deg": 2.0,
        "core_deg": 4.0,
        "t_sigma_s": 0.25,
        "flow_band_deg": 10.0,
        "color_rows": True,
        "low_mem": True,
        "band_deg_by_seam": {
            "-90": 10.0
        },
        "split_a": 0.5,
        "split_static_a": 0.0,
        "geometry": {
            "swap": "file",
            "win": "file",
            "tp_rot": True
        },
        "color_robust": True,
        "near_px": [
            20.0,
            15.0
        ]
    },
    "enc_q": 23,
    "w": 1920,
    "h": 1080
}
VIEW_PRESETS = {"front": 0.0, "right": 45.0, "left": -45.0, "right-side": 90.0, "left-side": -90.0, "back": 180.0}


MIN_FRAMES = 32  # seam mode cut5 smooths over +-0.5 s (about 15 frames each way); fewer frames break the time smoothing


def _env(args):
    if getattr(args, "limit", None) and args.limit < MIN_FRAMES:
        raise SystemExit(f"--limit must be at least {MIN_FRAMES} frames (seam smoothing window)")
    if getattr(args, "threads", None):
        os.environ["ENG_THREADS"] = str(args.threads)
    if getattr(args, "hw", None):
        os.environ["INSV_HW"] = args.hw
    if getattr(args, "ffmpeg", None):
        os.environ["INSV_FFMPEG"] = args.ffmpeg
    if getattr(args, "limit", None):
        os.environ["ENG_LIMIT"] = str(args.limit)


def _merge(dst, src):
    for k, v in src.items():
        if isinstance(v, dict) and isinstance(dst.get(k), dict):
            _merge(dst[k], v)
        else:
            dst[k] = v
    return dst


def _readout_ms(src):
    from . import meta as M
    ver, recs = M.records(src)
    md = M.pb(next(d for i, f, d in recs if i == 1)) or []
    return next((float(v) for fn, t, v in md if fn == 25), 9.18)


def finalize_job(J):
    """Fill values that depend on the clip and the range (sensor lag windows, readout time)."""
    a, b = float(J["a"]), float(J["b"])
    if b <= a:
        raise SystemExit("--to must be greater than --from")
    J.setdefault("lag_dur", min(10.0, b - a))
    J.setdefault("lag_windows", 4 if b - a >= 40 else (2 if b - a >= 20 else 1))
    J["stab"].setdefault("readout_ms", round(_readout_ms(J["src"]), 3))
    os.makedirs(J["out"], exist_ok=True)
    return J


def run_steps(J, steps, views):
    from . import engine as E
    t0 = time.perf_counter(); timing = {}
    for st in steps:
        t = time.perf_counter()
        if st == "lag":
            if "lag_ms" in J.get("stab", {}):
                print(f"lag: skipped, stab.lag_ms = {J['stab']['lag_ms']} set in the job", flush=True)
            else:
                E.cmd_lag(J)
        elif st == "plan":
            E.cmd_plan(J)
        elif st == "render":
            for v in views:
                E.cmd_render(J, v)
        elif st == "align":
            E.cmd_align(J)
        elif st == "studio":
            for v in views:
                E.cmd_studio(J, v)
        else:
            raise SystemExit("unknown step " + st)
        timing[st] = round(time.perf_counter() - t, 1)
    timing["total"] = round(time.perf_counter() - t0, 1)
    with open(os.path.join(J["out"], "steps_time.json"), "w", encoding="utf-8") as f:
        json.dump(timing, f, indent=1)
    return timing


def cmd_info(args):
    from . import trim as T
    print(json.dumps(T.verify(args.clip), ensure_ascii=False, indent=1, default=str))


def cmd_meta(args):
    from . import meta as M
    sys.argv = ["meta", args.out] + args.clips
    M.main()


def cmd_trim(args):
    _env(args)
    from . import trim as T
    rep = T.trim(args.clip, args.t_from, args.t_to, args.output, anonymize=args.anonymize, audio=not args.no_audio)
    rep["verify"] = T.verify(args.output)
    print(json.dumps(rep, ensure_ascii=False, indent=1, default=str))


def cmd_render(args):
    _env(args)
    J = copy.deepcopy(DEFAULT_JOB)
    if args.job:
        with open(args.job, encoding="utf-8") as f:
            _merge(J, json.load(f))
    out = os.path.abspath(args.output)
    name = "view"
    yaw = VIEW_PRESETS.get(args.view)
    if yaw is None:
        try:
            yaw = float(args.view)
        except ValueError:
            raise SystemExit(f"--view: one of {', '.join(VIEW_PRESETS)} or yaw in degrees")
    J.update({"src": os.path.abspath(args.clip), "a": args.t_from, "b": args.t_to,
              "out": os.path.abspath(args.work or os.path.splitext(out)[0] + "_work")})
    J["views"] = {name: {"yaw": yaw, "pitch": args.pitch, "fov": args.fov, "proj": args.proj}}
    if args.lag_ms is not None:
        J["stab"]["lag_ms"] = args.lag_ms
    if args.speed is not None:
        J["stab"]["speed"] = args.speed
    finalize_job(J)
    if (J["b"] - J["a"]) * 30000 / 1001 < MIN_FRAMES:
        raise SystemExit(f"range too short: at least {MIN_FRAMES / 29.97:.1f} s")
    with open(os.path.join(J["out"], "job.json"), "w", encoding="utf-8") as f:
        json.dump(J, f, ensure_ascii=False, indent=1)
    timing = run_steps(J, ["lag", "plan", "render"], [name])
    shutil.copyfile(os.path.join(J["out"], f"{name}_ours.mp4"), out)
    print(json.dumps({"output": out, "work": J["out"], "seconds": timing}, indent=1), flush=True)


def cmd_run(args):
    _env(args)
    J = copy.deepcopy(DEFAULT_JOB)
    with open(args.job, encoding="utf-8") as f:
        _merge(J, json.load(f))
    base = os.path.dirname(os.path.abspath(args.job))
    for k in ("src", "out"):
        if not os.path.isabs(J[k]):
            J[k] = os.path.normpath(os.path.join(base, J[k]))
    if "studio" in J and not os.path.isabs(J["studio"].get("file", "/")):
        J["studio"]["file"] = os.path.normpath(os.path.join(base, J["studio"]["file"]))
    finalize_job(J)
    views = args.views.split(",") if args.views else list(J["views"])
    print(json.dumps(run_steps(J, args.steps.split(","), views), indent=1), flush=True)


def cmd_check(args):
    _env(args)
    from . import checks as C
    if args.what == "sway":
        r = C.sway(args.target, args.frames, args.fov)
        print("\n".join(C.report_sway(r)))
        C.save(r, args.json)
    elif args.what == "tilt":
        r = C.tilt(args.target, args.frames)
        print(json.dumps(r, indent=1))
        print(C.verdict("tilt |median|, deg", r.get("tilt_abs_median_deg"), C.NORMS["tilt_abs_median_deg"]))
        C.save(r, args.json)
    elif args.what == "seam":
        r = C.seam(args.target, args.view)
        ref = C.SEAM_REFERENCE
        for c, v in r.items():
            i = 0 if c == "+90" else 1
            print(f"seam {c}: " + "; ".join(f"{k} {v[k]} (v8 reference {ref[k][i]})" for k in ("seam_flow_median_px", "seam_shift_px", "seam_jump_deg")))
        C.save(r, args.json)
    elif args.what == "compare":
        if not args.reference:
            raise SystemExit("check compare needs --reference video")
        r = C.compare(args.target, args.reference, args.frames, args.fov)
        print(json.dumps(r, indent=1))
        C.save(r, args.json)


def build_parser():
    p = argparse.ArgumentParser(prog="insv-stabilize", description="Stitch and stabilize Insta360 X5 360 video (.insv) into a flat video using the camera gyro.")
    p.add_argument("--version", action="version", version=f"%(prog)s {__version__} (engine {ENGINE_SNAPSHOT})")
    sub = p.add_subparsers(dest="cmd", required=True)

    def common(s):
        s.add_argument("--threads", type=int, help="CPU threads for OpenCV/numpy/ffmpeg (default 3)")
        s.add_argument("--hw", choices=["cpu", "qsv"], help="decoder/encoder: cpu (default, software) or qsv (Intel Quick Sync)")
        s.add_argument("--ffmpeg", help="path to ffmpeg (default: INSV_FFMPEG or ffmpeg from PATH)")

    s = sub.add_parser("info", help="telemetry summary of a .insv file"); s.add_argument("clip"); s.set_defaults(fn=cmd_info)
    s = sub.add_parser("meta", help="dump telemetry to CSV/JSON"); s.add_argument("out"); s.add_argument("clips", nargs="+"); s.set_defaults(fn=cmd_meta)

    s = sub.add_parser("trim", help="cut a piece of .insv keeping telemetry")
    s.add_argument("clip"); s.add_argument("--from", dest="t_from", type=float, required=True, help="start, s (moved back to the keyframe)")
    s.add_argument("--to", dest="t_to", type=float, required=True, help="end, s"); s.add_argument("-o", "--output", required=True)
    s.add_argument("--anonymize", action="store_true", help="replace the camera serial number with X"); s.add_argument("--no-audio", action="store_true", help="drop the audio track"); common(s); s.set_defaults(fn=cmd_trim)

    s = sub.add_parser("render", help="stitch + stabilize a range into a flat mp4")
    s.add_argument("clip"); s.add_argument("--from", dest="t_from", type=float, required=True, help="start, s from the start of the clip")
    s.add_argument("--to", dest="t_to", type=float, required=True, help="end, s")
    s.add_argument("--view", default="front", help=f"{', '.join(VIEW_PRESETS)} or yaw in degrees (+ right of the direction of travel)")
    s.add_argument("--pitch", type=float, default=0.0, help="view pitch, deg (+ up)")
    s.add_argument("--fov", type=float, default=150.0, help="horizontal field of view, deg")
    s.add_argument("--proj", choices=["pannini", "rect"], default="pannini")
    s.add_argument("--job", help="JSON with engine parameters (stab, seam, enc_q, w, h) merged over the defaults")
    s.add_argument("--work", help="work folder (default: <output>_work)")
    s.add_argument("--lag-ms", type=float, help="sensor time lag, ms (skip the measurement)")
    s.add_argument("--speed", type=float, help="travel speed, m/s, for the centripetal correction of the horizon on turns")
    s.add_argument("--limit", type=int, help="render only the first N output frames")
    s.add_argument("-o", "--output", required=True); common(s); s.set_defaults(fn=cmd_render)

    s = sub.add_parser("run", help="run engine steps from a job JSON")
    s.add_argument("job"); s.add_argument("--steps", default="lag,plan,render", help="comma list of lag,plan,render,align,studio")
    s.add_argument("--views", help="comma list of view names from the job (default: all)")
    s.add_argument("--limit", type=int, help="render only the first N output frames"); common(s); s.set_defaults(fn=cmd_run)

    s = sub.add_parser("check", help="measure a rendered video or a render work folder")
    s.add_argument("what", choices=["sway", "tilt", "seam", "compare"])
    s.add_argument("target", help="video (sway, tilt, compare) or work folder (seam)")
    s.add_argument("--reference", help="reference video of the same view (compare)")
    s.add_argument("--view", default="view", help="view name in the work folder (seam)")
    s.add_argument("--frames", type=int, default=0, help="only the first N frames")
    s.add_argument("--fov", type=float, default=150.0, help="view width, deg, to convert px to deg")
    s.add_argument("--json", help="write full numbers to this file"); common(s); s.set_defaults(fn=cmd_check)
    return p


def main(argv=None):
    args = build_parser().parse_args(argv)
    args.fn(args)


if __name__ == "__main__":
    main()
