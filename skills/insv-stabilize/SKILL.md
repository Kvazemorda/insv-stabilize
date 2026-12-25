---
name: insv-stabilize
description: Turn Insta360 X5 360 recordings (.insv) into stabilized flat video with a level horizon using the camera gyro, cut test pieces that keep telemetry, and measure horizon, roll jitter and seam quality. Use when the user has an X5 .insv file and wants a flat view, wants to check or compare stabilization, or needs a short .insv cut with gyro data.
---

# insv-stabilize

Command line tool `insv-stabilize` (Python package `insv_stabilize`). Install: `python -m pip install -e .` in the repository, ffmpeg must be in PATH or in `INSV_FFMPEG`.

## When to use

- an Insta360 X5 `.insv` (360 mode) must become an ordinary video looking in a chosen direction;
- the result must be measured: horizon, frame-to-frame roll jitter, seam stability, comparison with an Insta360 Studio export;
- a short `.insv` piece with gyro, exposure and lens calibration is needed for a test or a bug report.

Not for other cameras, single-lens mode or `.insp` photos.

## Steps

1. Check the file: `insv-stabilize info clip.insv`. Expect `gyro_hz` about 1000, `lens_calibration_field54: true`, two video streams. If gyro or calibration is missing the file was cut with plain ffmpeg; get the original.
2. Short test first: `insv-stabilize render clip.insv --from A --to A+8 --view right --fov 150 -o test.mp4 --limit 60`. Use `--hw qsv` on Intel PCs. Keep `--threads` at 3 or less; on a laptop without a fan do not run renders at all, use a desktop.
3. Read `test_work/lag.json`: `lag_ms` between -48 and -55 ms with abs(`corr`) > 0.95 on the X5. Otherwise stop and report (see Errors).
4. Full range: same command without `--limit`. Time: 0.6-2.8 s per output frame on a 2017 i5 with Quick Sync, plan for it.
5. Measure: `insv-stabilize check sway out.mp4`, `insv-stabilize check seam out_work`, if a reference exists `insv-stabilize check compare out.mp4 --reference ref.mp4`.
6. Report the numbers with their norms (below) and the paths of the output files.

## Norms

| Number | Norm | Reference |
|---|---|---|
| roll jitter `roll_std_deg` | <= 0.07 deg per frame | engine v8 about 0.054, Studio 0.071 |
| roll jumps > 1 deg | 0 frames | 0 of 898 |
| `check seam` numbers | no norm: compare before/after on the same clip | v8 minute, right/left seam: median flow 3.5/4.2 px, shift 1.65/3.1 px, line jump 0.11/0.12 deg per frame; tens of px of median flow means broken lens geometry |

Shooting advice to pass on to the user: point one lens forward and the other at the person you film, so people are not on the seam (+-90 deg from the lens axes); keep near objects (people, poles, hands, the camera stick) at least 0.6-0.8 m from the seam.

Numbers come from one 60 s ski clip; compare before/after on the same clip rather than across clips.

## Errors and what they mean

- `lag_ms` near -67 ms: frames shifted by one, an ffmpeg read without `-fps_mode passthrough`. Every frame read must pass it.
- `lag_ms` near 0 or `corr` below 0.9: sync failed (static camera, too short range, dark video). Set `--lag-ms -51` for the X5 and say so in the report.
- horizon rocks in time with steps: wrong lag (see above) or `stab.lp_s` too small.
- `no Insta360 trailer`: the file was cut with `ffmpeg -c copy`. Cut with `insv-stabilize trim clip.insv --from A --to B -o cut.insv`.
- first frame missing or audio off by a frame after a cut: the cut did not start on a keyframe; `trim` handles it, plain ffmpeg does not.

## Cut a piece for a test or a bug report

`insv-stabilize trim clip.insv --from A --to B -o cut.insv --anonymize [--no-audio]` keeps both lenses, audio (dropped with `--no-audio`), gyro +-12 s around the range, exposure and calibration; `--anonymize` replaces the camera serial number. It prints a check: packet counts, gyro span, calibration present.
