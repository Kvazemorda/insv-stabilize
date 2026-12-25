# Notes for coding agents

Russian version: [AGENTS.ru.md](AGENTS.ru.md). Skill file for agent runtimes that load skills: [skills/insv-stabilize/SKILL.md](skills/insv-stabilize/SKILL.md). Full editing workflow with an agent (card to published video): [docs/agent-workflow.md](docs/agent-workflow.md).

## Layout

| Path | What |
|---|---|
| `src/insv_stabilize/cli.py` | command line, default job (`DEFAULT_JOB`), view presets |
| `src/insv_stabilize/engine.py` | the engine: lag, plan, render, align, studio steps (comments in Russian) |
| `src/insv_stabilize/meta.py` | Insta360 trailer parser (records, protobuf without schema, gyro, exposure, GPS) |
| `src/insv_stabilize/lens.py` | lens model: factory calibration (field 54), Mei omnidirectional projection, view projections |
| `src/insv_stabilize/trim.py` | cut `.insv` with the trailer rebuilt; `verify()` reads a clip back |
| `src/insv_stabilize/checks.py` | measurements and norms (`NORMS`) |
| `src/insv_stabilize/_ff.py` | ffmpeg path and cpu/qsv rewriting of ffmpeg command lines |
| `tests/test_offline.py` | light tests, no video (seconds) |
| `tests/test_clip.py` | tests on the real test clip; `-m heavy` runs the engine (minutes) |

## Commands

```bash
python -m pip install -e ".[test]"
python -m pytest -q                      # light tests only, heavy ones skip without the clip
python tests/fetch_test_clip.py          # 200 MB from GitHub Releases
python -m pytest -q -m heavy             # engine on 60 frames of the test clip
insv-stabilize render CLIP --from A --to B --view right --fov 150 -o out.mp4 [--hw qsv] [--threads 3] [--limit N]
insv-stabilize run examples/job.json --steps lag,plan,render --views right
insv-stabilize check sway out.mp4 ; insv-stabilize check seam out_work ; insv-stabilize check tilt out.mp4
```

Heavy work (render, `-m heavy`) belongs on a desktop or a build machine. Keep `--threads` at 3 or less on laptops; a full minute of one view is 0.6-2.8 s per output frame on a 2017 i5 with Quick Sync.

## Numbers to look at after a change

Measure on the same clip and the same view before and after, and compare. Reference values from the development minute (view 45 deg right, Pannini 150 deg):

| Number | Where | Good | Bad sign |
|---|---|---|---|
| gyro lag `lag_ms`, correlation `corr` | `out_work/lag.json` | -48...-55 ms on X5, abs(corr) > 0.95 | lag near -67 ms: first frame duplicated (missing `-fps_mode passthrough`); lag near 0: sync failed |
| roll jitter `roll_std_deg` | `check sway` | <= 0.07 deg per frame (engine v8 about 0.054, Studio 0.071) | grows after a change: horizon follows steps or the seam moves the background |
| roll jumps > 1 deg `roll_jumps_gt1` | `check sway` | 0 | any: a frame where orientation or the seam jumped |
| seam mismatch on the distant background | development probe, not in `check seam` | < 1 px (v7-v8: 0.3) | 15-20 px: lens order or sensor window read wrong (see mistake 9) |
| `seam_flow_median_px`, `seam_shift_px`, `seam_jump_deg` | `check seam` | no norm, compare before/after; v8 minute right/left: 3.5/4.2 px, 1.65/3.1 px, 0.11/0.12 deg | median flow of tens of px: geometry broken (v6 had 24/55 px) |
| horizon correction `tilt_fix_deg` (gyro-only vertical against averaged gravity) | `out_work/plan.json` | development minute: median 10.6, max 13.5 deg | several times more: wrong gyro bias or axes |

Change one thing at a time and keep the before/after numbers next to the change in the commit message.

## Shooting advice for users

When a user asks why a seam is visible: near objects on the seam are parallax, not a bug. Advise one lens forward and the other at the filmed person, and near objects at least 0.6-0.8 m from the seam (+-90 deg from the lens axes).

## Mistakes that already happened

1. Reading frames with ffmpeg without `-fps_mode passthrough`: ffmpeg duplicates the first frame when it starts later than the seek point by more than half a frame, every frame shifts by one and the gyro lag comes out 16.7 ms wrong (-66.8 instead of -50.8 ms). Every rawvideo read in this repo passes `-fps_mode passthrough`; keep it in new code.
2. Gyro lag set to 0. On the X5 the gyro runs about 51 ms ahead of the frames; with 0 the horizon rocks in time with the steps (2-7 deg error at 46-140 deg/s). The `lag` step measures it on every clip.
3. Horizon from a complementary filter that trusts the accelerometer at 0.5-1.5 g: pole plants pull the vertical. The engine averages gravity in world axes over a window forward and backward instead.
4. Cutting a test piece with `ffmpeg -c copy`: the Insta360 trailer is lost. `trim` rebuilds it; start must be exactly on a keyframe, otherwise an edit list hides the first frame or the video shifts against the audio.
5. Sensor timestamps are unsigned and the sensor starts before the first frame: subtract in a signed type (`int64`).
6. Lens order in `.insv` is the reverse of the `.lrv` proxy.
7. Seam flow smoothed only in place: the stitch line jumped every frame and dragged the background behind a person near the seam. Current code keeps the constant lens difference fixed over the range and smooths the rest over +-0.5 s.
8. Measuring tilt on the whole frame: ski poles and people at the bottom give false lines. Measure on the top 60 % of the frame.
9. Lens calibration read naively: on the X5 the video tracks are stored in reverse order (metadata field 80 = 1), the calibration is given for a 5376x5376 sensor window while the picture is cropped from 5312x5312 (field 27), and the relative rotation of the two lenses has its own formula. Each of these gave 7-29 px of mismatch at the seam. `seam.geometry` = `{"swap": "file", "win": "file", "tp_rot": true}` reads all three from the file, following telemetry-parser.
10. Colour matching computed on all rows of the seam strip: a hat 20-40 cm from the camera pulled the brightness of whole rows by up to 29 % and tinted them blue. v8 matches colour only on points where both lenses agree and limits the correction to +-6 % brightness and +-3 colour levels.

## Rules for changes

- The X5 axis mapping (`engine.AXES`) and lens order (`engine.STITCH`) were checked on real footage; do not change them without a before/after check on video.
- New ffmpeg calls go through `engine.subprocess` / `_ff` so that `--hw cpu|qsv` keeps working.
- Do not commit media, renders or `*_work` folders; the test clip lives in Releases.
- Only the X5 in 360 mode is tested. If you add another camera, gate it on the model string in metadata field 2 and add its own test clip.
