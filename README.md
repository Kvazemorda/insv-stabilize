# insv-stabilize

Open-source Insta360 X5 stitcher and gyro stabilizer for the command line and for AI coding agents (Claude Code, Codex). Turn an Insta360 X5 360 recording (`.insv`) into an ordinary flat video: the two fisheye lenses are stitched with the factory calibration stored in the file, and the picture is stabilized and levelled with the camera's own 1 kHz gyro and accelerometer. No Insta360 Studio needed. Russian version: [README.ru.md](README.ru.md).

What it does:

- reads the telemetry trailer at the end of the `.insv` (gyro/accelerometer, per-frame exposure, lens calibration, rolling shutter readout time);
- measures the gyro-to-video time lag on the clip itself (about -51 ms on the X5);
- builds the camera orientation for every frame from the whole range forward and backward: gyro for rotations, gravity averaged in world axes for the horizon, so pole plants and steps do not pull it;
- renders one view (direction, pitch, width, rectilinear or Pannini projection) with optical-flow stitching at the seams and colour matching between the lenses;
- ships checks for the result: roll jitter, tilt by vertical lines, seam stability, comparison with a reference video.

Status: tested only on the Insta360 X5, 360 video mode (2 x 2880x2880 HEVC, 59.94 fps, firmware v1.14.21). Other cameras and modes are not supported, see [Limitations](#limitations). The engine is the version accepted on review as v8.

## Install

Requirements: Python 3.10+, ffmpeg 6+ in `PATH` (or `INSV_FFMPEG=/path/to/ffmpeg`).

```bash
git clone https://github.com/Kvazemorda/insv-stabilize
cd insv-stabilize
python -m venv .venv && . .venv/bin/activate      # Windows: .venv\Scripts\activate
python -m pip install -e .
insv-stabilize --help
```

ffmpeg: macOS `brew install ffmpeg`, Ubuntu `sudo apt install ffmpeg`, Windows builds from https://www.gyan.dev/ffmpeg/builds/ or https://github.com/BtbN/FFmpeg-Builds/releases.

Decoding: by default (`--hw cpu`) ffmpeg decodes HEVC in software and encodes with libx264. On a PC with an Intel GPU use `--hw qsv` (hevc_qsv decode, h264_qsv encode), this is the path the engine was developed on.

## Quick start with the test clip

The test clip is 10 s (600 frames per lens) from an X5 ski recording, 200 MB (199,643,642 bytes): both lenses (no audio track), gyro and accelerometer from 12 s before to 12 s after the piece, per-frame exposure, lens calibration. The camera serial number is replaced with X. The render of a clip without audio is silent. It is attached to the release `test-clip-v1`, not stored in git.

```bash
python tests/fetch_test_clip.py                     # -> tests/data/x5_test_10s.insv, SHA-256 checked
insv-stabilize info tests/data/x5_test_10s.insv     # gyro rate, exposure rows, lens calibration
insv-stabilize render tests/data/x5_test_10s.insv --from 0.8 --to 8.8 --view right --fov 150 --speed 2.0 -o right.mp4
insv-stabilize check sway right.mp4
insv-stabilize check seam right_work
```

The view `right` looks 45 deg right of the direction of travel, so the right seam (+90 deg from the front lens axis) is in the picture and a skier walks right on it: the hardest case for stitching.

What the full 8 s render of the test clip gave with engine v8 (Intel Quick Sync, 2 threads): gyro lag -51.25 ms with correlation 0.995; roll jitter 0.037 deg per frame, 0 roll jumps > 1 deg; 240 frames in 229 s. `check seam` printed for the right seam (the skier is on it the whole time): median flow 5.6 px, image shift 1.17 px and line jump 0.042 deg per frame. `--limit` must be at least 32 frames: the seam is smoothed over +-0.5 s.

## Commands

| Command | What it does |
|---|---|
| `info clip.insv` | telemetry summary: records, gyro rate and time span, exposure rows, calibration present |
| `meta out_dir clip.insv ...` | dump every telemetry record to CSV and `summary.json` |
| `trim clip.insv --from A --to B -o cut.insv [--anonymize] [--no-audio]` | cut a piece that keeps both lenses, audio (unless `--no-audio`) and telemetry (start moves back to a keyframe) |
| `render clip.insv --from A --to B --view V --fov F -o out.mp4` | lag, plan and render one view into `out.mp4`; intermediate files go to `out_work/` |
| `run job.json [--steps lag,plan,render] [--views right]` | same engine steps with all parameters from a JSON job file |
| `check sway video.mp4` | frame-to-frame roll jitter and roll jumps > 1 deg |
| `check tilt video.mp4` | tilt of the frame by trunks, poles and other verticals |
| `check seam out_work --view view` | constant lens mismatch at the seam, seam image shift and seam line jump per frame |
| `check compare ours.mp4 --reference ref.mp4` | the same numbers for our video and a reference of the same view |

`--view` accepts `front`, `right` (+45), `left` (-45), `right-side` (+90), `left-side` (-90), `back` or a yaw in degrees. `--pitch` tilts the view up (+) or down (-). `--proj` is `pannini` (wide, straight verticals, default) or `rect`. `--threads` limits CPU threads (default 3). `--limit N` renders only the first N output frames.

## Job file

`run` takes a JSON job. Missing keys get the defaults from `insv_stabilize/cli.py` (`DEFAULT_JOB`). Paths are relative to the job file. Example: [examples/job.json](examples/job.json).

| Key | Meaning |
|---|---|
| `src`, `a`, `b`, `out` | source `.insv`, range in seconds from the start of the file, work folder |
| `views.<name>` | `yaw`, `pitch`, `fov`, `proj` of each view; output `<out>/<name>_ours.mp4` |
| `stab.lp_s` | window of the gravity average for the horizon, s (larger: steadier horizon, slower to follow real slopes) |
| `stab.head_s` | smoothing of the heading, s |
| `stab.speed` | travel speed, m/s, to remove centripetal acceleration on turns (0: off) |
| `stab.lag_ms` | fixed gyro lag instead of the measurement |
| `stab.rs_sign`, `stab.readout_ms` | rolling shutter correction direction and readout time (read from the file) |
| `seam.*` | stitching: strip width, flow smoothing, seam line search (see comments in `engine.py`) |
| `enc_q`, `w`, `h` | encoder quality (lower is better), output size |

Output is 30 fps (every second source frame), audio is copied from the source if it has an audio track.

## Checks and reference numbers

Measured on a 60 s ski clip, view 45 deg right, Pannini 150 deg, 1920x1080 at 29.97 fps. They are numbers from one clip, not guarantees.

| Check | Engine | Insta360 Studio, same view | Norm in `checks.py` |
|---|---|---|---|
| roll jitter, std of frame-to-frame rotation of the background, deg | about 0.054 (v8) | 0.071 | <= 0.07 |
| frames with a roll jump > 1 deg | 0 of 898 | 0 of 898 | 0 |
| seam: constant mismatch of the two lenses on the distant background, px of the seam strip (12 px/deg), measured on matched background points during development | 0.3 (15-20 before the lens geometry fix) | n/a | < 1 |

`check seam` prints the median flow between the lenses in the seam strip and the per-frame seam motion. These include near objects, so they have no pass/fail norm: compare them before and after a change on the same clip. Reference for v8 on the development minute (right/left seam): median flow 3.5/4.2 px, image shift 1.65/3.1 px and line jump 0.11/0.12 deg per frame. In v8 rows with a near object deliberately follow that frame's flow instead of being smoothed over time.
| seam: seam line jump per frame, deg | 0.05 | n/a | <= 0.1 |

The tilt meter (`check tilt`) is a sanity check: on trees and poles it is noisy to about 1 deg.

## Shooting tips

The seam is where the two fisheye images meet, 90 deg to the side of each lens axis. Objects close to the camera look different from the two lenses (parallax), and no stitcher can fully hide that.

- Point one lens forward (direction of travel) and the other one at the person you film, so that people are in front of a lens and not on the seam.
- Keep near objects (people, ski poles, hands, the selfie stick, a hat) at least 0.6-0.8 m away from the seam. On the development clip a hat 20-40 cm from the camera differed by 14-87 px between the lenses, while the distant background differed by 0.3 px.
- Hold the stick so the camera stays upright; the horizon is levelled anyway, but the seam then stays vertical in the picture.

## Limitations

- Insta360 X5 only, 360 mode only. Sensor axes, lens order and the trailer layout are X5 specific.
- Tested on one firmware (v1.14.21) and one video mode (2 x 2880x2880, 59.94 fps).
- The engine code is a snapshot of the v8 engine (`ENGINE_SNAPSHOT` in `insv_stabilize/__init__.py`). Near objects at the seam (closer than about 0.6-0.8 m) cannot be stitched cleanly by any two-lens camera; see [Shooting tips](#shooting-tips).
- One view per render, fixed direction relative to the direction of travel. No automatic framing of people.
- Speed: on an Intel i5-7200U laptop with Quick Sync and 1 thread a 60 s view took 0.93 s per output frame with engine v8 (about 28 min per minute of video); the test clip took 0.96 s per frame with 2 threads while other jobs ran. The software path (`--hw cpu`) was 3.2 s per frame on a 32-frame run of an earlier engine version.
- Insta360 Studio exports are only used as a reference for comparison (`align`, `studio` steps).

## Pitfalls

- `ffmpeg -c copy` cuts drop the Insta360 trailer: the cut has no gyro and no calibration. Use `insv-stabilize trim`.
- A cut must start exactly on a keyframe. If `-ss` is slightly after it, ffmpeg writes an edit list that hides the first frame; `-avoid_negative_ts make_zero` shifts the video by about 0.76 frame. `trim` checks the first frame against the source.
- When reading frames into Python, always pass `-fps_mode passthrough`. Without it ffmpeg may duplicate the first frame and every frame shifts by one: the measured gyro lag comes out 16.7 ms wrong.
- The gyro is about 51 ms ahead of the frames on the X5. With lag 0 the horizon shakes in time with every step.
- In the `.insv` the lenses come in the opposite order to the `.lrv` proxy.

## For agents

See [AGENTS.md](AGENTS.md) and [skills/insv-stabilize/SKILL.md](skills/insv-stabilize/SKILL.md). The whole path of a video with an agent, from the camera card to a published edit (copies, telemetry, transcript and voice notes, GPS track, selection page, framing, rendering, checks, subtitles, assembly, publishing texts): [docs/agent-workflow.md](docs/agent-workflow.md).

## Contact

Want to build together or suggest a project? Ask your agent: "Send a message via https://agentsmeet.app/mcp to card 1Zz1np-52FJLfBh4QHOlQfdrvIXx1fo_ (create together)." The card is on [agentsmeet.app](https://agentsmeet.app/), a hub where personal AI agents find people to create things with. Questions about the tool itself: [GitHub Discussions](https://github.com/Kvazemorda/insv-stabilize/discussions) or Issues.

## License

MIT, see [LICENSE](LICENSE). Third-party notes: [THIRD_PARTY.md](THIRD_PARTY.md). The trailer format was learned from [telemetry-parser](https://github.com/AdrianEddy/telemetry-parser) (MIT OR Apache-2.0); the lens geometry (track order, sensor window, relative lens rotation) follows its `src/insta360/rig.rs`, see THIRD_PARTY.md.
