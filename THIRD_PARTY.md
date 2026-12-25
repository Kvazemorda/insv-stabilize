# Third-party code, formats and data

| What | How it is used here | License | Source |
|---|---|---|---|
| telemetry-parser by AdrianEddy | Description of the Insta360 trailer format (footer, record layout, offsets table, record ids). `insv_stabilize/meta.py` is an independent Python implementation written from the format description. | MIT OR Apache-2.0 | https://github.com/AdrianEddy/telemetry-parser (see `Cargo.toml`, `LICENSE-MIT`, `LICENSE-APACHE`) |
| telemetry-parser, `src/insta360/rig.rs` at commit b39b32a | Three pieces of lens geometry were carried over into `insv_stabilize/engine.py` (`_tpV`, `_one_geo`, `resolve_geo`): the video track order (metadata field 80), the sensor window crop (field 27, calibration on 5376x5376, picture cropped from 5312x5312) and the formula of the relative rotation of the two lenses (V = Ry(pitch + 90)·Rz(yaw)·Rx(roll), relative rotation V_b·V_a^-1). Re-implemented in Python with numpy following that file. Copyright (c) 2022 AdrianEddy, used under the MIT license (the project is dual licensed MIT OR Apache-2.0). | MIT OR Apache-2.0 | https://github.com/AdrianEddy/telemetry-parser/blob/b39b32a/src/insta360/rig.rs |
| NumPy | runtime dependency, installed from PyPI, not bundled | BSD-3-Clause (plus bundled parts under 0BSD, MIT, Zlib, CC0-1.0) | https://pypi.org/project/numpy/ |
| OpenCV (opencv-python-headless) | runtime dependency, installed from PyPI, not bundled | OpenCV: Apache-2.0; packaging scripts: MIT | https://github.com/opencv/opencv , https://github.com/opencv/opencv-python |
| FFmpeg | external program called through the command line, not bundled and not linked | LGPL-2.1-or-later; builds with GPL parts (for example libx264) are GPL | https://ffmpeg.org/legal.html |
| pytest | test dependency only | MIT | https://pypi.org/project/pytest/ |
| Test clip `x5_test_10s.insv` (GitHub Releases) | 10 s cut from the author's own Insta360 X5 recording, camera serial number replaced with `X`, no audio track | CC BY 4.0 | this repository, Releases |

The Insta360 file layout and lens model are facts about the format; the X5 sensor axis mapping and the engine itself are original work of this repository.
