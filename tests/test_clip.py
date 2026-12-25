"""Heavy test on the real X5 test clip (10 s, about 200 MB, GitHub Releases). Skipped unless the clip is present.

Get the clip:  python tests/fetch_test_clip.py   (or set INSV_TEST_CLIP=/path/to/x5_test_10s.insv)
Run:           pytest -m heavy
The render step takes minutes of CPU: run it on a desktop or a machine with cooling, not on a fanless laptop.
"""
import json
import os

import pytest

from insv_stabilize import trim as T

CLIP = os.environ.get("INSV_TEST_CLIP") or os.path.join(os.path.dirname(__file__), "data", "x5_test_10s.insv")
have = pytest.mark.skipif(not os.path.exists(CLIP), reason="test clip not downloaded (tests/fetch_test_clip.py)")


@have
def test_clip_telemetry():
    v = T.verify(CLIP)
    assert v["lens_calibration_field54"]
    assert v["gyro_hz"] and 990 < v["gyro_hz"] < 1010
    assert v["gyro_span_s"][0] <= 0 and v["gyro_span_s"][1] >= 10
    assert 0.9 < v["acc_median_g"] < 1.2
    assert v["exposure_rows"] >= 600
    vids = [s for s in v["streams"] if s["codec_type"] == "video"]
    assert len(vids) == 2 and all(int(s["nb_read_packets"]) == 600 for s in vids)


@have
@pytest.mark.heavy
def test_clip_plan_and_short_render(tmp_path):
    from insv_stabilize import cli, checks
    out = tmp_path / "right.mp4"
    cli.main(["render", CLIP, "--from", "0.8", "--to", "8.8", "--view", "right", "--fov", "150", "--speed", "2.0", "--limit", "60", "-o", str(out)])
    work = str(out).replace(".mp4", "_work")
    plan = json.load(open(os.path.join(work, "plan.json"), encoding="utf-8"))
    lag = json.load(open(os.path.join(work, "lag.json"), encoding="utf-8"))
    assert -70 < lag["lag_ms"] < -35                       # X5: gyro about 50 ms ahead of the frames
    assert plan["tilt_fix_deg"]["max"] < 20                # development minute: max 13.5 deg
    r = checks.sway(str(out))
    assert r["roll_jumps_gt1"] == 0
