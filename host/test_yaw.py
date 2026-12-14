"""yaw.py's frame, the config's 'yaw' section, and moon_yaw driving controller_final."""

import json

import pytest

import moon_yaw
from config import Config, ConfigError, TEMPLATE
from link import ActuatorError
from yaw import (DEFAULT_LIMIT_DEG, TRAVEL_HALF_DEG, YawFrame, YawFrameError,
                 make_frame, wrap180)


# ---------------------------------------------------------------------------
#  The frame
# ---------------------------------------------------------------------------

@pytest.mark.parametrize("a, want", [
    (0, 0), (179.5, 179.5), (180, -180), (-180, -180), (190, -170),
    (-190, 170), (360, 0), (725, 5),
])
def test_wrap180(a, want):
    assert wrap180(a) == pytest.approx(want)


def test_clockwise_frame():
    f = YawFrame(zero_azimuth_deg=200.0, direction=+1)
    assert f.encoder_for_azimuth(210.0) == pytest.approx(10.0)
    assert f.encoder_for_azimuth(190.0) == pytest.approx(-10.0)


def test_anticlockwise_frame_flips_the_sign():
    f = YawFrame(zero_azimuth_deg=200.0, direction=-1)
    assert f.encoder_for_azimuth(210.0) == pytest.approx(-10.0)


def test_frame_crosses_north_the_short_way():
    # A dish facing 355 deg is 10 deg from one facing 5 deg, not 350.
    f = YawFrame(zero_azimuth_deg=355.0, direction=+1)
    assert f.encoder_for_azimuth(5.0) == pytest.approx(10.0)
    assert f.azimuth_for_encoder(10.0) == pytest.approx(5.0)


@pytest.mark.parametrize("direction", [1, -1])
@pytest.mark.parametrize("enc", [-50.0, -3.25, 0.0, 12.5, 50.0])
def test_round_trip(direction, enc):
    f = YawFrame(zero_azimuth_deg=213.4, direction=direction)
    assert f.encoder_for_azimuth(f.azimuth_for_encoder(enc)) == pytest.approx(enc)


def test_clamp_and_reach():
    f = YawFrame(zero_azimuth_deg=0.0, direction=1, limit_deg=20.0)
    assert f.reachable(19.9) and not f.reachable(-20.1)
    assert f.clamp(25.0) == (20.0, True)
    assert f.clamp(-25.0) == (-20.0, True)
    assert f.clamp(5.0) == (5.0, False)


@pytest.mark.parametrize("kw", [
    {"direction": 0}, {"direction": 2},
    {"direction": 1, "limit_deg": 0.0},
    {"direction": 1, "limit_deg": TRAVEL_HALF_DEG + 1},
    {"direction": 1, "zero_azimuth_deg": float("nan")},
])
def test_frame_rejects_nonsense(kw):
    args = {"zero_azimuth_deg": 0.0, **kw}
    with pytest.raises(YawFrameError):
        YawFrame(**args)


def test_make_frame_needs_both_facts():
    with pytest.raises(YawFrameError, match="direction"):
        make_frame({"zero_azimuth_deg": 200.0, "direction": None})
    with pytest.raises(YawFrameError, match="direction"):
        make_frame({"zero_azimuth_deg": 200.0, "direction": "1"})
    f = make_frame({"zero_azimuth_deg": 200, "direction": -1})
    assert f.limit_deg == DEFAULT_LIMIT_DEG and f.direction == -1


# ---------------------------------------------------------------------------
#  Config
# ---------------------------------------------------------------------------

def _config(tmp_path, yaw=None, **site):
    data = json.loads(json.dumps(TEMPLATE))
    data["site"].update(latitude_deg=37.77, longitude_deg=-122.42, **site)
    if yaw is None:
        del data["yaw"]
    else:
        data["yaw"].update(yaw)
    path = tmp_path / "config.json"
    path.write_text(json.dumps(data))
    return Config.load(path)


def test_old_config_gets_a_blank_yaw_section(tmp_path):
    cfg = _config(tmp_path)
    with pytest.raises(ConfigError, match="added a blank 'yaw' section"):
        cfg.yaw_frame()
    on_disk = json.loads(cfg.path.read_text())
    assert on_disk["yaw"]["zero_azimuth_deg"] is None
    # ...and asking again now names what is missing, without rewriting it.
    with pytest.raises(ConfigError, match="zero_azimuth_deg, direction"):
        Config.load(cfg.path).yaw_frame()


def test_trim_deg_round_trips(tmp_path):
    cfg = _config(tmp_path, yaw={"zero_azimuth_deg": 200.0, "direction": 1})
    cfg.trim_deg = 1.23456
    cfg.nudge_deg = 0.01
    cfg.save()
    again = Config.load(cfg.path)
    assert again.trim_deg == pytest.approx(1.235)
    assert again.nudge_deg == pytest.approx(0.05)     # floored


# ---------------------------------------------------------------------------
#  moon_yaw against a fake controller_final
# ---------------------------------------------------------------------------

class FakeController:
    """
    Stands in for ActuatorLink with controller_v1 behind it: absolute
    degrees, moves that land exactly, a 'c y' that takes a few polls.
    """

    def __init__(self, pos=0.0, fault=None, kill=False, encoder_ok=True):
        self.pos = pos
        self.state = "FAULT" if fault else "IDLE"
        self.fault = fault
        self.kill = kill
        self.encoder_ok = encoder_ok
        self.sent = []
        self._calib_polls = 0

    def status(self):
        if self.state == "CALIB":
            self._calib_polls += 1
            if self._calib_polls > 3:
                self.state, self.pos = "IDLE", 0.0
        return {"state": self.state, "pos": self.pos, "unit": "deg",
                "fault": self.fault, "kill": self.kill,
                "encoder_ok": self.encoder_ok, "travel": None, "homed": False}

    def wait_idle(self, timeout=0, on_progress=None):
        while self.state != "IDLE":
            st = self.status()
            if on_progress:
                on_progress(st)
        return self.status()

    def clear_fault(self):
        self.sent.append("k")
        if not self.kill:
            self.fault, self.state = None, "IDLE"

    def calibrate_travel(self):
        self.sent.append("c y")
        self.state = "CALIB"

    def move_to_deg(self, deg):
        self.sent.append(f"g {deg:.3f}")
        self.pos = deg

    def move_to(self, counts):
        raise AssertionError("controller_final must be sent degrees")

    def home(self):
        raise AssertionError("controller_final has no homing")


@pytest.fixture
def cfg(tmp_path):
    # From San Francisco GOES-18 is at about 206 deg true; put encoder 0 at
    # 200 so the target is a few degrees positive.
    return _config(tmp_path, yaw={"zero_azimuth_deg": 200.0, "direction": 1,
                                  "trim_deg": 0.5})


def test_auto_cycle_sends_degrees_and_no_homing(cfg, capsys):
    link = FakeController(pos=-3.0)
    axis = moon_yaw.make_axis(cfg, "deg")
    computed = moon_yaw.run_auto_cycle(link, cfg, axis)

    az, _ = moon_yaw.satellite_azimuth(cfg)
    assert computed == pytest.approx(az - 200.0)
    assert 3.0 < computed < 9.0
    assert link.sent == [f"g {computed + 0.5:.3f}"]
    assert "arrived" in capsys.readouterr().out


def test_auto_cycle_clamps_an_unreachable_target(tmp_path, capsys):
    cfg = _config(tmp_path, yaw={"zero_azimuth_deg": 100.0, "direction": 1,
                                 "limit_deg": 30.0})
    link = FakeController()
    moon_yaw.run_auto_cycle(link, cfg, moon_yaw.make_axis(cfg, "deg"))
    assert link.sent == ["g 30.000"]
    assert "clamped" in capsys.readouterr().out


def test_calibrate_runs_c_y_and_waits_it_out(cfg):
    link = FakeController(pos=12.0)
    moon_yaw.run_auto_cycle(link, cfg, moon_yaw.make_axis(cfg, "deg"),
                            calibrate=True)
    assert link.sent[0] == "c y"
    assert link.sent[1].startswith("g ")


def test_fault_is_cleared_first(cfg):
    link = FakeController(fault="stall")
    moon_yaw.run_auto_cycle(link, cfg, moon_yaw.make_axis(cfg, "deg"))
    assert link.sent[0] == "k"


def test_kill_switch_stops_the_cycle(cfg):
    link = FakeController(fault="kill", kill=True)
    with pytest.raises(ActuatorError, match="kill switch"):
        moon_yaw.run_auto_cycle(link, cfg, moon_yaw.make_axis(cfg, "deg"))
    assert link.sent == []


def test_no_encoder_stops_the_cycle(cfg):
    link = FakeController(encoder_ok=False)
    with pytest.raises(ActuatorError, match="no encoder"):
        moon_yaw.run_auto_cycle(link, cfg, moon_yaw.make_axis(cfg, "deg"))
    assert link.sent == []


def test_degrees_axis_saves_trim_in_degrees(cfg):
    axis = moon_yaw.make_axis(cfg, "deg")
    msg = axis.save(-1.75, 0.25)
    assert "-1.75 deg" in msg
    assert json.loads(cfg.path.read_text())["yaw"]["trim_deg"] == -1.75


def test_degrees_axis_steps_stay_outside_the_deadband(cfg):
    axis = moon_yaw.make_axis(cfg, "deg")
    step = axis.initial_step()
    for _ in range(10):
        step = axis.step_down(step)
    assert step == pytest.approx(0.25)
    for _ in range(10):
        step = axis.step_up(step)
    assert step == pytest.approx(8.0)


def test_dry_run_prints_the_encoder_target(cfg, capsys):
    assert moon_yaw.main(["--dry-run", "--config", str(cfg.path)]) == 0
    out = capsys.readouterr().out
    assert "controller_final: encoder 0 deg faces 200.00 deg" in out
    assert "nothing was moved" in out


def test_dry_run_flags_an_out_of_reach_target(tmp_path, capsys):
    cfg = _config(tmp_path, yaw={"zero_azimuth_deg": 20.0, "direction": 1})
    assert moon_yaw.main(["--dry-run", "--config", str(cfg.path)]) == 2
    assert "mount needs turning" in capsys.readouterr().err


class ScriptedKeys:
    """KeyReader stand-in: hands out one key per call, with idle polls
    between them so the tuning loop gets to issue each move."""

    def __init__(self, keys, gap=3):
        self.queue = []
        for k in keys:
            self.queue += [k] + [None] * gap

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        return False

    def get(self):
        return self.queue.pop(0) if self.queue else "q"

    def drain(self):
        pass


def test_manual_tuning_nudges_and_saves_trim(cfg, monkeypatch):
    monkeypatch.setattr(moon_yaw, "KeyReader",
                        lambda: ScriptedKeys(["right", "right", "down", "left", "s"]))
    monkeypatch.setattr(moon_yaw.time, "sleep", lambda s: None)
    clock = iter(range(0, 10_000))
    monkeypatch.setattr(moon_yaw.time, "time", lambda: next(clock))
    link = FakeController(pos=6.0)
    link.stop = lambda: link.sent.append("stop")

    moon_yaw.manual_tuning(link, cfg, moon_yaw.make_axis(cfg, "deg"), computed=6.0)

    # 0.5 step: +0.5, +0.5, then halved to 0.25 and back once.
    assert link.sent[:3] == ["g 6.500", "g 7.000", "g 6.750"]
    assert Config.load(cfg.path).trim_deg == pytest.approx(0.75)


def _pointing(tmp_path, angle):
    path = tmp_path / "pointing.json"
    path.write_text(json.dumps({"reference": {"angle": angle}}))
    return path


def test_adopt_peak_saves_the_difference_as_trim(cfg, tmp_path):
    az, _ = moon_yaw.satellite_azimuth(cfg)
    computed = az - 200.0
    pointing = _pointing(tmp_path, computed - 1.4)
    assert moon_yaw.main(["--config", str(cfg.path),
                          "--adopt-peak", str(pointing)]) == 0
    assert Config.load(cfg.path).trim_deg == pytest.approx(-1.4, abs=1e-3)


def test_adopt_peak_refuses_an_implausible_trim(cfg, tmp_path, capsys):
    pointing = _pointing(tmp_path, -40.0)
    assert moon_yaw.main(["--config", str(cfg.path),
                          "--adopt-peak", str(pointing)]) == 2
    assert "Not saved" in capsys.readouterr().err
    assert Config.load(cfg.path).trim_deg == pytest.approx(0.5)


def test_adopt_peak_without_a_sweep(cfg, tmp_path, capsys):
    assert moon_yaw.main(["--config", str(cfg.path), "--adopt-peak",
                          str(tmp_path / "missing.json")]) == 2
    assert "run snr_peak.py --sweep first" in capsys.readouterr().err
