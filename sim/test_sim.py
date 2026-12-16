"""The simulation: Config.h parsing, the firmware translation, the dish, the fit."""

import re

import pytest

import config_h
import fit
import simulate
from dish import Dish, DishParams
from firmware import Firmware, Gains

CFG = config_h.load()
INO = (config_h.CONFIG_H.parent / "controller_v1.ino").read_text(encoding="utf-8")


# ---------------------------------------------------------------------------
#  Config.h
# ---------------------------------------------------------------------------

def test_config_h_values():
    assert CFG["LOOP_MS"] == 20
    assert CFG["DEG_PER_COUNT"] == pytest.approx(360 / 4096)
    assert CFG["MAX_RUN_MS"] == 420000
    assert CFG["SPEED_SLOW"] < CFG["SPEED_MAX"]


def test_config_h_expressions():
    text = """
        const uint16_t COUNTS = 4096;          // a comment
        const float    PER    = 360.0f / (float)COUNTS;
        const unsigned long BIG = 420000UL;
        const uint8_t  TOP = 255;
        const uint8_t  ALIAS = TOP;
        const uint8_t  ADDR = 0x36;
    """
    v = config_h.parse(text)
    assert v["PER"] == pytest.approx(0.087890625)
    assert v["BIG"] == 420000 and v["ALIAS"] == 255 and v["ADDR"] == 0x36


# ---------------------------------------------------------------------------
#  firmware.py is a translation: these are the lines it copies. If one of
#  them changes in the sketch, this fails, and firmware.py needs the same
#  change before the simulation can be believed again.
# ---------------------------------------------------------------------------

@pytest.mark.parametrize("line", [
    "if (fabs(e) <= DEADBAND_DEG) {",
    "float u = g_kp * e;",
    "u += (e > 0.0f) ? g_kff : -g_kff;",
    "if (!g_pid.holdIntegral) {",
    "u -= g_kd * (meas - g_pid.prevMeas) / dt;",
    "? (int)SPEED_SLOW : (int)SPEED_MAX;",
    "g_pid.holdIntegral = ((int)u != out);",
    "if (out != 0 && abs(out) < (int)SPEED_FLOOR) {",
    "g_coastUntil = millis() + REVERSE_DEAD_MS;",
    "if (out == 0 && fabs(g_target - pos) <= DEADBAND_DEG) {",
    "} else if (now - g_progMs > STALL_WINDOW_MS) {",
])
def test_sketch_still_has_the_logic_firmware_py_copies(line):
    assert re.sub(r"\s+", " ", line) in re.sub(r"\s+", " ", INO)


# ---------------------------------------------------------------------------
#  The controller
# ---------------------------------------------------------------------------

def test_pid_is_p_plus_feedforward():
    fw = Firmware(cfg=CFG)
    assert fw.pid_step(5.0, 0.0, 0.02) == pytest.approx(12 * 5 + 180)
    assert fw.pid_step(-5.0, 0.0, 0.02) == pytest.approx(-(12 * 5 + 180))
    assert fw.pid_step(0.2, 0.0, 0.02) == 0.0          # inside the deadband


def _tick_at(fw, error_deg, now=0):
    target = 20.0
    fw.begin_move(target, now, 0)
    count = round((target - error_deg) / CFG["DEG_PER_COUNT"])
    return fw.tick(now, count)


def test_full_duty_far_out_and_slow_duty_close_in():
    assert _tick_at(Firmware(cfg=CFG), 10.0) == 255
    assert _tick_at(Firmware(cfg=CFG), 4.0) == 12 * 4 + 180     # 228
    # Inside the slow zone the 180 feedforward is always over the 110
    # ceiling, so the duty there is exactly SPEED_SLOW.
    assert _tick_at(Firmware(cfg=CFG), 1.0) == CFG["SPEED_SLOW"]


def test_breakaway_floor():
    fw = Firmware(cfg=CFG, gains=Gains(kp=1.0, ki=0, kd=0, kff=0))
    assert _tick_at(fw, 2.0) == CFG["SPEED_FLOOR"]


def test_reversal_coasts_first():
    fw = Firmware(cfg=CFG)
    fw.begin_move(10.0, 0, 0)
    assert fw.tick(0, 0) > 0
    fw.begin_move(-10.0, 20, 0)
    assert fw.tick(20, 0) == 0                          # cut, not reversed
    assert fw.tick(200, 0) == 0                         # still coasting
    assert fw.tick(240, 0) < 0                          # then the other way


def test_a_dish_that_never_moves_stall_faults():
    fw = Firmware(cfg=CFG)
    fw.begin_move(10.0, 0, 0)
    now = 0
    while fw.state == "MOVING" and now < 10_000:
        fw.tick(now, 0)
        now += 20
    assert fw.state == "FAULT" and fw.fault == "stall"
    assert 5_000 < now <= 5_100


def test_refuses_what_the_sketch_refuses():
    fw = Firmware(cfg=CFG)
    assert not fw.begin_move(200.0, 0, 0)


# ---------------------------------------------------------------------------
#  The dish
# ---------------------------------------------------------------------------

def test_dish_speed_and_breakaway():
    p = DishParams(speed_extend_dps=0.5, speed_retract_dps=0.3, breakaway_duty=55)
    assert p.steady_speed(255) == pytest.approx(0.5)
    assert p.steady_speed(-255) == pytest.approx(-0.3)
    assert p.steady_speed(50) == 0.0


def test_backlash_holds_the_dish_until_taken_up():
    d = Dish(DishParams(backlash_deg=0.2, tau_s=0, noise_counts=0))
    d.step(255, 0.5)
    assert d.angle == pytest.approx(d.rod - 0.1)
    rod_before, angle_before = d.rod, d.angle
    d.step(-255, 0.3)                       # reverse by less than the slop
    assert d.rod < rod_before and d.angle == angle_before


def test_cam_stops_hold_the_rod():
    d = Dish(DishParams(travel_half_deg=5.0, tau_s=0, noise_counts=0), angle_deg=4.9)
    d.step(255, 10.0)
    assert d.rod == 5.0 and d.speed == 0.0


# ---------------------------------------------------------------------------
#  Whole moves
# ---------------------------------------------------------------------------

def test_default_moves_land():
    _, results, _ = simulate.simulate([10.0, 10.4, -5.0])
    for r in results:
        assert r.landed, r
        # Within the deadband, plus a count of noise and the backlash.
        assert abs(r.error_deg) < CFG["DEADBAND_DEG"] + 0.2


def test_too_slow_at_the_slow_zone_duty_stall_faults():
    # The constraint the simulation found: at duty 110 the dish must cover
    # 4 counts in 5 s. A dish that cannot is stopped short by a stall fault.
    slow = DishParams(breakaway_duty=95.0)
    _, results, _ = simulate.simulate([10.0], params=slow)
    assert results[0].fault == "stall"


def test_cli_compare(capsys):
    assert simulate.main(["--moves", "5", "--compare", "kff=150,200"]) == 0
    out = capsys.readouterr().out
    assert "kff = 150" in out and "kff = 200" in out


# ---------------------------------------------------------------------------
#  The fit, against a log made by a dish with known numbers
# ---------------------------------------------------------------------------

TRUE = DishParams(speed_extend_dps=0.55, speed_retract_dps=0.38,
                  breakaway_duty=72.0, noise_counts=0.0)


def _log(stamped=True, every=12):
    _, _, tr = simulate.simulate([10, 0, -10, 0, 3, 0], params=TRUE)
    lines = []
    for i in range(0, len(tr.t), every):
        if tr.state[i] != "MOVING":
            continue
        body = (f"MOVING  pos {tr.measured[i]:.3f}  tgt {tr.target[i]:.3f}  "
                f"duty {tr.duty[i]}")
        if stamped:
            t = tr.t[i]
            body = f"{int(t // 3600):02d}:{int(t % 3600 // 60):02d}:{t % 60:06.3f} -> " + body
        lines.append(body)
    return "\n".join(lines)


def test_fit_recovers_a_known_dish():
    samples, raws, stamped = fit.parse_log(_log())
    assert stamped
    got, _ = fit.fit(samples, raws, DishParams())
    assert got.speed_extend_dps == pytest.approx(0.55, rel=0.03)
    assert got.speed_retract_dps == pytest.approx(0.38, rel=0.03)
    assert got.breakaway_duty == pytest.approx(72, abs=4)


def test_fit_without_timestamps_assumes_250ms():
    samples, raws, stamped = fit.parse_log(_log(stamped=False, every=12))
    assert not stamped
    got, _ = fit.fit(samples, raws, DishParams())
    # 12 ticks is 240 ms, so assuming 250 ms reads about 4% slow.
    assert got.speed_extend_dps == pytest.approx(0.55 * 240 / 250, rel=0.04)


def test_parse_log_reads_every_telemetry_form():
    text = "\n".join([
        "10:00:00.000 -> MOVING  pos 1.000  tgt 5.000  duty 255",
        "10:00:00.250 -> JOG  pos 1.100  duty 110",
        "10:00:00.500 -> CALIB extend  pos 1.200  duty 255",
        "10:00:00.750 -> Angle: 1.234 deg | Raw: 2034",
        "landed at 4.900 err 0.100",
        "garbage",
    ])
    samples, raws, _ = fit.parse_log(text)
    assert [s.state for s in samples] == ["MOVING", "JOG", "CALIB"]
    assert samples[0].target == 5.0 and samples[1].target is None
    assert samples[1].t - samples[0].t == pytest.approx(0.25)
    assert raws == [2034]


def test_noise_from_a_still_stream():
    raws = [2048] * 70 + [2049] * 20 + [2047] * 10
    assert fit.noise_from_stream(raws) == pytest.approx(0.3)
    assert fit.noise_from_stream(list(range(2000, 2100))) is None   # moving


def test_one_duty_only_is_reported_not_guessed():
    v, b, note = fit.fit_direction([(255, 0.5)] * 10)
    assert v is None and b is None and "only one duty" in note


# ---------------------------------------------------------------------------
#  The viewer, without a window
# ---------------------------------------------------------------------------

def test_viewer_redraws_when_a_slider_moves():
    matplotlib = pytest.importorskip("matplotlib")
    matplotlib.use("Agg")
    import viewer

    fig, sliders = viewer.build([10.0], 0.0, DishParams(), CFG)
    text = fig.axes[2].texts[0]
    assert "Config.h and dish as loaded" in text.get_text()
    assert "landed" in text.get_text()

    sliders["breakaway_duty"].set_val(100)      # too slow at duty 110
    assert "changed: breakaway_duty 100" in text.get_text()
    assert "FAULT stall" in text.get_text()
