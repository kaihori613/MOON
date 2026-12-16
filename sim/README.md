# Simulation

Run `controller_final`'s control loop against a simulated dish, to see how the
controller behaves and to try a change before flashing it.

```bash
cd sim
python simulate.py                              # g 10 from 0, Config.h as it is
python simulate.py --moves 10 10.4 -5 --plot    # a sequence, drawn to sim.png
python simulate.py --kp 20 --kff 150            # try gains without flashing
python simulate.py --compare kff=120,180,240 --plot   # overlay one run per value
```

![g 10, then g 0](example.png)

### Live, with sliders

```bash
python viewer.py                       # g 10 then g 0
python viewer.py --moves 10 10.4 -5    # any sequence
```

This opens a window with the angle and duty plots and a slider for every gain
and dish parameter. Move one and the moves re-run and redraw at once, with
each move's result listed underneath. **reset** goes back to `Config.h` and the
dish as loaded; **save PNG** writes `viewer.png`. Nothing changes `Config.h`:
when a number looks better, copy it in yourself, or set it live on the dish
with `p`/`f` and save it with `w`.

Things worth trying:
- drag **breakaway duty** up until the moves stall-fault, to see how much
  margin the slow zone has
- drag **slow-zone duty** down to see the same from the controller's side
- raise **Kff** or **Kp** and watch the duty, not just the angle
- raise **backlash** and **encoder noise** to see where the landings scatter

Each move prints how it went:

| column | meaning |
|---|---|
| `time` | from the `g` to the landing (or the fault) |
| `error` | target minus where the dish **really** is, 2 s after landing |
| `reported` | target minus what the **encoder** said at the landing |
| `overshoot` | how far the dish went past the target |
| `reversals` | how often the motor changed direction |

Only Python is needed. `--plot` and `viewer.py` need `matplotlib`. There's no MATLAB: the
firmware's logic is plain arithmetic at 50 Hz, and copying it into Python
line for line gives a closer match than a block diagram would.

## The two halves

| file | what it is | how far to trust it |
|---|---|---|
| `firmware.py` | `controller_v1.ino`'s move logic, translated line for line: P + feedforward + conditional I + D on measurement, the slow-zone ceiling, the breakaway floor, the 200 ms reversal coast, the landing test, the stall check | exact, as long as `test_sim.py` passes (it fails if the sketch's control lines change without this file following) |
| `config_h.py` | reads the gains, deadband, speeds and timings straight out of `controller_final/Config.h` | exact; there is no second copy of any number |
| `dish.py` | the dish: duty → speed (separately each way), breakaway, motor lag, leadscrew backlash, cam stops, the AS5600's 0.088° steps and ±1 count noise | **placeholders** until `fit.py` has seen a real log |

Until the dish is fitted, believe what the simulation says about the
**controller**, such as how the slow zone, feedforward and deadband shape a move,
more than the exact seconds.

## Fitting the dish to the real one

1. In the Serial Monitor, turn timestamps on and make sure the live angle
   stream is off (`L`).
2. Drive `g 10`, `g 0`, `g -10`, `g 0`, `g 3`, `g 0`. Long moves give the
   full-duty speed, and the last 1.5° of each gives the speed at duty 110.
3. Optionally, with the dish still, turn `L` on for 20 s to measure encoder noise.
4. Paste the window into a file and run:

```bash
python fit.py dish_log.txt --check
```

That saves `dish_params.json`, which `simulate.py` then uses by default.
`--check` replays each logged move in simulation and plots the real and
simulated dish together in `fit_check.png`. If they agree, the simulation can
be trusted for tuning. Commit `dish_params.json`, because it describes the dish.

From a 250 ms log it fits both speeds and the breakaway duty. It can't fit the
motor lag or the backlash, which both hide inside one sample or inside the
deadband; those stay as they are.

## What it has shown so far

- **Inside the slow zone the duty is always exactly 110.** With `KFF` = 180
  the feedforward alone is over the 110 ceiling, so `KP` has no effect in the
  last 1.5°. Outside it, the duty is 180 + 12 × error, which reaches 255 from
  about 6° out. The controller is close to bang-bang, which suits a
  friction-dominated jack.
- **At duty 110 the dish has to move faster than 0.07°/s**, or the stall
  check (4 counts in 5 s) faults it short of every target. The real dish
  lands, so it does; that already rules out a breakaway duty above about 80 if
  full speed is 0.4°/s. A heavier load, cold grease or a lower supply voltage would
  eat into that margin, and the symptom would be stall faults within 1.5° of the
  target.
- **The duty chatters at the slow-zone edge.** Encoder noise moves the
  reading in and out of the 1.5° zone, so the duty flickers between about 198
  and 110 for a moment. It's harmless; a little hysteresis would remove it.
- **A count of noise can end a move early.** The landing test uses the
  encoder, so a +1 count flicker can make the dish land about 0.1° outside the
  0.25° deadband. Against a 12° beam that's nothing.

## Tests

```bash
cd sim && python -m pytest -q
```

They need no hardware. The viewer's test is skipped without matplotlib. CI runs them on every PR.
