# Control loop characterization against a simulated 400 g robot

**What this is.** The *real* firmware code (`pid.c`, `lazo_rpm.c`, `traccion.c`, `motores.c`, `encoder.c`, with the
current `sdkconfig`) compiled on the PC against fake FreeRTOS/PCNT/LEDC headers, driving a physical model of the
robot on the floor. Nothing in the loop is re-implemented: the PWM the firmware writes moves the model, and the
model's wheel motion becomes the PCNT counts that the real `encoder.c` filters. The firmware tasks run unmodified
as cooperative coroutines on a 100 Hz simulated tick (same as `CONFIG_FREERTOS_HZ`).

```bash
firmware/sim_lazo/run.sh                  # build + all scenarios -> resultados/tablas.md, resultados/*.svg
firmware/sim_lazo/build/sim prog=0:0:0,1:0.2:0,6:0:0 tend=7 > out.csv   # one run: t:v:w[:friction:supply]
```

Full tables: `firmware/sim_lazo/resultados/tablas.md`. Plots: `firmware/sim_lazo/resultados/*.svg`.

## Read this first: what is measured and what is assumed

There is **no measured plant data in the repo** (`tuning-pid.txt` is a terminal transcript). The plant is built
from the Kconfig comments, the M01 start-up duties, your 400 g, and one calibration judgement:

| Assumption | Value | Basis |
|---|---|---|
| Robot mass | 400 g | given |
| Wheel | 65 mm, 40 counts/rev, rear encoder per side | `sdkconfig` |
| Motor start duty in the air (A/B/C/D) | .65 / .525 / .60 / .525 | M01 kicks 30/5/20/5 % mapped through the dead zone |
| Air time constant | 0.4 s | Kconfig help ("tau ~0,4 s") |
| **Speed at duty 1 on the floor** | **≈ 250 rpm** (K = 318 rpm per PID-output unit, τ = 0.5 s loaded) | see below |
| Rolling friction / skid-steer scrub | μ = 0.08 / 0.5 | typical rubber on smooth floor; **guess** |
| Motor stall torque | 0.07 N·m per motor | typical TT-type gearmotor; **guess** |

The speed calibration is the weakest point. The Kconfig text says 350–430 rpm at full output, which would make
the shipped `kff = 0.005` about twice too high (the feedforward should be about `1 / (rpm at duty 1 on the floor)`,
so 0.005 matches ≤ ~250 rpm). I used 250 rpm because (a) `kff = 0.005` is what you tuned on the floor, and with it
the loop shows no steady offset only for plants up to ~250 rpm, and (b) 250 rpm at duty 1 gives ≈ 190 rpm at the
85 % duty cap, i.e. your `VEL_MAX_MM_S = 650`. The 420 rpm plant is kept as a sensitivity case (section 7).

**Everything below that depends on scrub (turning) or on the speed calibration should be checked against one real
log** (see "How to validate").

## Results (nominal plant)

### Straight-line speed steps (`cmd_vel.linear.x`)

| v [m/s] | target rpm | starts moving | t90 | ramp-only t90 | overshoot (true wheel rpm) | steady error | ripple pk-pk |
|---|---|---|---|---|---|---|---|
| 0.05 | 15 | 0.22 s | 0.33 s | 0.09 | **307 %** | **−15.6 %** | 6.3 rpm |
| 0.10 | 29 | 0.21 | 0.40 | 0.18 | 107 % | −0.8 % | 1.9 |
| 0.20 | 59 | 0.21 | 0.50 | 0.35 | 37 % | 0.0 % | 1.5 |
| 0.40 | 118 | 0.24 | 0.74 | 0.71 | 35 % | +0.2 % | 1.4 |
| 0.50 | 147 | 0.26 | 0.91 | 0.88 | 23 % | +4.0 % | 1.3 |
| 0.65 | 191 | 0.29 | 1.36 | 1.15 | 3 % | −0.3 % | 13 (duty-capped) |

![0.2 m/s step](../firmware/sim_lazo/resultados/paso_0p2.svg)

- **Steady-state is good** from 0.1 m/s up: error ≤ 0.3 % (4 % at 0.5 m/s), duty ripple ±0.03.
- **Response time is set by the 150 rpm/s ramp**, not by the PID, for ≥ 0.4 m/s (t90 0.74 s vs 0.71 s ramp-only).
  Start delay is 0.2–0.3 s.
- **Overshoot of the real wheel speed is large (23–107 %)** while the filtered measurement the PID sees looks
  fine. Two causes, isolated by rebuilding with other Kconfig values (table 8 in `tablas.md`):
  - at 0.1 m/s it is the growing start kick (`ARRANQUE_SUBE`): 107 % → 2 % with it off;
  - at 0.2–0.4 m/s it is the 300 ms encoder filter: the PID keeps pushing for ~0.3 s after the wheel is already
    fast. Filter 100 ms: 37 → 16 %; no filter: 5 %. (Cost: duty ripple goes from ±0.03 to ±0.06–0.08.)
- **Below ~0.1 m/s the loop does not regulate.** One encoder count is 15 rpm per 100 ms window, so a 15 rpm target
  is 0 or 1 count. Overshoot 307 %, −16 % mean error, 5 s to settle.

### Turning (depends on the scrub assumption; sweep in `tablas.md` §2)

| scrub μ | in-place spin: wheels reach (target ±134) | yaw rate reached | arc v=0.3, w=1 asked → got |
|---|---|---|---|
| 0.15 | ±134 rpm | 5.2 rad/s | 1.0 → 0.69 rad/s |
| 0.3 | ±119 | 4.6 | 1.0 → 0.05 |
| 0.5 | ±74 (limit-cycles, ripple ~0.8 s) | 2.9 | 1.0 → 0.03 |
| 0.8 | ±12 | 0.5 | 1.0 → 0.02 |

![in-place spin](../firmware/sim_lazo/resultados/giro_3.svg)

Two behaviours come from the code itself and do not depend on the plant:
- **In-place turns cannot be slow.** `twist_a_lados` raises any in-place turn below ~5 rad/s to 70 % of
  `VEL_MAX` per side, so `w = 0.5, 1, 3` all give the same ±134 rpm target.
- **The sync loop saturates at `LAZO_W_MAX = 0.25` output.** `w = 1` and `w = 2` arcs produce the same wheel
  rpm difference. Once scrub is above ~0.3 in the model the sides stay locked together and the arc becomes a
  straight line; the loop has no authority to out-push scrub. Whether your robot does this is the first thing to
  check on the real thing.

### Heading in a straight line
With the motors' different start frictions the heading drifts **0.4–0.6° in 7 s** (≤ 2.6 cm sideways in 4 m).
The side-sync integrator holds it; the residual left/right rpm difference is 0.3 rpm.

### Stop, reverse, failsafe
- Stop from 0.4 m/s: 0.16 s, 3 cm. The H-bridge goes to 0 (coast), friction stops the wheels.
- Reverse +0.3 → −0.3 m/s: crosses zero at 0.22 s, reaches 90 % reverse at **1.05 s**. About 0.35 s of that is
  duty = 0 (the brake window waits for `med_raw < 3 rpm`, whose "less than one count" bound decays slowly), then
  the start kick and ramp.
- Failsafe: command stream cut → wheels < 3 rpm after **0.36 s** (300 ms timeout + 50 ms task period).

### Disturbances at 0.3 m/s (88 rpm)
| disturbance | max dip | recovery to ±5 % | final error |
|---|---|---|---|
| friction × 3 for 3 s (carpet) | −23 rpm (−26 %) | 1.6 s | +1.9 % |
| supply × 0.85 (battery sag) | **−36 rpm (−41 %)** | 3.0 s | −0.6 % |

A 15 % voltage sag removes 41 % of the speed because the motor already runs only ~0.2 duty above its start
point at this speed. Recovery is slow because `ki = 0.005`.

### Start-up under heavier load
Extra start friction up to +0.10 duty costs only 0.1 s. At +0.15 the kick needs 2.4 s to reach 90 %; at +0.30 the
wheel crawls at 2–7 rpm at maximum duty (0.92) for the whole run **without triggering the stall alarm**: the encoder
reads 4–6 rpm, just above the 3 rpm "stalled" threshold, so the 1.5 s timer never completes.

### Sensitivity to the plant (0.2 and 0.4 m/s, `tablas.md` §7)
Mass 0.2 → 1.2 kg moves t90 from 0.46 to 0.80 s and overshoot from 51 % to 1 %: **heavier is easier for this
loop**. The fast 420 rpm plant gives 80 % overshoot and a **+15 % steady error at 0.4 m/s** and **+26 % at
0.65**. Cause: `kff` too high feeds more than needed and the PID integral is clamped to `[0, max]`, so it cannot
go negative to correct; only `kp` can, leaving `err ≈ excess_ff / kp`. If your real robot reads +15–25 % above the
target at mid/high speed, this is why, and the fix is a lower `kff` (about `1 / rpm at duty 1`, e.g. 0.0026 for 384 rpm;
in the sim `kff = 0.0031` on the nominal plant gives 11 % overshoot at 0.2 m/s instead of 37 %).

### Stability margins (linear model: PI, 100 ms sample delay, 300 ms filter, plant K/(τs+1))
| plant | kp/ki | phase margin | gain margin |
|---|---|---|---|
| nominal (K 318, τ 0.5) | 0.005 / 0.005 (shipped) | 63° | 12.9 dB |
| nominal | 0.01 / 0.01 | 32° | 6.9 dB |
| nominal | 0.01 / 0.02 | 16° | 4.4 dB |
| fast (K 494, τ 0.56) | 0.005 / 0.005 | 44° | 9.5 dB |
| fast | 0.01 / 0.02 | 3° | 0.8 dB |

The shipped gains are comfortably stable on either plant. Doubling `kp` and `ki` roughly halves the margin; the
simulation agrees (`ki = 0.02`: 97 % overshoot, 10 rpm ripple). The encoder filter is the dominant lag, so loop
bandwidth is limited by it, not by the motors.

## Summary of findings
1. Straight-line tracking is accurate and drift-free from 0.1 m/s; response time follows the ramp.
2. Real wheel speed overshoots 25–100 % on starts because the PID sees the wheel 0.3 s late (filter) and the kick
   keeps growing while the filtered rpm is < 3. The PID's own view never shows it.
3. Below 0.1 m/s the 15 rpm encoder resolution makes regulation poor.
4. Turning authority is the least certain part and the most sensitive to the scrub coefficient; arcs and slow
   in-place turns are not controllable in the model for μ ≥ 0.3.
5. Battery sag is the largest disturbance sensitivity (41 % speed loss for 15 % voltage).
6. `kff` must not exceed about `1 / (rpm at duty 1 on the floor)`; otherwise a permanent positive offset appears.

## What is not modeled
Motor inductance and PWM ripple; real battery impedance (supply is a multiplier); front-encoder over-counting
(front encoders are unused with `SOLO_ENC_TRASEROS`); spurious encoder counts; longitudinal wheel slip; micro-ROS /
WiFi jitter on `cmd_vel` (the script sends every 100 ms exactly); FreeRTOS priorities (tasks are cooperative);
IMU, centering, safety, servos; a nonlinear rpm-vs-duty curve (the Kconfig notes motors run faster than linear at
low output).

## How to validate against the real robot
Run `traccion_test`, send a 0.2 m/s and a 0.4 m/s step from rest and record `traccion_test/ruedas`. Compare with
`resultados/paso_0p2.svg` / `paso_0p4.svg`: (1) the steady duty (sim 0.72 / 0.81), (2) start delay (0.2–0.25 s),
(3) overshoot of the *raw* rpm (the sim wheel peaks at ~80 rpm on the 59 rpm step), (4) the steady error at 0.4 m/s.
Then command `w = 1` with `v = 0.3`: if both sides still differ by ≥ 40 rpm, scrub is ≤ 0.15; if they stay together,
it is ≥ 0.3. The plant parameters are `rpmfull`, `tau`, `ts`, `muroll`, `muscrub`, `dsA..dsD`, `mass` on the `sim`
command line; adjust them until the step matches and re-run `run.sh`.
