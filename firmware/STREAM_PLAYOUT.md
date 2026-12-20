# Streamed goals: jitter-buffered playout (Stream_Interp = 2)

Status: implemented and host-simulated. **Not flashed, not bench-tested.** Every number below
is from the host simulation (`make test`, `make stream-eval`); the claim that streaming is the
cause of the visible shake on the arm is the user's, from the 2026-11-22 bench, and the
mechanism below is still a hypothesis until the A/B in section 8 is run.

## 1. Problem

A host streaming `Goal_Position` at 25-40 Hz with ~6 ms timing noise and occasional 100-182 ms
stalls gave a "very shaky" arm even though the encoder-measured path error was small
(median 2.0 / p95 2.7 mm). Reg 73 = 1 (linear segments) starts a new segment of fixed length
(1.2 x the average period) at every goal, ending at that goal. A goal that arrives early or late
changes the slope of the next segment, so arrival jitter becomes feed-forward speed steps; the
stiff loop follows them. A stall makes the next segment run at up to 600 counts/s (Goal_Speed)
to catch up.

## 2. Design (`core/servo.c`: `pl_arrive`, `pl_curve`, `pl_tick`)

1. **Playout clock.** Each goal gets a playout time on the board clock: previous sample's time
   + the tracked goal period T, nudged toward (arrival + D) by gain kappa (a phase-locked loop,
   kappa = 0.15 per goal). Arrival time only sets the average rate (T, a slow EMA that ignores
   stalls and bursts) and the phase. One late goal moves its playout time by kappa x lateness;
   the buffer D absorbs the rest. D = 1.0 x T.
2. **Curve.** Linear interpolation through the (playout time, value) samples, evaluated at "now"
   (the ring keeps 4 samples; cubic Hermite is available as `pl_hermite` and was not chosen, see 5).
3. **Follower.** A critically damped 2nd-order follower (3 Hz, run every 2 kHz tick) takes the
   curve plus a lead term `(2/wn) x curve speed`, so it adds smoothing but no lag to a ramp.
   Its position is the target and its speed the feed-forward `vff` for `motion.c`
   (`follow_stream`). Continuous speed by construction. The follower's acceleration is capped at
   0.9 x the Acceleration register so the planner can keep up (without this the planner's stopping
   law adds speed on top of `vff`: a sprint), and its speed at 1.25 x the recent stream speed + 30 J/s.
4. **Underrun / stall.** If the playout time passes the newest sample (late goal, host stall):
   coast on the last slope with the speed fading to zero over 40 ms, then hold. The first goal after
   a stall is placed >= 0.5 T after its arrival and its slope is limited as above, so the arm
   catches up at <= ~1.25x stream speed instead of sprinting. A time-based host's path has genuinely
   moved during the stall, so some position error remains until it is caught up; that is the
   price of no lurch.
5. **Stream window.** A goal within max(200 ms, 4 T) of the previous one continues the stream
   (the 4 T keeps a 15 Hz host that stalls for 180 ms in the stream). Past the window the stream
   is dropped and `motion.c` plans to the last goal and stops, exactly as before. A lone goal is
   byte-for-byte the old behaviour (test: tick-identical output in modes 0, 1, 2).
6. **Start.** The 2nd goal within the window starts the stream: the follower starts from the
   planner's current position and speed, the first sample lands D later. The velocity prior comes
   from the previous goal and is capped. The learned T survives drops (a burst gap would poison it).
7. **Firmware-set goals** (enable, power return, offset/limit changes) drop the stream as before
   (the loop compares the goal it sees with the last host goal). The first goal after an enable is
   never streamed. Geared boards: the ARMED-record target clamp sits after this code and is unchanged.

Not touched: `motion.c`, loop gains, damper, stall/slip watchdog, gear-ratio / multi-turn, protocol framing.

## 3. Registers

| Reg | Name | Meaning |
|---|---|---|
| 73 | Stream_Interp | **0** off (plan-and-stop each goal) / **1** linear segments (the old behaviour) / **2** playout. Any value >= 2 acts as 2. RAM, resets at power-up to the default below. |
| 236-237 | Stream_Stamp (opt-in) | 16-bit host sample time, 100 us units, free running (wraps every 6.5 s). RAM, default 0. Read only in mode 2. |

**Default of reg 73: 2 (playout).** Reason: a stock host (LeRobot, Feetech SDK) never writes reg 73 or
236, so the smooth playout is only delivered to it if it is the power-up value. The simulation favours
mode 2 clearly (section 6). The sim cannot prove the arm looks better, so the bench A/B (section 8) can
still revert: write reg 73 = 1 (old linear) or 0 (off) per session, or set `cfg->stream_interp = 1` in
`servo_cfg_default` (`core/servo.c`) to ship the old behaviour.
`GOLDEN_HASH` and `GOLDEN_HASH_NODAMP` were re-recorded (0x062849CD -> 0xFFD28C86, 0x15EACBAB ->
0x48D544E5) because the golden scenario streams goals at t = 4000-8000 and hashes registers 40-76
(reg 73 included). Proof that the default is the only cause: `test_torque_off_unchanged` forces reg 73 = 1
(`golden_interp`) and reproduces 0x062849CD / 0x15EACBAB exactly.
### Stream_Stamp: the optional timing extension (implemented)

The board cannot tell a host that samples its path at the moment it sends (`scara/teleop_bare.py`:
values follow the jittery send times) from one that sends path(k x period) however late (a fixed-rate
policy loop). The arrival-timed playout is exact for the second and leaves a floor of jitter x speed
of value noise for the first (about 0.9 counts at 6 ms and 147 counts/s). A host that wants to remove
that floor writes its own sample time **before** each Goal_Position:

```
WRITE  ID=0xFE (broadcast, no reply)  reg 236  <stamp lo> <stamp hi>      # 100 us units, mod 65536
SYNC_WRITE / WRITE  Goal_Position ...
```

* One broadcast packet covers every joint; the stamp is the host's time for this control tick.
* The board spaces this goal from the previous one by the stamp difference (clamped to 0.5 T..12 T;
  a stall then plays out as the real elapsed time, not a speed spike), and uses arrival only to trim the phase (kappa 0.1).
* **Fallback:** a goal not preceded by a stamp (stock hosts, or a lost packet) is spaced by the learned
  period as in the unstamped mode; the next stamped goal after it resynchronises. Writing the stamp with
  reg 73 != 2 does nothing. Stock LeRobot / Feetech SDK traffic never touches reg 236.
* Cost: one 8-byte packet per control tick (~70 us at 1 Mbaud).

Not implemented, proposal only: a stream-period declaration (no measurable gain in the sim: with the period declared, ripple and delay
changed by < 1 count/s and < 2 ms, because the learned T already tracks the real one) and a sample index (the stamp subsumes it).

## 4. Tuning values (fixed in `servo_cfg_t`, not registers)

`pl_delay_T` 1.0, `pl_kappa` 0.15, `pl_kappa_stamp` 0.1, `pl_wn_hz` 3.0, `pl_lead` on, `pl_hermite` off,
`pl_coast_ms` 40, `pl_vcap_x` 1.25, `pl_vfloor` 30 J/s, `pl_dmin_T` 0.5.

## 5. Open points and how each was decided

**Buffer delay: fixed 1.0 T (not adaptive).** Sweep, stiff plant, jittered cases (`make stream-eval`, section 7):
speed ripple is flat from 0.75 T to 2 T at 40 Hz (shaft 8.0-9.1 steady/index-based, 16.0-18.3 time-based) while the shaft
delay grows 1:1 with D (26 ms at 1 T, 51 ms at 2 T at 40 Hz; 69 ms at 1 T, 133 ms at 2 T at 15 Hz). Under 0.75 T
the 15 Hz cases get worse (ripple 15.8 at 0.5 T vs 9.2 at 1 T). 1.0 T is the smallest D whose delay fits the
<= 100 ms budget at 15 Hz (69 ms shaft; 1.5 T gives 100-101 ms, no margin). **An adaptive D (sized from the measured jitter)
was not simulated**, so the sim cannot say it is not better; with jitter sd 6 ms against T = 25 ms the fixed D already has
4 sigma of slack, and the stall handling does not depend on D. Flagged as untested.

**Curve: linear + follower, not Hermite.** Hermite with tangents from neighbouring samples (m = secant average, one-sided
secant at the newest sample) gave the same or slightly higher ripple (e.g. jitter 40 Hz time-based shaft 17.1 vs 16.6; steady
8.5 vs 8.0): the ripple is goal quantisation (integer counts: +-0.5 count per 25 ms is +-20 counts/s) and timing noise, which a
smooth curve through noisy points does not remove; the follower's low-pass does. Both are in the code (`pl_hermite`).

**Follower bandwidth and the lead term.** Without the lead term a follower of bandwidth wn adds 2/(2 pi wn) of lag (106 ms at 3 Hz)
and gives lower ripple (wn 5 no lead: shaft 4.1 / 10.5 / 4.5 steady / jit-time / jit-index but 89 ms delay, 132 ms at 15 Hz: over budget).
With the lead term the delay stays at D + ~1 ms for any wn and ripple rises with wn: wn 1.5 / 2 / 3 / 5 / 8 / 12 Hz give jitter-40-time-based shaft ripple
11.6 / 13.6 / 16.6 / 20.7 / 24.1 / 26.8. wn = 3 Hz was picked as a compromise between that ripple and how fast the target follows a
hand-driven (stick) change; **the sim cannot judge the stick feel, so wn 2 vs 3 is a bench question** (change `pl_wn_hz`).

**Default for reg 73: 2.** See section 3. The evidence settles that mode 2 is better *in the simulation*; it cannot settle
that the arm looks better, which is the point of the bench A/B (revert with reg 73 = 1).

## 6. Simulation results

Setup (`test/stream_sim.h`): the full `servo_tick` on a simulated arm, 280-count p-p sine (+-140) at 6 s/lap = peak 147 counts/s (the
bench elbow circle), integer goals, Goal_Speed 600, Acceleration 30. Host timing: gaps N(period, 6 ms) plus stalls of 120 ms (t = 6.5 s) and
182 ms (t = 11 s); "time-based" samples the path at the send time, "index-based" sends path(k/rate) late. 13.5 s run, first 4 s and the stall
windows excluded from the ripple numbers (stalls get their own columns). Ripple = RMS speed error vs the delayed ideal path (best-fit delay).
Plant 1 = stiff (geared-like); plant 0 = the direct-drive arm of `test_stream`. Counts/s unless noted.

Stiff plant, shaft speed ripple / target feed-forward ripple, shaft jerk (counts/s^3), delay target/shaft (ms), peak feed-forward speed,
speed excess after a stall, stream-end overshoot (counts):

| case | mode | tgt vrip | shaft vrip | shaft jerk | delay tgt/shaft | tgt peak v | stall + v | overshoot |
|---|---|---|---|---|---|---|---|---|
| steady 40 Hz | 1 linear | 12.2 | 18.7 | 314826 | 30/31 | 162 | - | 4.3 |
| | 2 playout | 6.3 | 8.0 | 149949 | 25/26 | 158 | - | 6.3 |
| jitter 40 Hz, time-based | 1 | 25.5 | 24.1 | 331221 | 31/31 | **600** | 252 | 6.0 |
| | 2 | 15.9 | 16.6 | 147294 | 28/28 | 198 | 100 | 6.5 |
| | 2 + stamp | 10.3 | 11.4 | 149904 | 26/27 | 179 | 86 | 6.6 |
| jitter 40 Hz, index-based | 1 | 28.5 | 28.2 | 325642 | 30/31 | **600** | 178 | 2.9 |
| | 2 | 6.9 | 8.4 | 143167 | 25/26 | 214 | 105 | 5.3 |
| jitter 15 Hz, time-based | 1 | 12.2 | 11.4 | 183152 | 80/80 | 321 | 285 | 4.2 |
| | 2 | 12.2 | 12.8 | 115479 | 69/69 | 220 | 121 | 6.3 |
| | 2 + stamp | 8.7 | 9.4 | 111329 | 67/68 | 206 | 113 | 5.8 |
| jitter 15 Hz, index-based | 1 | 61.7 | 20.3 | 229130 | 72/78 | **600** | 241 | 0.7 |
| | 2 | 8.3 | 9.2 | 115130 | 67/68 | 197 | 102 | 6.0 |

(Mode 0, plan-and-stop each goal, for reference: shaft ripple 19-35, delay 49-75 ms.) Plant 0, the direct-drive arm, in the same cases:
mode 2 target ripple 6.3 / 15.9 / 6.9 / 12.2 / 8.3 vs mode 1 12.2 / 25.5 / 28.5 / 12.2 / 61.7; shaft ripple 4.0 / 10.3 / 4.5 / 7.8 / 5.4 vs
5.3 / 9.7 / 11.6 / 4.9 / 9.2; shaft delay 51 / 54 / 50 / 95 / 94 vs 57 / 56 / 53 / 106 / 105 ms. **On that heavy plant with a time-based host the shaft ripple is
the same as (40 Hz) or worse than (15 Hz, 7.8 vs 4.9) linear: its inertia already filters; the gain is in target speed, jerk and the stall peak.**
The full tables for both plants and the 4 mode rows: `build/stream_eval table`.

What the sim shows, stated plainly:

* Speed ripple (stiff plant): shaft -31% / target -38% at 40 Hz jittered with a time-based host, -57% / -48% with steady timing, -70% / -76% with an index-based host;
  at 15 Hz index-based target -87% and shaft -55%; at 15 Hz time-based **no change** (12.2 vs 12.2 target, 12.8 vs 11.4 shaft). A time-based host keeps a floor from
  the value noise (path speed x timing jitter); Stream_Stamp removes about a third of it (shaft 16.6 -> 11.4).
* Shaft jerk falls to 44-48% (40 Hz) / 50-63% (15 Hz) of linear's.
* **Added delay: none beyond the buffer.** Target delay 25-28 ms at 40 Hz (linear: 30-31), 67-69 at 15 Hz (linear 72-80); the shaft delay is within 3 ms of
  linear at every case on the stiff plant and 1-12 ms *below* it on the direct-drive arm. Worst case in the sim 95 ms (direct-drive arm, 15 Hz) < 100 ms.
  The extra delay of a fixed 1 T buffer is about one goal period (25 ms at 40 Hz, 67 ms at 15 Hz) relative to the ideal; the old segments paid
  about the same (1.2 T segments).
* Stalls: the feed-forward never exceeds 1.5 x the path's peak speed (178-220 vs 147) where linear segments reach 321-600 counts/s (the Goal_Speed cap); speed excess after the
  stall is 40-60% lower; no slip or fault in any case. Position error after a time-based stall is about 20 counts at the worst moment in both modes
  (the path really moved).
* Costs: stream-end overshoot is 5-7 counts instead of 3-6 (coast beyond the last goal; a 20 ms coast gives 4.5-5.4 and leaves the stall numbers unchanged but costs ~0.6 counts/s of ripple at 15 Hz: 13.4 vs 12.8 time-based, 10.1 vs 9.2 index-based, so 40 ms was kept), and the
  15 Hz time-based case on the direct-drive arm is worse on the shaft than linear (above).

## 7. How to reproduce

```
cd firmware && make test                 # includes test_playout, test_playout_drop
make stream-eval                          # full tables (build/stream_eval table)
build/stream_eval run <plant 0|1> <mode> [delay= kappa= wn= lead=0|1 herm=0|1 coast=ms vcap= vfloor= dmin= stamp=1 kstamp=]
SS_DUMP=/tmp/d.txt build/stream_eval ...  # per-10-tick series: t path target vff refp shaft w refv
```

## 8. Bench A/B (do with the user watching)

Setup: one board, USB cable or bus adapter, arm in a clear position. Angle limits must be set (the script refuses 0/0).

```
python3 scara/stream_axis.py --port PORT --id 2 --timing jittered --clock send --rate 40 --amp 140 --freq 0.17 --duration 20 --mode linear   --log /tmp/a_linear.csv
python3 scara/stream_axis.py --port PORT --id 2 --timing jittered --clock send --rate 40 --amp 140 --freq 0.17 --duration 20 --mode playout --log /tmp/a_playout.csv
python3 scara/stream_axis.py ...                                         --mode playout --stamp   # time-based host + stamps
python3 scara/stream_axis.py ... --timing steady --mode linear / playout                         # is it the jitter at all?
python3 scara/stream_axis.py ... --rate 15 --clock grid --mode playout                           # policy-rate case
```

Order: steady/linear (baseline), jittered/linear (should be the "shaky" one), jittered/playout, jittered/playout/--stamp, then 15 Hz. Note by eye which is smooth;
the logs have goal and (every 8th goal) Present_Position. Reg 73 is restored when the script exits; it also resets to 2 (playout) at power-up. Torque is cut on exit, Ctrl-C and
any error. Pass criteria suggested: jittered/playout looks like steady/playout; no motion step at the stalls; the end of a run stops within a few counts.
If playout does not help, the cause is not the goal timing and the remaining suspects are the direct-drive resonance (21 Hz elbow) and the damper, not this change.
Also worth one run per joint: wn 2 vs 3 (`pl_wn_hz`), if the arm feels sluggish or still rough.

## 9. Known limits

* Stall longer than the stream window (200 ms, 4 T above 50 Hz-ish periods): the stream is dropped and the old plan-and-stop applies; the restart is bounded by Goal_Speed/Acceleration.
* The first period after a stream (re)start uses a velocity prior from one goal pair, capped; the follower reaches speed over ~0.3 s from rest.
* Sim plants are two simple models; the arm's real 21 Hz / 6 Hz resonances and backlash after the motor encoder are not in them.
* Stream_Stamp assumes the host writes the stamp before the goal it belongs to; the opposite order stamps the next goal with this one's time.
