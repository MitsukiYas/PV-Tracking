# Normal operation test report (Task E5.2)

**What was running**

| Tests | Tracker model | PLC and SCADA |
|---|---|---|
| NT-01, 02, 03, 06, 07 and step check | Python version of the plant model ([`sil_loop.py`](sil_loop.py)) | OpenPLC in Docker, one PLC per test |
| NT-05 | Python version | OpenPLC and FUXA in Docker |
| NT-04 | Simulink ([`run_e5_nt4_pacing.m`](../model/run_e5_nt4_pacing.m)) | OpenPLC in Docker |

**Why Python for the 24-hour days.** When these tests were made, Simulink with the PLC was slower than real time (about 31 hours per day) and could not be accelerated. That was solved on 2026-12-21, and a full day in Simulink now takes 86 minutes and agrees with the Python run ([NT-04](#simulation-speed-req-17)). The Python runner is kept because it runs many days at once. The Python runner takes about 21 minutes per day, and the five days run at the same time.

The Python and Simulink models give the same motion within 0.002° RMS for the same inputs ([parity test](test_plant_parity.py)).

**Time.** The model advances by exactly the number of PLC scans that have passed, so both share the same time (0 scans missed in the five days). The physics is computed all day, also with the motor off.

**Repeatability.** The noise is the same in every run, but a Modbus message can arrive one PLC scan later, and then a move starts slightly earlier or later. Over a repeated morning, three of the five days were identical and two were not. Expect small changes in the maximum error and in the motor starts.

Results: [`e5_normal_results.json`](e5_normal_results.json), with the full series in [`e5_normal_timeseries.npz`](e5_normal_timeseries.npz). To repeat them: `python tests/run_e5_normal_sil.py`.

## Summary

Five runs on four dates:

| Run | Conditions | Error RMS (limit 1.0°) | Maximum error (limit 1.5°) | Motor starts (limit 120) | Motor energy | Largest angle at night (limit 1.0°) | Verdict |
|---|---|---|---|---|---|---|---|
| NT-01 | flat, 20 Mar | 0.53° | 1.22° | 115 | 4.52 Wh | 0.24° | **PASS** |
| NT-02 | slope, 20 Mar | 0.53° | 1.27° | 107 | 4.86 Wh | 0.24° | **PASS** |
| NT-03a | slope, 21 Jun | 0.53° | 1.20° | 108 | 4.88 Wh | 0.23° | **PASS** |
| NT-03b | slope, 21 Dec | 0.53° | 1.20° | 107 | 4.85 Wh | 0.19° | **PASS** |
| NT-03c | slope, 22 Sep | 0.53° | 1.21° | 107 | 4.85 Wh | 0.24° | **PASS** |

| Test | Scenario | Result | Verdict |
|---|---|---|---|
| NT-04 | Simulink at up to 20×, 60× and 120× against the 1× run, in two windows of 10 and 20 minutes | 0.00° RMS (limit 0.50°), same motor starts | **PASS** |
| NT-05 | Manual mode from the SCADA: go to +25°, stop while moving, back to automatic | Reached 25.03°, the stop cut the motor, tracking resumed | **PASS** |
| NT-06 | 30 min of night, 13 m/s wind reversing every 30 s | Row between -0.31° and 0.12°, 0 motor starts | **PASS** |
| NT-07 | The five days with the inclinometer 0.3° off, to each side | Maximum error 1.40° to 1.49°, 106–115 starts ([details](#maximum-error-req-02)) | **PASS** |

The RMS and maximum error leave out the first 3 minutes of tracking, while the row moves from its night position to the first target. Those minutes are reported [below](#sunrise-and-sunset).

![Normal operation results](figures/e5_normal_tests.png)

## Maximum error (REQ-02)

**Met, also with the worst sensor the requirement allows.** After the first 3 minutes of tracking, the five runs stay below 1.28°. Their inclinometer reads 0.10° too high. REQ-02 allows up to ±0.3°, so the same days were run again from 05:00 to 18:45 with that error to each side (NT-07):

| Run | Conditions | Maximum error, sensor −0.3° | Maximum error, sensor +0.3° | Worst RMS | Motor starts |
|---|---|---|---|---|---|
| NT-01 | flat, 20 Mar | 1.45° | 1.43° | 0.63° | 114–115 |
| NT-02 | slope, 20 Mar | 1.44° | 1.40° | 0.63° | 108–108 |
| NT-03a | slope, 21 Jun | 1.44° | 1.40° | 0.60° | 106–108 |
| NT-03b | slope, 21 Dec | 1.49° | 1.41° | 0.63° | 107–108 |
| NT-03c | slope, 22 Sep | 1.44° | 1.42° | 0.64° | 106–107 |

With the sensor at its limit there is almost no margin: the closest run reaches 1.49° of 1.5°.

**What changed on 2026-12-21.** The motor used to start at 1.20° and stop 0.65° ahead. The runs passed with 1.37° to 1.46°, but only because the simulated sensor was a good one: in an offline copy of the model and the control, a sensor 0.3° off gave 1.6° to 1.8°. Three things were changed:

- **Control:** it starts at 1.05° and stops 0.50° ahead.
- **Clock:** the PLC now receives the seconds. Before, the clock advanced every 6 s and a fast target moved in jumps of up to 0.29°.
- **Test:** the motor moves in real time instead of at 5×, where it could only stop every 0.125°.

The cost is more motor starts: 107–115 per day instead of 91–97.

**Limits of this result**

- The runs use a steady 2 m/s wind. In the offline copy, a steady 9.5 m/s wind from either side also stays below 1.5°, with up to 118 starts per day.
- If a 9.5 m/s wind reverses suddenly, it pushes the stopped row across the gear backlash. The offline copy then reaches up to 1.64°, for 13 s at most in a day. This was not run with the PLC.
- The offline copy was used to choose the values and is not part of the repository.

These errors are measured against the target inside the PLC, which is not always the ideal angle: at the end of morning backtracking the speed limit separates them by 3.3° to 3.9° at most, and they are together again in less than 5 minutes.

### Sunrise and sunset

The row spends the night at 0°. At sunrise the first target is 10° on the slope and about 3° on flat ground, so the error starts there and falls as the row moves. At sunset it returns to 0° in the `NIGHT` state. Both moves are expected, and neither is in the figures above.

| Run | Sunrise: largest error | Time above 1.5° | Sunset: largest error | Time above 1.5° | RMS with sunrise included |
|---|---|---|---|---|---|
| NT-01 | 3.3° | 3.5 s | 2.3° | 1.7 s | 0.53° |
| NT-02 | 9.9° | 16.6 s | 30.3° | 57.2 s | 0.55° |
| NT-03a | 9.9° | 16.6 s | 31.0° | 58.5 s | 0.54° |
| NT-03b | 9.9° | 16.6 s | 30.6° | 57.8 s | 0.55° |
| NT-03c | 9.9° | 16.6 s | 30.9° | 58.3 s | 0.54° |

### Corrections to earlier versions of this report

- The first version reported peaks of 2.7° to 4.7° and blamed the speed of the motor. Both were wrong: the test program moved the clock up to 60 s between PLC reads.
- Until 2026-12-21 the row was simply kept still while the motor was off, so the night position was an assumption. It is now computed.
- September had not been run, and each step took 10% longer than a PLC scan.

## Target speed (REQ-05)

**Met since the target has a speed limit.** Where morning backtracking ends on the 10° slope, the ideal angle turns very fast: 14 to 17°/min for an instant, calculated every second. The tables of the PLC, with one point per minute, had 4.59 to 5.29°/min there. Earlier versions of this report gave only that second figure.

`limit_target_rate` in [`target_angle.py`](../tracking/target_angle.py) now limits the target to 2.9°/min when the tables are made. The row always stays on the flatter side of the ideal angle, so it does not shade its neighbour.

| Target of the PLC, every second | Slope, four dates | Flat, four dates |
|---|---|---|
| Maximum speed (limit 3°/min) | 2.90°/min | 1.87–2.16°/min |
| Largest shade with the sun more than 0.5° over the plane of the ground | below 0.5% | below 0.1% |
| Average difference from `pvlib` (limit 0.15°) | below 0.01° | below 0.01° |
| Largest difference from the ideal angle | 3.3–3.9° | 0.3–0.6° |

**An exception to "no shade".** For 27 to 54 s each morning, when the sun rises over the plane of the sloped ground, the light is almost parallel to the row. A rounding of 0.1° in the table is then enough to shade it, but there is almost no direct light to lose. The tables had this before the change too.

It is checked by the `test_req05_...` tests in [`test_tracking.py`](test_tracking.py).

### Shade on the row as it really moves

REQ-05 is about the target. The row can be up to about 1.3° away from it, and it stops ahead of it on purpose. During backtracking, ahead means steeper, so the row does shade its neighbour a little: **about 50 minutes per day on the slope and 70 on flat ground**. On a clear day this costs 1.2% to 1.6% of the light with half-cut modules, or less than 0.1% if the loss is proportional to the shaded area. The energy analysis uses the ideal angle and does not include it. To repeat the calculation: `python tests/row_shade.py`.

## Motor starts (REQ-04)

The first version of the control used the same 0.80° threshold on both sides of the target and made more than 300 starts per day. The current version starts at 1.05° of error and stops 0.50° ahead of the target, so each movement covers about 1.8° and there are 107–115 starts per day.

When the physics was first computed with the motor off, the starts rose to between 140 and 162 per day. Near horizontal, gravity changes side, the stopped row slid across the gear backlash, and the motor drove it back again and again. The PLC now waits if the row is only ahead of a target that is still coming ([details](../docs/plc_design.md#2-motor-control--backlash-strategy-task-e33)).

## Simulation speed (REQ-17)

**Simulink, NT-04: met since 2026-12-21.** The accelerated runs give the same movement as the 1× run, to the 0.001° that is saved. Two windows on the slope, 20 March:

| | 10:00 to 10:10 | 08:00 to 08:20, the fastest target of the day |
|---|---|---|
| RMS difference from 1×, at up to 20×, 60× and 120× | 0.00° | 0.00° |
| Motor starts, in every run | 2 | 11 |
| Average speed at up to 20×, 60× and 120× | 7.6×, 9.8×, 11.2× | 2.4×, 2.4×, 2.4× |

**The average speed is much lower than the nominal one.** "Up to 120×" is the longest step, used only while the motor is stopped and no start is near. An average of 60× was not reached. In the second window the row ends with an error of 0.87°, close to the start threshold, and most of its 20 minutes run with short steps.

**A full day in Simulink with the PLC** (`run_e5_nt4_pacing('day')`), NT-02 conditions, against the Python runner:

| | Simulink | Python runner |
|---|---|---|
| Error RMS | 0.53° | 0.53° |
| Maximum error | 1.20° | 1.27° |
| Motor starts | 106 | 107 |
| Time it took | 86 min (average 17×) | 21 min |

**What was wrong before.** The PLC scans every 50 ms, whatever Simulink does, and an exchange with MATLAB could take longer. Each delay was multiplied by the speed: at 10× the difference was 0.96° RMS, with 17 motor starts instead of 2. Even the 1× run had its two clocks 30% apart. Now:

- The PLC advances its simulated clock once per message (`%MW40`), by the time that the message says. A slow exchange makes the run longer and does not change it.
- The step is 0.05 s while the motor is on and from 0.93° of error until it starts, because sensor noise decides the exact moment.
- Every run starts with the same last direction in the PLC, which pauses 1 s before reversing.

**Limits**

- In a long step the PLC sees the wind up to 6 s late. For wind and fault tests, use 1×.
- The runs are equal because they use the same noise and the same starting point. In an offline copy of the model, two real-time runs with different noise differ by about 0.5° RMS in these windows.
- This mode is only for simulation. The 3 s communication watchdog keeps counting real time in it, which is tested in [`test_plc_live.py`](test_plc_live.py).
- As a check of the mode itself, the first window was also run in Python against the PLC with its normal clock: 0.20° RMS from the Simulink run at 1×, with other noise, and the same 2 starts.

**Python runner: met for the step scheme it uses.** The 24-hour runs move the motor in real time. While it is stopped they advance up to 6 s per scan, or less when the target is fast, so that it never moves more than about 0.05° between two scans. Over the same 10 minutes this scheme differs from a run in real time by 0.06° RMS, with 2 motor starts against 2, and a maximum error of 1.12° against 1.11°.
