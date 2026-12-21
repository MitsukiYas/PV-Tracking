# Normal operation test report (Task E5.2)

**What was running**

| Tests | Tracker model | PLC and SCADA |
|---|---|---|
| NT-01, 02, 03, 06 and step check | Python version of the plant model ([`sil_loop.py`](sil_loop.py)) | OpenPLC in Docker, one PLC per test |
| NT-05 | Python version | OpenPLC and FUXA in Docker |
| NT-04 | Simulink ([`run_e5_nt4_pacing.m`](../model/run_e5_nt4_pacing.m)) | OpenPLC in Docker |

**Why Python for the 24-hour days.** Connected to the PLC, Simulink runs slower than real time (777 s for 600 simulated seconds), so one day would take about 31 hours. It cannot be accelerated, because at 5× and 10× the moves no longer match those at 1× ([NT-04](#simulation-speed-req-17)). The Python runner takes about 14 minutes, and the five days run at the same time.

The Python and Simulink models give the same motion within 0.002° RMS for the same inputs ([parity test](test_plant_parity.py)).

**Time.** The model advances by exactly the number of PLC scans that have passed, so both share the same time (0 scans missed in the five days). The physics is computed all day, also with the motor off.

**Repeatability.** The noise is the same in every run, but a Modbus message can arrive one PLC scan later, and then a move starts slightly earlier or later. Over a repeated morning, three of the five days were identical and two were not. Expect small changes in the maximum error and in the motor starts.

Results: [`e5_normal_results.json`](e5_normal_results.json), with the full series in [`e5_normal_timeseries.npz`](e5_normal_timeseries.npz). To repeat them: `python tests/run_e5_normal_sil.py`.

## Summary

Five runs on four dates:

| Run | Conditions | Error RMS (limit 1.0°) | Maximum error (limit 1.5°) | Motor starts (limit 120) | Motor energy | Largest angle at night (limit 1.0°) | Verdict |
|---|---|---|---|---|---|---|---|
| NT-01 | flat, 20 Mar | 0.63° | 1.46° | 97 | 4.48 Wh | 0.23° | **PASS** |
| NT-02 | slope, 20 Mar | 0.70° | 1.37° | 91 | 4.82 Wh | 0.23° | **PASS** |
| NT-03a | slope, 21 Jun | 0.61° | 1.38° | 93 | 4.89 Wh | 0.22° | **PASS** |
| NT-03b | slope, 21 Dec | 0.64° | 1.38° | 93 | 4.87 Wh | 0.23° | **PASS** |
| NT-03c | slope, 22 Sep | 0.62° | 1.40° | 93 | 4.90 Wh | 0.22° | **PASS** |

| Test | Scenario | Result | Verdict |
|---|---|---|---|
| NT-04 | Simulink at 5× and 10× against the 1× run, 10 simulated minutes | 0.63° and 0.79° RMS (limit 0.50°) | **FAIL** |
| NT-05 | Manual mode from the SCADA: go to +25°, stop while moving, back to automatic | Reached 25.03°, the stop cut the motor, tracking resumed | **PASS** |
| NT-06 | 30 min of night, 13 m/s wind reversing every 30 s | Row between -0.31° and 0.12°, 0 motor starts | **PASS** |

The RMS and maximum error leave out the first 3 minutes of tracking, while the row moves from its night position to the first target. Those minutes are reported [below](#sunrise-and-sunset).

![Normal operation results](figures/e5_normal_tests.png)

## Maximum error (REQ-02)

After the first 3 minutes of tracking, the five runs stay below 1.5°. The largest error is 1.46°, on flat ground.

**The margin is small.** The clock value sent to the PLC advances every 6 s, so a fast target moves in jumps. The error can be just below the 1.20° start threshold and grow by one jump before the motor starts. In an earlier set of runs, NT-03b reached 1.68° for 0.5 s, when the target on the slope moved at up to 5°/min. It is now limited to 2.9°/min ([below](#target-speed-req-05)). These are single runs, and the timing of the messages changes slightly from one to another.

These errors are measured against the target inside the PLC, which is not always the ideal angle: at the end of morning backtracking the speed limit separates them by 3.3° to 3.9° at most, and they are together again in less than 5 minutes.

### Sunrise and sunset

The row spends the night at 0°. At sunrise the first target is 10° on the slope and about 3° on flat ground, so the error starts there and falls as the row moves. At sunset it returns to 0° in the `NIGHT` state. Both moves are expected, and neither is in the figures above.

| Run | Sunrise: largest error | Time above 1.5° | Sunset: largest error | Time above 1.5° | RMS with sunrise included |
|---|---|---|---|---|---|
| NT-01 | 3.3° | 3.5 s | 3.5° | 4.0 s | 0.63° |
| NT-02 | 9.9° | 16.8 s | 30.1° | 56.8 s | 0.71° |
| NT-03a | 9.9° | 16.8 s | 30.8° | 58.2 s | 0.63° |
| NT-03b | 9.9° | 16.8 s | 30.3° | 57.2 s | 0.65° |
| NT-03c | 9.9° | 16.8 s | 30.7° | 58.0 s | 0.63° |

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

REQ-05 is about the target. The row can be up to about 1.4° away from it, and it stops ahead of it on purpose. During backtracking, ahead means steeper, so the row does shade its neighbour a little: **about 50 minutes per day on the slope and 70 on flat ground**. On a clear day this costs 1.2% to 1.7% of the light with half-cut modules, or less than 0.1% if the loss is proportional to the shaded area. The energy analysis uses the ideal angle and does not include it. To repeat the calculation: `python tests/row_shade.py`.

## Motor starts (REQ-04)

The first version of the control used the same 0.80° threshold on both sides of the target and made more than 300 starts per day. The current version starts at 1.20° of error and stops 0.65° ahead of the target, so each movement covers about 2°.

When the physics was first computed with the motor off, the starts rose to between 140 and 162 per day. Near horizontal, gravity changes side, the stopped row slid across the gear backlash, and the motor drove it back again and again. The PLC now waits if the row is only ahead of a target that is still coming ([details](../docs/plc_design.md#2-motor-control--backlash-strategy-task-e33)).

## Simulation speed (REQ-17)

**Simulink, NT-04: not met.** The same 10 minutes of tracking were run at 1×, 5× and 10×:

| | 1× | 5× | 10× |
|---|---|---|---|
| RMS difference from the 1× run | – | 0.63° | 0.79° |
| Maximum difference | – | 1.82° | 1.63° |
| Difference at the end | – | 0.45° | 1.63° |
| Motor starts | 2 | 2 | 1 |
| Time it should take | 600 s | 120 s | 60 s |
| Time it took | 777 s | 188 s | 94 s |

**The 1× run was not exactly real time.** It took 777 s for 600 simulated seconds, because each exchange between MATLAB and the PLC takes about 65 ms instead of 50 ms. The PLC clock therefore ran about 30% faster than the model. The differences above are measured against that run and not against perfect real time.

The motor no longer hunts, but at 5× and 10× the moves start and stop at different moments than at 1×. The delay of the MATLAB Modbus link is multiplied by the speed, and simulated time falls behind the PLC clock. **Use Simulink with the PLC only at 1×.** 60×, the example in REQ-17, was not tested.

**Python runner: met for the step scheme it uses.** The 24-hour runs move the motor at 5× (0.25 s per scan) and advance 6 s per scan while it is stopped. Over the same 10 minutes this scheme differs from a run in real time by 0.09° RMS, with 2 motor starts against 2, and a maximum error of 1.32° against 1.25°. In an earlier run the difference was 0.34°, because one move started later.
