# Normal operation test report (Task E5.2)

**What was running**

| Tests | Tracker model | PLC and SCADA |
|---|---|---|
| NT-01, NT-02, NT-03, NT-05 | Python version of the plant model ([`run_e5_normal_sil.py`](run_e5_normal_sil.py)) | OpenPLC and FUXA in Docker |
| NT-04 | Simulink ([`run_e5_nt4_pacing.m`](../model/run_e5_nt4_pacing.m)) | OpenPLC in Docker |

**Why Python for the 24-hour days.** Connected to the PLC, Simulink runs slower than real time (768 s for 600 simulated seconds), so one day would take about 31 hours. It cannot be accelerated, because at 5× and 10× the motor hunts ([NT-04](#simulation-speed-req-17)). The Python runner takes about 9 minutes per day.

The Python and Simulink models give the same motion within 0.002° RMS for the same inputs ([parity test](test_plant_parity.py)).

Results: [`e5_normal_results.json`](e5_normal_results.json), with the full series in [`e5_normal_timeseries.npz`](e5_normal_timeseries.npz).

## Summary

| Test | Day | Error RMS (limit 1.0°) | Maximum error (limit 1.5°) | Motor starts (limit 120) | Motor energy | Verdict |
|---|---|---|---|---|---|---|
| NT-01 | 20 March, flat | 0.61° | 1.53° (**over**) | 97 | 4.52 Wh | **PARTIAL** (maximum error) |
| NT-02 | 20 March, 10° slope | 0.71° | 1.40° | 90 | 4.85 Wh | **PASS** |
| NT-03a | 21 June, 10° slope | 0.76° | 1.39° | 89 | 4.84 Wh | **PASS** |
| NT-03b | 21 December, 10° slope | 0.63° | 1.52° (**over**) | 90 | 4.88 Wh | **PARTIAL** (maximum error) |

| Test | Scenario | Result | Verdict |
|---|---|---|---|
| NT-04 | Simulink at 5× and 10× against the 1× run, 10 simulated minutes | 1.12° and 1.32° RMS (limit 0.50°) | **FAIL** |
| NT-05 | Manual mode from the SCADA: go to +25°, stop, back to automatic | Reached 24.96°, the stop cut the motor, tracking resumed | **PASS** |

The RMS and maximum error leave out the first 3 minutes of tracking, while the row moves from its night position to the first target. Those minutes are reported [below](#sunrise-and-sunset).

![Normal operation results](figures/e5_normal_tests.png)

## Maximum error (REQ-02)

After the first 3 minutes of tracking, two of the four days go slightly over the 1.5° limit:

| Test | Maximum | When | Time above 1.5° |
|---|---|---|---|
| NT-01, flat, March | 1.53° | 16:19, when afternoon backtracking starts | 0.2 s |
| NT-03b, slope, December | 1.52° | 07:37, near the end of morning backtracking | 0.3 s |

**Cause.** The clock value sent to the PLC has a resolution of 0.1 minutes, so the target updates every 6 s. When backtracking starts or ends the target moves at up to 5°/min, which is about 0.5° per update. The error can be just below the 1.20° start threshold and pass 1.5° on the next update. The motor then starts and corrects it.

The limit has not been changed, so REQ-02 is reported as not met on those days. A finer clock register would probably fix it; this has not been tested.

### Sunrise and sunset

The row spends the night at 0°. At sunrise the first target is 10° on the slope and about 3° on flat ground, so the error starts there and falls as the row moves. At sunset it returns to 0° in the `NIGHT` state. Both moves are expected, and neither is in the figures above.

| Test | Sunrise: largest error | Time above 1.5° | Sunset: largest error | Time above 1.5° | RMS with sunrise included |
|---|---|---|---|---|---|
| NT-01 | 3.3° | 16.0 s | 4.2° | 5.5 s | 0.61° |
| NT-02 | 10.0° | 22.5 s | 29.3° | 55.5 s | 0.73° |
| NT-03a | 10.0° | 28.5 s | 30.6° | 58.0 s | 0.79° |
| NT-03b | 10.0° | 28.5 s | 31.7° | 60.0 s | 0.66° |

With sunrise included, the RMS stays under the 1.0° limit on all four days.

### Correction to earlier versions of this report

Earlier versions reported peaks of 2.7° to 4.7° and blamed the speed of the motor. Both were wrong. While the motor was off, the test runner moved the simulated clock up to 60 s between PLC reads, and the target kept moving in that time. The motor is about six times faster than the target even at its fastest. The runner now advances at most 6 s during the day, which is the resolution of the clock register.

## Target speed (REQ-05)

On the 10° slope the target reaches 4.59 to 5.29°/min for one or two minutes when morning backtracking ends. The requirement is 3°/min, so it is **not met** there. It is met on flat ground. This is a property of the target angle, not of the control: the motor can move at about 30°/min. It is checked by `test_e1_4_sloped_backtracking_rate_and_req05_audit` in [`test_tracking.py`](test_tracking.py).

## Motor starts (REQ-04)

The first version of the control used the same 0.80° threshold on both sides of the target and made more than 300 starts per day. The current version starts at 1.20° of error and stops 0.75° ahead of the target, so each movement covers about 2°.

## Simulation speed (REQ-17)

**Simulink, NT-04: not met.** The same 10 minutes of tracking were run at 1×, 5× and 10×:

| | 1× | 5× | 10× |
|---|---|---|---|
| RMS difference from the 1× run | – | 1.12° | 1.32° |
| Maximum difference | – | 2.38° | 2.95° |
| Difference at the end | – | 0.18° | 1.54° |
| Motor starts | 2 | 87 | 72 |
| Time it should take | 600 s | 120 s | 60 s |
| Time it took | 768 s | 189 s | 96 s |

**The 1× run was not exactly real time.** It took 768 s for 600 simulated seconds, because each exchange between MATLAB and the PLC takes about 64 ms instead of 50 ms. The PLC clock therefore ran about 28% faster than the model. The 1× run made only 2 motor starts and did not hunt, so it is still a usable reference, but the differences above are measured against that run and not against perfect real time.

At 5× and 10× the motor hunts around the target. The delay of the MATLAB Modbus link is multiplied by the speed, and the motor overshoots by more than the control tolerates. Making the link wait for a full PLC scan was tried: it did not bring 5× or 10× inside the limit and made every run slower, so it was not kept. **Use Simulink with the PLC only at 1×.**

An earlier version of this test lasted 20 s, gave 0.4875° and was reported as a pass. It was too short to show the hunting. The comparison at 10× and 60× that REQ-17 gives as an example has not been done: 60× means 3 simulated seconds per PLC scan, in which the row moves 1.5°.

**Python runner: met for the step scheme it uses.** The 24-hour tests use 5× steps while the motor moves. Unlike the Simulink link, this runner waits for the PLC after each step. Over the same 10 minutes it differs from its own real-time run by 0.33° RMS, with 1 motor start in each, and a maximum error of 1.31° against 1.27° ([`e5_python_pacing.json`](e5_python_pacing.json)). To repeat it: `python tests/run_e5_normal_sil.py --pacing-check`.
