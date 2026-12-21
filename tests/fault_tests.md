# Fault and safety test report (Task E5.3)

Run with [`tests/run_e5_fault_sil.py`](run_e5_fault_sil.py). Results: [`tests/e5_fault_results.json`](e5_fault_results.json).

**What was running**

- **Tracker:** Python version of the plant model ([`sil_loop.py`](sil_loop.py)), with the parameters of [`model/tracker_params.m`](../model/tracker_params.m). It matches the Simulink model within 0.002° RMS ([parity test](test_plant_parity.py)). Simulink itself was not used in these tests ([why](../docs/decision_log.md)).
- **PLC:** OpenPLC Runtime v4 in Docker, 50 ms scan. FT-01, FT-10 and most of FT-09 ran on their own PLCs at the same time; the rest on the main PLC, connected to FUXA.
- **Time:** simulated seconds counted in PLC scans, unless stated otherwise. A time is accepted only if it is at least the required one.

## Summary

| Test | Scenario | Requirements | Result | Verdict |
|---|---|---|---|---|
| FT-01 | 19 m/s gust from 55°, 15 min of changing wind, 600 s wait | REQ-03, 07, 08 | Stow in 119.5 s; 0 motor starts in 900 s of 12–15 m/s wind; tracking again after 600 s | **PASS** |
| FT-02 | Blocked motor, 16 A | REQ-10, 15 | Fault 2 s after the overcurrent starts | **PASS** |
| FT-03 | Inclinometer frozen, row not moving, sensors out of range | REQ-11 | 5 s / 5 s / 0.3 s (inclinometer) and 0.5 s (anemometer) | **PASS** |
| FT-04 | Limit switch pressed while moving | REQ-12 | Motor command at zero in 22.7 ms (median) and 45.9 ms (worst of 10), real time | **PASS** |
| FT-05 | Tracker communication lost; SCADA container stopped | REQ-13 | Fault in 3 s; with the SCADA stopped, full stow from 37.51° in 80.5 s | **PASS** |
| FT-06 | Invalid operator orders | REQ-15 | +70° rejected (code 1); manual mode in wind rejected (code 2) | **PASS** |
| FT-07 | PLC container restarted: healthy, with a fault, in wind | REQ-14 | Check of 2 s before moving; never moves with the fault; starts stowed at 13 m/s | **PASS** |
| FT-08 | Motor jam during a wind stow | Priority | Fault takes over in 2.05 s, motor off | **PASS** |
| FT-09 | Leaving a pressed limit switch | REQ-12 | From 60° to 58.01° in 16.75 s at 30% drive; same on the East side | **PASS** |
| FT-10 | Sustained wind, and anemometer faults | REQ-07, 08, 11 | Stow after 3 s of 15 m/s; 600 s wait after a sensor fault; frozen sensor detected in 603 s | **PASS** |

![Fault test results](figures/e5_fault_tests.png)

## Notes on each test

### FT-01: wind gust, changing wind and waiting time

The row starts at 55°, the worst case of REQ-03, with 19 m/s wind pushing against the movement. REQ-03 asks for 130 s at 18 m/s. The wind then alternates between 12 and 15 m/s every 10 s for 15 minutes, as REQ-08 asks. The motor never restarts and the row stays within 0.29° of flat. With 6 m/s, the PLC waits the full 600 s.

### FT-02: blocked motor

After the fault the motor is off and its current is zero, so **the PLC cannot tell whether the row is still blocked**. A reset with the jam still there is accepted. The motor tries again and the fault returns 4.05 s after the reset (2 s of start check plus 2 s of overcurrent). The operator must check the row first. Earlier versions of this report said that this reset was rejected; that only happens if the current reading itself stays high, which is also tested here (code 5).

### FT-03: sensor faults

- **Frozen inclinometer:** fault in 5 s.
- **Row that does not move, with a normal noisy inclinometer and no overcurrent:** fault in 5 s. The earlier PLC version did not detect this case.
- **Inclinometer out of range (+99.99°):** the bad reading does not enter the angle filter, which stays at 1.53°.
- **Anemometer out of range:** the PLC goes to wind protection, not to fault, because it can still move safely.

### FT-04: limit switch

Ten trials with the motor at full command, each at a random moment of the PLC scan. The time runs from just before the Modbus write until the read that shows `FAULT` with zero command.

### FT-05: lost communication

The FUXA container is really stopped with `docker stop`. The PLC raises a warning 5.55 s after the stop command, keeps tracking, and completes the stow by itself when the gust arrives. The warning clears when FUXA starts again.

### FT-07: PLC restart

| Case | Result |
|---|---|
| Healthy, with `SET_AUTO` sent at once | Stays in `START` for 2 s with the motor off, then tracks. The operator wind stow that was active before the restart is **lost** |
| Inclinometer out of range, with `SET_AUTO` | `START`, then `FAULT`. Never tracks; the reset is rejected (code 5) |
| Wind at 13 m/s | `START`, then wind protection with the full 600 s wait |

[What a restart forgets](../docs/plc_design.md#5-restart-and-scada-loss) is listed in the PLC design.

### FT-08: two faults at once

The jam starts while the row is stowing. Fault has priority over wind, so the motor stops. The reasons and the remaining risk are in [`docs/plc_design.md`](../docs/plc_design.md#why-a-fault-has-priority-over-wind).

### FT-09: leaving a limit switch

On each side: the reset is rejected (code 5) while the switch is pressed, and the escape is rejected (code 7) until the alarm is acknowledged. Then the row moves away at 30% drive, stops 2° after the switch releases, and the reset is accepted. The first cause of the fault stays on record through the rejected orders.

| Case | Result |
|---|---|
| Jam | Stops after 2.25 s |
| Row not moving, noisy inclinometer, 5 trials | Stops after 5 s |
| Opposite switch also pressed | Stops at once |
| SCADA container stopped | Stops 5.65 s after the `docker stop` command, at 59.55° |
| Switch reads pressed at 20° | Command rejected (code 7), no movement |

### FT-10: wind entry and anemometer faults

- 15 m/s for 2.5 s is ignored; the stow starts after 3 s.
- After a sensor fault, the row stays stowed for 5 min at 13.5 m/s and then waits 600 s of calm wind.
- A reading frozen at 6.3 m/s is detected after 603 s. A sensor stuck near zero is [not detected](../docs/plc_design.md#4-fault-and-wind-diagnostics-what-they-see-and-what-they-miss).

## SCADA record (REQ-16)

FUXA recorded 19 alarms in the 3.7 minutes of the tests on the main PLC, all of them from this run: [`scada_alarms_history.csv`](../scada/exports/scada_alarms_history.csv) and [`scada_trends.csv`](../scada/exports/scada_trends.csv) (285 rows).

| Alarm | Records |
|---|---|
| ALM_01_OVERCURRENT | 3 |
| ALM_02_INCL_OOR | 1 |
| ALM_03_INCL_FROZEN | 4 |
| ALM_04_LIMIT_EAST | 1 |
| ALM_05_LIMIT_WEST | 2 |
| ALM_06_PLANT_COMM | 1 |
| ALM_07_WIND_OOR | 1 |
| ALM_08_HIGH_WIND | 3 |
| ALM_09_SCADA_COMM | 1 |
| ALM_10_CMD_REJECTED | 2 |

Some records come from the pauses between two tests, when the PLC receives no data.

The record published before 2026-12-21 had 88 alarms, but only 4 were from its run, and it had no overcurrent or inclinometer alarms.
