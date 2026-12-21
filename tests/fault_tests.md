# Fault and safety test report (Task E5.3)

Run on 2026-12-20 with [`tests/run_e5_fault_sil.py`](run_e5_fault_sil.py). Results: [`tests/e5_fault_results.json`](e5_fault_results.json).

**What was running**

- **Tracker:** Python version of the plant model, with the parameters of [`model/tracker_params.m`](../model/tracker_params.m). It matches the Simulink model within 0.002° RMS ([parity test](test_plant_parity.py)). Simulink itself was not used in these tests: they share the runner of the 24-hour tests, which is in Python because Simulink is too slow for them ([decision log](../docs/decision_log.md)).
- **PLC:** OpenPLC Runtime v4 in Docker, 50 ms scan.
- **SCADA:** FUXA in Docker.

Times are simulated seconds unless stated otherwise.

## Summary

| Test | Scenario | Requirements | Result | Verdict |
|---|---|---|---|---|
| FT-01 | 19 m/s gust from 55°, 15 min of changing wind, 600 s wait | REQ-03, 07, 08 | Stow in 120 s; no early exit and 0 motor starts in 900 s of 12–15 m/s wind; exit after 599.4 s | **PASS** |
| FT-02 | Blocked motor, 16 A | REQ-10, 15 | Fault in 2.1 s; reset rejected while the jam is active | **PASS** |
| FT-03 | Inclinometer frozen / out of range, wind sensor out of range | REQ-11 | 5.24 s / 0.27 s / 0.49 s | **PASS** |
| FT-04 | Limit switch pressed while moving | REQ-12 | Motor command at zero in 29.8 ms (median) and 36.5 ms (worst of 10), real time | **PASS** |
| FT-05 | Plant communication lost; SCADA container stopped | REQ-13 | Fault in 3.05 s; with the SCADA stopped, full stow from 37.61° in 81.25 s | **PASS** |
| FT-06 | Invalid operator orders | REQ-15 | +70° rejected (code 1); manual mode in wind rejected (code 2) | **PASS** |
| FT-07 | PLC container restarted at mid-day | REQ-14 | Starts in `START` with the motor off, tracking again after 1.99 s (real time) | **PASS** |
| FT-08 | Motor jam during a wind stow | Priority | Fault takes over in 2.32 s, motor off | **PASS** |
| FT-09 | Leaving a pressed limit switch | REQ-12 | From 60° to 57.98° in 17 s at 30% drive; same on the East side | **PASS** |

![Fault test results](figures/e5_fault_tests.png)

## Notes on each test

### FT-01: wind gust, changing wind and waiting time

The row starts at 55°, the worst case of REQ-03, with 19 m/s wind pushing against the movement. REQ-03 asks for 130 s at 18 m/s.

After the stow, the wind alternates between 12 and 15 m/s every 10 s for 15 simulated minutes, as REQ-08 asks. Both values are above the 11 m/s exit threshold. The PLC stays in wind protection, the motor never restarts, and the row stays within 0.29° of flat. The wind then drops to 6 m/s and the PLC waits the full 600 s.

### FT-02: blocked motor

The current is clamped at 16 A, above the 12.75 A threshold. `FAULT_RESET` is rejected with code 5 while the current stays high. After it clears, the reset works and the PLC returns to tracking.

### FT-03: sensor faults

- **Frozen inclinometer:** detected because the motor runs and the angle does not change.
- **Inclinometer out of range (+99.99°):** the bad reading does not enter the angle filter, which stays at 1.53°.
- **Wind sensor out of range:** the PLC goes to wind protection, not to fault, because it can still move safely.

### FT-04: limit switch

Ten trials, each with the motor at full command. The time runs from just before the Modbus write until the first read that shows `FAULT` with zero command. It includes one PLC scan and the Modbus round trips, so the PLC itself is faster than the figures shown.

### FT-05: lost communication

The FUXA container is really stopped with `docker stop`. The PLC raises a warning after 7.5 s (including the time Docker takes to stop it), keeps tracking, and completes the stow by itself when the gust arrives. The warning clears when FUXA starts again.

### FT-08: two faults at once

The jam starts while the row is stowing. Fault has priority over wind, so the motor stops. The reasons and the remaining risk are in [`docs/plc_design.md`](../docs/plc_design.md#why-a-fault-has-priority-over-wind).

### FT-09: leaving a limit switch

The row starts resting on the switch, on each side in turn:

1. `FAULT_RESET` is rejected (code 5), because the switch is still pressed.
2. `LIMIT_ESCAPE` is rejected (code 7), because the alarm is not acknowledged.
3. After the acknowledgement, the row moves away at 30% drive and stops 2° after the switch releases. The state stays `FAULT`.
4. `FAULT_RESET` is accepted and the PLC returns to tracking.

The escape stops in each of these cases:

| Case | Result |
|---|---|
| Overcurrent | Stops after 2 s |
| Row blocked | Stops after 4.5 s (frozen-inclinometer check) |
| Opposite switch also pressed | Stops at once |
| SCADA container stopped | Stops 4.31 s (real time) after the `docker stop` command, at 59.67° |
| Switch reads pressed at 20° | Command rejected (code 7), no movement |

## SCADA record

The test exports what FUXA recorded during the 4 minutes of this run: [`scada_trends.csv`](../scada/exports/scada_trends.csv) (313 rows) and [`scada_alarms_history.csv`](../scada/exports/scada_alarms_history.csv) (88 alarm records).
