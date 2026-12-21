# Solar tracker control for sloped ground

Control system for a single-axis solar tracker on sloped ground: the sun-tracking algorithm, a virtual PLC with wind and fault protection, a SCADA, and a dynamic model of the tracker.

**Everything here is simulation (software-in-the-loop). No hardware was built.** The controller electronics exist only as a [written specification](electronics/e6_1_electronics_spec.md).

![SCADA overview during a simulated day](docs/evidence/e4_fuxa_overview_screen.png)

## The problem

When one row of panels stands higher than the next, the usual backtracking formula for flat ground no longer avoids shade. This project uses a slope-aware version and runs it on an industrial-style controller that also has to protect the tracker from wind, jams, sensor failures and lost communication.

The site is hypothetical: the climate of Yura (Arequipa, Peru) with an assumed 10° slope. It does not describe any existing plant.

## Results

| Result | Value | Source |
|---|---|---|
| Shade between rows, slope-aware vs flat backtracking | 0 vs 667 hours per year | [energy analysis](docs/real_plant_comparison.md) |
| Annual energy vs a fixed structure | +18.11% | [energy analysis](docs/real_plant_comparison.md) |
| Annual energy vs flat backtracking | +4.09% (+0.63% to +8.73%, depending on the shading model) | [energy analysis](docs/real_plant_comparison.md) |
| Tracking error over 24 h, four days, after the sunrise move | 0.61–0.76° RMS (limit 1.0°) | [normal tests](tests/normal_tests.md) |
| Motor starts | 89–97 per day (limit 120) | [normal tests](tests/normal_tests.md) |
| Stow from 55° against 19 m/s wind | 120 s (limit 130 s) | [fault tests](tests/fault_tests.md) |
| Stow with the SCADA stopped | from 38° to 0° in 81 s | [fault tests](tests/fault_tests.md) |
| Fault scenarios | 9 of 9 pass | [fault tests](tests/fault_tests.md) |
| Sun position vs a real plant in Colorado | 0.13–0.23° mean error at midday on 10 of 11 days | [real plant](docs/real_plant_comparison.md) |

### Requirements that are not fully met

- **Maximum tracking error (1.5°):** two of the four days reach 1.52° and 1.53°, for 0.3 s or less. The clock value the PLC receives only advances every 6 s. This leaves out sunrise, when the row takes 16 to 29 s to reach its first position.
- **Target speed on the slope (3°/min):** it reaches 4.6 to 5.3°/min for one or two minutes when morning backtracking ends. The motor can follow it.
- **Accelerated Simulink runs (0.5°):** at 5× they differ from the 1× run by 1.12° RMS, so Simulink should only be used with the PLC at 1×. Even that run was 28% slower than real time. The 24-hour tests use the Python runner, which was checked separately.

Details are in the [normal test report](tests/normal_tests.md).

The full list of 18 requirements is in [docs/requirements.md](docs/requirements.md).

## How it works

```mermaid
flowchart LR
    PY["Python<br/>sun position and target angles"] -- "1-minute tables" --> PLC["OpenPLC<br/>states, motor control, protections"]
    PLANT["Tracker model<br/>Simulink or Python"] -- "angle, wind, current" --> PLC
    PLC -- "motor command" --> PLANT
    SCADA["FUXA SCADA<br/>screens, alarms, commands"] -- "commands" --> PLC
    PLC -- "state, alarms" --> SCADA
```

- **PLC:** OpenPLC Runtime v4, Structured Text, 50 ms scan. All the protections live here, so the tracker stays protected if the SCADA goes down. Priority is fault, then wind, then everything else; [the reasons are written down](docs/plc_design.md#why-a-fault-has-priority-over-wind).
- **Tracker model:** 24 V motor, self-locking worm gear with 0.40° backlash, a row of 28 modules, wind load, sensors with noise, and faults that can be switched on.
- **Which model each test uses:** the 24-hour and fault tests run a Python version of the Simulink model. The reason is time: connected to the PLC, Simulink would need about 31 hours for one simulated day, and running it faster gives invalid results. The Python version takes about 9 minutes. Both give the same motion within 0.002° RMS ([parity test](tests/test_plant_parity.py)). Only test NT-04 connects Simulink itself to the PLC.
- **Communication:** Modbus TCP, with one writer per register ([variable map](docs/variable_map.md)).

## Limitations

- The model parameters come from formulas, datasheet-type values and assumptions. They were not measured on a tracker.
- The wind load is quasi-static. It does not include vibration or galloping.
- The PLC holds tables for four days of the year, not the full year.
- The real-plant comparison covers midday tracking only. That plant does not backtrack, so it says nothing about the slope algorithm.
- Modbus TCP has no password or encryption. The containers listen only on `127.0.0.1`; do not expose them to a network.

## Run it

You need Windows, Docker Desktop, Python 3.12 and the OpenPLC command-line tool. MATLAB R2026a with Simulink is needed only for the Simulink tests.

```powershell
python -m venv .venv
.\.venv\Scripts\pip install -r requirements.txt
docker compose up -d --build

# Load the PLC program and the SCADA project
& "$env:LOCALAPPDATA\Programs\openplc-cli\openplc-cli.cmd" upload .\plc\solar_tracker_plc `
    --host 127.0.0.1 --port 8443 --user openplc --password openplc --yes
.\.venv\Scripts\python.exe -m scada.build_fuxa_project

# Automated tests (about 2 minutes), fault tests (about 5) and 24-hour tests (about 40)
.\.venv\Scripts\python.exe -m pytest
.\.venv\Scripts\python.exe tests/run_e5_fault_sil.py
.\.venv\Scripts\python.exe tests/run_e5_normal_sil.py
```

The SCADA opens at <http://127.0.0.1:8081>. The [start-up guide](docs/startup_guide.md) covers the Simulink runs.

## Repository

| Folder | Contents |
|---|---|
| `tracking/` | Sun position, backtracking, energy and real-plant analysis |
| `model/` | Simulink tracker model and its validation |
| `plc/` | PLC program and the script that generates it |
| `scada/` | FUXA project and data export |
| `tests/` | Automated tests, test reports and saved results |
| `docs/` | Requirements, design, decisions and evidence |

## Licence and sources

The code is under the [MIT licence](LICENSE).

- Slope-aware backtracking: Anderson and Mikofski (2020), *Slope-Aware Backtracking for Single-Axis Trackers*, NREL/TP-5K00-76626.
- Real plant data: DOE/NREL PVDAQ, system 9068 (`SR_CO`), CC-BY-4.0.
- Weather: PVGIS typical meteorological year, European Commission JRC.
- Wind reference: Peru, Norma E.020, article 12 (75 km/h).
- Tools: OpenPLC, FUXA, pvlib, pymodbus, MATLAB/Simulink.
