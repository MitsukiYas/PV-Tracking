# Solar tracker control for sloped ground

Control system for a single-axis solar tracker on sloped ground: the sun-tracking algorithm, a virtual PLC with wind and fault protection, a SCADA, and a dynamic model of the tracker.

**Everything here is simulation (software-in-the-loop). No hardware was built.** The controller electronics exist only as a [written specification](electronics/e6_1_electronics_spec.md).

![The usual formula shades the rows on a hillside; the slope-aware one does not](tracking/figures/e1_4_sloped_ground_comparison.png)

**[Results page](docs/index.html)**, with an interactive section of the hillside: download the repository and open it in a browser, because GitHub shows only its code.

![SCADA overview during a simulated day](docs/evidence/e4_fuxa_overview_screen.png)

## The problem

When one row of panels stands higher than the next, the usual backtracking formula for flat ground no longer avoids shade. This project uses a slope-aware version and runs it on an industrial-style controller that also has to protect the tracker from wind, jams, sensor failures and lost communication.

The site is hypothetical: the climate of Yura (Arequipa, Peru) with an assumed 10° slope, which is steep for a solar plant. It does not describe any existing plant.

## Results

| Result | Value | Source |
|---|---|---|
| Shade between rows with the ideal angle, slope-aware vs flat backtracking | 0 vs 507 hours per year | [energy analysis](docs/real_plant_comparison.md) |
| Annual energy vs a fixed structure, net of its own consumption | +19.3% (+16.4% with another way of estimating the direct light) | [energy analysis](docs/real_plant_comparison.md) |
| Annual energy vs flat backtracking | +3.9% (+1.4% to +7.3%, depending on the shading model) | [energy analysis](docs/real_plant_comparison.md) |
| Tracking error over 24 h, after the sunrise move (5 runs on 4 dates) | 0.53° RMS (limit 1.0°) | [normal tests](tests/normal_tests.md) |
| Maximum tracking error in those runs | 1.27°, or 1.49° with the inclinometer 0.3° off (limit 1.5°) | [normal tests](tests/normal_tests.md) |
| Motor starts | 107–115 per day (limit 120) | [normal tests](tests/normal_tests.md) |
| Stow from 55° against 19 m/s wind | 120 s (limit 130 s) | [fault tests](tests/fault_tests.md) |
| Stow with the SCADA stopped | from 38° to 0° in 80 s | [fault tests](tests/fault_tests.md) |
| Fault scenarios | 10 of 10 pass | [fault tests](tests/fault_tests.md) |
| Sun position vs a real plant in Colorado | 0.13–0.23° mean error at midday on 10 of 11 days, **after correcting its tracker clock by 1 hour** (about 24° without it) | [real plant](docs/real_plant_comparison.md) |

### Requirements

All 18 requirements are met in simulation. Two of them with conditions that matter:

- **Tracking error (1.5°):** with the inclinometer 0.3° off, the worst it may be, the error reaches 1.49°, almost without margin. A sudden reversal of a strong wind can pass the limit for some seconds.
- **Accelerated Simulink (0.5°):** the runs match the 1× run exactly, but 120× is only the longest step. A full day averages 17×.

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
- **Which model each test uses:** the 24-hour and fault tests run a Python version of the Simulink model. The reason was time: when they were made, Simulink with the PLC needed about 31 hours for one simulated day. It now takes 86 minutes, and a full day in Simulink agrees with the Python one ([NT-04](tests/normal_tests.md#simulation-speed-req-17)). Both give the same motion within 0.002° RMS ([parity test](tests/test_plant_parity.py)). Only test NT-04 connects Simulink itself to the PLC.
- **Communication:** Modbus TCP, with one writer per register ([variable map](docs/variable_map.md)).

## Limitations

- The motor, gearbox, friction and wind coefficients are assumptions, without datasheets or measurements ([sources](docs/model_validation.md#5-sources-and-what-is-still-missing)).
- The wind load is quasi-static. Real trackers can become unstable in wind at low tilt, so 0° is not necessarily the safest position.
- The PLC does not detect an anemometer stuck near zero or reading low, and it cannot see a jam while the motor is off. A restart forgets the operator stow ([details](docs/plc_design.md#4-fault-and-wind-diagnostics-what-they-see-and-what-they-miss)).
- The PLC holds tables for four days of the year, not the full year. At the end of morning backtracking the target is up to 4° from the ideal angle for a few minutes, because its speed is limited.
- The control stops the row slightly ahead of its target, so the moving row has some shade: about 50 minutes per day on the slope. The energy figures do not include it. On a clear day it costs 1.2% to 1.6% with half-cut modules ([details](tests/normal_tests.md#shade-on-the-row-as-it-really-moves)).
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
    --host 127.0.0.1 --user openplc --password openplc --create-user --yes
.\.venv\Scripts\python.exe -m scada.build_fuxa_project

# Automated tests (about 7 minutes), fault tests (about 4) and 24-hour tests (about 15)
.\.venv\Scripts\python.exe -m pytest
.\.venv\Scripts\python.exe tests/run_e5_fault_sil.py
.\.venv\Scripts\python.exe tests/run_e5_normal_sil.py
```

The tests start extra PLC containers by themselves and remove them at the end ([`tests/plc_pool.py`](tests/plc_pool.py)).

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
- Weather: PVGIS typical meteorological year (ERA5, 2005–2023), European Commission JRC. A copy is in `tracking/`.
- Slopes and row spacing of real plants: García Salinas et al. (2025), *Optimal pyranometer placement in bifacial PV plants on complex terrain*, Solar Energy 302, 114056, [doi:10.1016/j.solener.2025.114056](https://doi.org/10.1016/j.solener.2025.114056); Figgis et al. (2025), *Review of unmanned ground vehicles for PV plant inspection*, Solar Energy 291, 113404, [doi:10.1016/j.solener.2025.113404](https://doi.org/10.1016/j.solener.2025.113404); Kenermora Solar III (2024), executive project of the Torrentenergy 4 plant, Turís (Valencia).
- Wind: Norma Técnica E.020 *Cargas*, Peru, article 12.3 (minimum design speed of 75 km/h).
- Monitoring: IEC 61724-1:2021, *Photovoltaic system performance – Part 1: Monitoring*.
- Losses: Dobos (2014), *PVWatts Version 5 Manual*, NREL/TP-6A20-62641.
- Tools: OpenPLC, FUXA, pvlib, pymodbus, MATLAB/Simulink.
