# Integrated SiL Start-Up Guide — Simulink + OpenPLC v4 + FUXA (Task E5.1)

> **Security notice:** Modbus TCP on `127.0.0.1:502` has no authentication or encryption. All containers bind exclusively to `127.0.0.1` for local Software-in-the-Loop testing.

---

## 1. Exact Start-Up Order

Run the following steps in order from the repository root:

### Step 1 — Start Docker Stack (OpenPLC Runtime v4 + FUXA SCADA)
```powershell
docker compose up -d --build
docker compose ps
```
Verify both containers are **Up**:
* `fv-openplc-runtime`: `127.0.0.1:502` (Modbus TCP), `127.0.0.1:8443` (HTTPS REST API)
* `fv-fuxa-scada`: `http://127.0.0.1:8081` (SCADA Web UI, `modbus-serial` pre-installed)

### Step 2 — Upload & Start the PLC Program (`plc/solar_tracker_plc`)
*(Required on first launch or after recreating the OpenPLC container.)*
```powershell
& "$env:LOCALAPPDATA\Programs\openplc-cli\openplc-cli.cmd" upload .\plc\solar_tracker_plc `
    --host 127.0.0.1 --user openplc --password openplc --create-user --yes
```
Confirm output ends with `PLC started. Upload complete.`

### Step 3 — Load & Open FUXA SCADA
*(Project persists in `scada/fuxa_appdata/project.fuxap.db`; re-deploy anytime via)*
```powershell
.\.venv\Scripts\python.exe -m scada.build_fuxa_project
```
Open **`http://127.0.0.1:8081`** in a browser. The style of the screens is described in [`DESIGN.md`](DESIGN.md). FUXA's 1-second server script (`scada_heartbeat_tick`) automatically keeps `%MW13` alive.

### Step 4 — Start Simulink Closed-Loop Model (`model/solar_tracker_sil.slx`)
In MATLAB (with working directory set to the repository root):
```matlab
addpath('model');
p = tracker_params();
theta_init_deg = -10.0;   % Initial tracker angle [deg]
sil_start_min  = 435.0;   % 07:15 local time [min]
sil_day_sel    = 0;       % 0=Mar20, 1=Jun21, 2=Sep22, 3=Dec21
sil_slope_mode = 1;       % 0=Flat (0 deg), 1=Sloped (+10 deg)
sil_accel_x    = 1;       % longest step with the motor off, 1..120 (use 1 for wind and fault tests)
sil_comm_dt    = 0.05;    % Modbus exchange interval [s simulated], one PLC scan
open_system('solar_tracker_sil');
```
Press **Run** in Simulink (`model/run_e5_nt4_pacing.m` repeats the speed comparison of `NT-04`; use `.\.venv\Scripts\python.exe tests/run_e5_normal_sil.py` for the 24-hour tests and `.\.venv\Scripts\python.exe tests/run_e5_fault_sil.py` for the fault tests).

---

## 2. Pacing & Acceleration Guidelines
* **Interactive / Fault Demos:** Use `PacingRate = 1` (`sil_accel_x = 1`, `sil_comm_dt = 0.05 s`). To go faster, turn pacing off and raise `sil_accel_x` up to `120`; keep `sil_comm_dt` at `0.05`. The movement is the same as at 1× (`NT-04`, see `tests/normal_tests.md`). `run_e5_nt4_pacing('day')` runs a full day in about 86 minutes.
* **24-hour days:** use the Python runner, `python tests/run_e5_normal_sil.py`. It runs five days at the same time on separate PLCs, repeats them with a sensor error, takes about 40 minutes in total, and compares its step scheme with real time (`0.06°` RMS over 10 min).
* **Watchdog Separation:** Plant (`3.0 s`) and SCADA (`5.0 s`) heartbeat watchdogs run on **wall-clock time**, whereas wind dwell (`600 s`) and fault debounce (`2–5 s`) scale cleanly by `sil_accel_x`.

---

## Redraw the figures and the results page

From the saved results, without running any test:

```powershell
.\.venv\Scripts\python.exe -m tracking.generate_e1_artifacts --figures-only
.\.venv\Scripts\python.exe tests/run_e5_normal_sil.py --plot-only
.\.venv\Scripts\python.exe tests/run_e5_fault_sil.py --plot-only
.\.venv\Scripts\python.exe docs/generate_evidence_photos.py --figures-only
.\.venv\Scripts\python.exe docs/build_showcase.py
```

Without `--figures-only`, `generate_evidence_photos.py` also takes the SCADA screenshots (about 5 minutes; it moves the tracker on the main PLC).
