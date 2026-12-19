# Integrated SiL Start-Up Guide — Simulink + OpenPLC v4 + FUXA (Task E5.1)

> **Security notice:** Modbus TCP on `127.0.0.1:502` has no authentication or encryption. All containers bind exclusively to `127.0.0.1` for local Software-in-the-Loop testing.

---

## 1. Exact Start-Up Order

Run the following steps in order from the repository root (`c:\Users\Pedro\Documents\fv-tracking`):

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
    --host 127.0.0.1 --port 8443 --user openplc --password openplc --yes
```
Confirm output ends with `PLC started. Upload complete.`

### Step 3 — Load & Open FUXA SCADA
*(Project persists in `scada/fuxa_appdata/project.fuxap.db`; re-deploy anytime via)*
```powershell
.\.venv\Scripts\python.exe -m scada.build_fuxa_project
```
Open **`http://127.0.0.1:8081`** in a browser. FUXA's 1-second server script (`scada_heartbeat_tick`) automatically keeps `%MW13` alive.

### Step 4 — Start Simulink Closed-Loop Model (`model/solar_tracker_sil.slx`)
In MATLAB (with working directory set to the repository root):
```matlab
addpath('model');
p = tracker_params();
theta_init_deg = -10.0;   % Initial tracker angle [deg]
sil_start_min  = 435.0;   % 07:15 local time [min]
sil_day_sel    = 0;       % 0=Mar20, 1=Jun21, 2=Sep22, 3=Dec21
sil_slope_mode = 1;       % 0=Flat (0 deg), 1=Sloped (+10 deg)
sil_accel_x    = 1;       % 1=real-time, 5=5x accelerated
sil_comm_dt    = 0.25;    % Modbus exchange interval [s simulated]
open_system('solar_tracker_sil');
```
Press **Run** in Simulink (or run `model/run_e5_nt4_pacing.m` for `1×`/`5×` Simulink pacing, `.\.venv\Scripts\python.exe tests/run_e5_normal_sil.py` for full 24 h closed-loop normal sweeps, and `.\.venv\Scripts\python.exe tests/run_e5_fault_sil.py` for fault & safety validation).

---

## 2. Pacing & Acceleration Guidelines
* **Interactive / Fault Demos:** Use `PacingRate = 1` (`sil_accel_x = 1`, `sil_comm_dt = 0.05 s`) or `PacingRate = 5` (`sil_accel_x = 5`, `sil_comm_dt = 0.25 s`). Verified `1×` vs. `5×` active-slew `TRACKING` trajectory agreement (`NT-04`): **`0.4875°` RMS** (`REQ-17 ≤ 0.50°`).
* **Full 24-Hour Day Runs:** Use the hybrid live-SiL runner (`tests/run_e5_normal_sil.py`), which executes exact `5 ms` RK4 plant dynamics + `50 ms` OpenPLC Modbus closed-loop scans whenever the motor is active and steps stationary self-locked intervals cleanly in `~2.8 min` wall time per simulated 24-hour day.
* **Watchdog Separation:** Plant (`3.0 s`) and SCADA (`5.0 s`) heartbeat watchdogs run on **wall-clock time**, whereas wind dwell (`600 s`) and fault debounce (`2–5 s`) scale cleanly by `sil_accel_x`.
