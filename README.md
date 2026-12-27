

https://github.com/user-attachments/assets/4c16f6ee-8155-4dbf-b574-c9095867affb



# VRODH

**Real-Time 6-DOF STOBAR Carrier Recovery Simulator, Automated LSO Telemetry Grader & Predictive Deck-Motion Compensation (ACLS) Benchmark**

VRODH models naval fighter carrier approaches onto an INS Vikrant-class pitching angled flight deck using real 6-DOF aerodynamic flight dynamics (**JSBSim**), multi-harmonic Sea State 3–5 deck kinematics, a 60 Hz **FastAPI + WebSocket** simulation core, a monochrome perspective-projected **Fighter HUD / IFLOLS ("Meatball")** in **React + HTML5 Canvas**, and an automated 5-phase **Landing Signal Officer (LSO)** grading engine.

![VRODH Cockpit HUD](docs/hud_ss5_comp.png)



---

## Engineering Architecture

```text
[Keyboard FBW / ACLS Commands]
             │ WebSocket (60 Hz)
             ▼
┌────────────────────────────────────────────────────────────────┐
│              FastAPI 60 Hz Simulation Core (NED)               │
│  1. JSBSim 1.3.3 6-DOF Fighter Dynamics + PI+D FBW Loop        │
│  2. Carrier Deck Kinematics (Sea States 3–5 + 28 kt WOD)       │
│  3. Predictive ACLS (BASE vs. Deck-Motion Compensated COMP)    │
│  4. Tailhook, Ramp-Clearance & 4-Wire Arrestment Physics       │
│  5. 20 Hz Flight Recorder + Automated 5-Phase LSO Grader       │
└────────────────────────────────────────────────────────────────┘
             │ WebSocket Telemetry Stream (~60 Hz)
             ▼
┌────────────────────────────────────────────────────────────────┐
│           React + TypeScript + HTML5 Canvas Cockpit            │
│  • 3D-to-2D Perspective Projection (Near-Plane Clipped)        │
│  • Pitch Ladder, Velocity Vector, AoA E-Bracket & IFLOLS Ball  │
│  • LSO Debrief Console (Glideslope, Lineup & Deck Heave Plots) │
└────────────────────────────────────────────────────────────────┘
```

### Coordinate Frame & Carrier Geometry
* **Frame:** Aerospace North-East-Down (**NED**), metric SI units (`m`, `m/s`, `rad`).
* **Angled Deck:** 200 m × 26 m strip angled **-9.5° (port)**, 18.0 m calm-water deck elevation, **28 kt Wind Over Deck** (16 kt ship speed + 12 kt natural headwind).
* **Arresting Gear:** 4 cables spaced 12 m apart (`46 m`, `58 m`, `70 m`, `82 m` forward of the stern ramp), with a **3.5°** inertially stabilized optical glideslope aimed at `64 m` (midpoint between Wires #2 and #3).
* **Airframe Geometry:** Explicit body-frame offsets for pilot eye, main landing gear, and extended tailhook (`4.35 m` nominal hook-to-eye vertical offset) for centimeter-level stern-ramp clearance and relative deck-closing sink rate checks (`7.2 m/s` structural limit).

---

## Sea-State Deck Kinematics (60s Envelope)

| Sea State | WOD | Ramp Min Alt | Ramp Max Alt | Total Vertical Swing | Peak Ramp Velocity |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **Sea State 3 (Slight)** | 28.0 kt | 16.74 m | 19.28 m | **2.54 m** | 0.91 m/s |
| **Sea State 4 (Moderate)** | 28.0 kt | 15.92 m | 20.44 m | **4.52 m** | 1.53 m/s |
| **Sea State 5 (Rough)** | 28.0 kt | 15.13 m | 21.37 m | **6.24 m** | 1.86 m/s |

---

## Predictive ACLS Ablation Study (300 Paired 6-DOF Approaches)

On a 3.5° glideslope, every **1.0 m** of vertical deck heave shifts the touchdown point longitudinally by $\Delta s = 1.0 / \tan(3.5^\circ) \approx 16.35\text{ m}$. In Sea State 5, a static-beam autopilot (`BASE`) experiences touchdown dispersion wider than the arresting zone.

**`ACLS COMP`** runs the exact same cascaded PID flight-control gains as `BASE`, adding **Intercept-Time Predictive Deck-Motion Compensation (DMC)**: it estimates time-to-touchdown ($t_{\text{TD}}$), predicts deck elevation at $t_{\text{TD}}$, smoothly blends vertical glideslope compensation inside 11 seconds to touchdown, and enforces a **stern-ramp clearance safety floor**.

### Paired Monte Carlo Results (`50 wave phases × 2 modes × 3 Sea States`)

| Case | Trap Rate | Wire #2 / #3 Target | Ramp Strikes / Bolters | Min Ramp Clearance | Touchdown Dispersion ($\sigma_s$) | P95 Rel. Sink Rate | Wire Distribution (W1 / W2 / W3 / W4) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **SS3 BASE** | 100.0% | 74.0% | 0 / 0 | +2.26 m | 6.88 m | 4.15 m/s | 13 / 32 / 5 / 0 |
| **SS3 COMP** | 100.0% | **100.0%** | 0 / 0 | **+3.27 m** | **0.67 m** | 3.86 m/s | 0 / 50 / 0 / 0 |
| **SS4 BASE** | 100.0% | 64.0% | 0 / 0 | +1.08 m | 10.30 m | 4.31 m/s | 17 / 27 / 5 / 1 |
| **SS4 COMP** | 100.0% | **100.0%** | 0 / 0 | **+2.70 m** | **1.26 m** | 3.86 m/s | 0 / 50 / 0 / 0 |
| **SS5 BASE** | 100.0% | 56.0% | 0 / 0 | +0.78 m | 12.05 m | 4.38 m/s | 22 / 19 / 9 / 0 |
| **SS5 COMP** | 100.0% | **100.0%** | 0 / 0 | **+2.20 m** | **2.82 m** | 4.51 m/s | 0 / 48 / 2 / 0 |

**Key Sea State 5 Takeaways:**
* Target **Wire #2 / #3 capture** increased from **56.0% → 100.0%** (eliminating all 22 low Wire #1 traps).
* **Worst-case hook-to-ramp clearance** nearly tripled from **+0.78 m → +2.20 m**.
* **Longitudinal touchdown dispersion ($\sigma_s$)** dropped by **76.6%** (**12.05 m → 2.82 m**).

![VRODH Automated LSO Debrief Console](docs/lso_debrief.png)

---

## Controls

| Key | Action |
| :--- | :--- |
| **`W` / `S`** or **`↑` / `↓`** | Pitch Down / Pitch Up (PI+D Fly-By-Wire attitude hold) |
| **`A` / `D`** or **`←` / `→`** | Roll Left / Roll Right |
| **`E` / `Q`** (or **`Shift`**) | Throttle Up / Throttle Down |
| **`F`** | MIL / Full Power (touchdown bolter reflex) |
| **`Space`** | Toggle ACLS Autopilot |
| **`C`** | Toggle ACLS Mode (`BASE` vs. `COMP` predictive DMC) |
| **`1` / `2` / `3`** | Switch Sea State 3 / 4 / 5 |
| **`P` / `R`** | Pause / Instant 3/4-Mile Reset (new randomized wave phase) |

---

## Local Setup & Running

### 1. Backend (Python 3.11+ / FastAPI / JSBSim)
```bash
cd backend
python -m venv .venv
# Windows PowerShell:
.\.venv\Scripts\Activate.ps1
pip install -r requirements.txt
uvicorn main:app --host 127.0.0.1 --port 8000
```

### 2. Frontend (React + TypeScript + Vite)
```bash
cd frontend
npm install
npm run dev
```
Open `http://localhost:5173`.

### 3. Reproduce the 300-Run ACLS Benchmark
```bash
cd backend
python sim/benchmark_acls.py
```
Outputs the full statistical breakdown to `docs/acls_benchmark.json`.

---

## Stack
* **Flight Dynamics & Math:** Python, JSBSim (`f16` 6-DOF model), NumPy, SciPy
* **Simulation Server:** FastAPI, Uvicorn, WebSockets
* **Cockpit & Debrief UI:** React, TypeScript, Vite, HTML5 Canvas, custom SVG telemetry charts
