# ECU Simulator — Design Specification

**Status:** Draft v0.1 · 2026-11-26
**Scope:** Cross-platform desktop application that simulates the engine control module (ECM) of a ~2015 1.6 L DOHC port-injected gasoline engine in a car with a 6-speed manual gearbox. It talks to external diagnostic equipment over a USB-CAN adapter using **generic OBD-II on CAN (SAE J1979 / ISO 15765-4)**.

---

## 1. Goals and non-goals

### Goals
1. Engine and vehicle behaviour that hangs together physically. Every value a scan tool reads must agree with every other value: MAF with MAP and RPM, fuel trims with lambda, timing with load, coolant temperature with warm-up time.
2. Realistic ECU strategy:
   - Cranking, start flare, open loop when cold, catalyst heating, closed loop.
   - Adaptive fuel trims, deceleration fuel cut, power enrichment, idle-speed control.
   - Limp-home modes.
3. Driver-style controls: ignition key, accelerator, brake, clutch, gear lever and handbrake, plus a gauge cluster with warning lamps.
4. Fault injection on demand. Each fault drives the physical model or a sensor, not the DTC directly. The ECU then *detects* the fault through its own monitors, the way a real ECM does.
5. Full generic OBD-II service set: Modes 01, 02, 03, 04, 06, 07, 09 and 0A. Readiness monitors either follow drive-cycle logic or are forced from the UI.
6. Runs on Linux, Windows and macOS, and works with common USB-CAN adapters.

### Non-goals (v1)
- Manufacturer-specific diagnostics (UDS/KWP security access, coding, flashing). The architecture leaves room to add UDS later.
- K-line, J1850 and other non-CAN OBD protocols.
- Multiple ECUs on the bus (TCM, ABS, BCM). There is a single ECM at `0x7E0`/`0x7E8`.
- Crank-angle-resolved combustion simulation. The model runs per event and per cycle.
- Matching any specific production vehicle's calibration.

---

## 2. Reference engine and vehicle

### 2.1 Engine
| Parameter | Value |
|---|---|
| Layout | Inline 4, DOHC 16 V, single bank |
| Displacement | 1598 cc (bore 79.0 × stroke 81.5 mm) |
| Compression ratio | 10.5 : 1 |
| Valve timing | Intake cam phaser (VVT), 0–40° crank advance range |
| Fuel system | Sequential port injection, returnless, 3.0 bar (300 kPa) rail |
| Injectors | 220 cc/min @ 3.0 bar (≈ 2.71 mg/ms), dead time ≈ 0.65 ms @ 14 V |
| Ignition | Coil-on-plug, 4 coils |
| Throttle | Electronic (drive-by-wire), dual TPS tracks |
| Peak power | ≈ 92 kW (125 PS) @ 6000 rpm |
| Peak torque | ≈ 155 Nm @ 4000 rpm |
| Redline / limiter | 6500 rpm / fuel-cut limiter at 6700 rpm |
| Warm idle | 750 rpm (850 rpm with A/C on) |
| Fuel | RON 95 gasoline, stoich AFR 14.7 |
| Engine + flywheel inertia | ≈ 0.15 kg·m² |

### 2.2 Sensors and actuators
| Item | Type | ECU uses it for |
|---|---|---|
| **MAF** | Hot-film with integrated IAT | Main load signal |
| **MAP** | 1-bar manifold pressure | MAF rationality check, backup load if the MAF fails, baro learn at key-on |
| **IAT** | NTC (inside the MAF housing) | Charge density, spark correction |
| **ECT (CTS)** | NTC | Warm-up strategy, fan control, enrichment |
| **TPS A / TPS B** | Dual-track throttle position | Throttle feedback and correlation check |
| **APP D / APP E** | Dual-track pedal position | Driver demand and correlation check |
| **CKP** | 60-2 tooth wheel | RPM, sync, misfire detection |
| **CMP** | Intake cam, 4 teeth | Phase sync, VVT angle measurement |
| **Knock sensor** | Piezo, one per engine | Per-cylinder knock retard |
| **Upstream O2 (B1S1)** | Wideband (5-wire planar) | Closed-loop fuelling |
| **Downstream O2 (B1S2)** | Narrowband zirconia, heated | Catalyst monitor and downstream trim |
| **Fuel tank pressure** | Differential | EVAP leak monitor |
| **Fuel level** | Float potentiometer | Gauge and EVAP enable conditions |
| **VSS** | From ABS wheel speed | Vehicle speed, decel fuel cut, idle mode |
| **Clutch switches** | Top/bottom of travel | Starter interlock, decel strategy |
| **Brake switch** | Two contacts | Brake-overrides-throttle, idle |
| **Battery voltage** | ECU-internal | Injector dead time, coil dwell, P0562/P0563 |
| Actuators | Injectors ×4, coils ×4, throttle motor, VVT oil-control valve, EVAP purge valve, canister vent valve, cooling fan (2 speeds), fuel pump relay, O2 heaters ×2, A/C clutch, alternator field (smart charging off) | |

### 2.3 Vehicle and driveline
| Parameter | Value |
|---|---|
| Kerb mass + driver | 1250 kg |
| Drag | Cd 0.32, frontal area 2.10 m² |
| Rolling resistance | Crr 0.012 |
| Tyres | 195/55 R16, rolling radius 0.305 m |
| Gear ratios | 1st 3.55 · 2nd 1.90 · 3rd 1.28 · 4th 0.95 · 5th 0.76 · 6th 0.64 (overdrive) · R 3.50 |
| Final drive | 4.06 |
| Clutch | Friction model with bite point at ~35–55% pedal travel. The engine can stall. |
| Brakes | Max deceleration ≈ 9 m/s², plus a handbrake |
| Road | Adjustable grade (−10% to +10%) |

Sanity check: at 100 km/h 5th gear is about 2700 rpm and 6th about 2250 rpm. The drag-limited top speed is about 195–200 km/h, about the same in 5th (~5400 rpm) and 6th (~4500 rpm): 6th is an economy gear.

---

## 3. Architecture

```
┌────────────────────────────── UI (PySide6) ─────────────────────────────┐
│ Driver panel · Gauge cluster · Live data · Charts · Faults · Diagnostics │
│ CAN setup · Bus trace · Environment · Time control                       │
└───────────────▲──────────────────────────────────────────┬───────────────┘
                │ snapshots (≈30 Hz)                       │ driver inputs, fault commands
┌───────────────┴──────────────────────────────────────────▼───────────────┐
│                     Simulation core (fixed step, 100 Hz)                 │
│                                                                          │
│  ┌──────────────┐   true state   ┌──────────────┐  sensor values  ┌─────┐ │
│  │ PLANT        │ ─────────────► │ SENSORS +    │ ──────────────► │ ECU │ │
│  │ engine,      │                │ WIRING/FAULT │                 │logic│ │
│  │ vehicle,     │ ◄───────────── │ LAYER        │ ◄────────────── │     │ │
│  │ thermal,     │  actuator      └──────────────┘  actuator cmds  └──┬──┘ │
│  │ exhaust,     │  effects                                            │    │
│  │ EVAP, elec.  │                                     diag data store │    │
│  └──────────────┘                                                     ▼    │
│                                          DTC mgr · monitors · freeze frame │
└──────────────────────────────────────────────────────────▲────────────────┘
                                                           │ read-only snapshot
┌──────────────────────────────────────────────────────────┴───────────────┐
│ Diagnostic server: OBD service handlers → ISO-TP → CAN transport          │
│ (python-can: socketcan / slcan / pcan / kvaser / gs_usb / virtual)        │
└──────────────────────────────────────────────────────────────────────────┘
```

### 3.1 Key principle: plant, sensors and ECU are separate
- The **plant** holds the *true* physical state: real airflow, real lambda, real temperatures.
- The **sensor layer** converts true state into what each sensor reports. It adds transfer functions, time constants, noise and any active faults (open, short, offset, stuck, slow, noisy, intermittent).
- The **ECU** sees *only* sensor values. It never reads plant state, and it decides strategy, actuator commands and diagnoses from what it sees.

This separation is what makes faults behave correctly. Two examples:
- **Vacuum leak.** Air enters after the MAF, so the MAF under-reads. The ECU fuels for less air than the engine actually gets, so true lambda goes lean. The wideband reports lean, STFT and then LTFT climb, and P0171 sets.
- **Exhaust leak ahead of B1S1.** Outside air dilutes the gas at the sensor, so it reads lean while the engine is actually lean-correct. The ECU adds fuel, the engine really runs rich, and the downstream sensor sees rich.

### 3.2 Threads and timing
| Thread | Rate | Job |
|---|---|---|
| Sim | 100 Hz sim-time (10 ms step), sub-stepped at 1 ms for fast dynamics such as manifold filling and engine speed | Plant, sensors, ECU, diagnostics |
| CAN RX/TX | Event-driven | ISO-TP, OBD responses built from the latest snapshot |
| UI | ~30 Hz | Render gauges, charts, tables |

- The sim publishes an immutable snapshot each step. The diagnostic server and UI read only snapshots, so they never block the sim.
- OBD responses are sent within ~5–10 ms of a request, well inside the 50 ms P2 limit. Response timing is wall-clock time and is not affected by time acceleration.
- **Time control:** pause, single-step, and ×1 / ×2 / ×5 / ×10 / ×20. Everything the sim counts (run time, drive cycles, monitor timers) uses sim time.

### 3.3 Tech stack
| Concern | Choice | Reason |
|---|---|---|
| Language | Python 3.12+ | Fast iteration, good CAN ecosystem |
| GUI | PySide6 (Qt 6) | Native look on all 3 OSes, custom painting for gauges |
| Charts | pyqtgraph | Fast real-time strip charts |
| CAN | python-can | One API over every adapter backend |
| ISO-TP / OBD | Written in-house (small) | Full control of padding, flow control, timing and multi-PID requests |
| Persistence | JSON files (keep-alive memory, config) | Readable, easy to diff |
| Tests | pytest | |
| Packaging | PyInstaller (one-folder bundles per OS) | |
| Gamepad / wheel input (later) | pygame / SDL2 | Qt 6 has no gamepad module |

If the 100 Hz Python loop turns out too slow (not expected), the plant can move to a Rust or C extension with no change to the architecture.

### 3.4 CAN adapter support
| Adapter | Linux | Windows | macOS |
|---|---|---|---|
| CANable / candleLight (gs_usb) | socketcan (kernel) | gs_usb via libusb | — |
| CANable (slcan firmware) | slcan | slcan (COM port) | slcan (tty) |
| PEAK PCAN-USB | socketcan or PCAN | PCAN-Basic | PCBUSB (MacCAN) |
| Kvaser | socketcan or CANlib | CANlib | — |
| Virtual / vcan0 | yes | python-can virtual | python-can virtual |

**Recommended cheap adapter:** CANable 2.0. Its slcan firmware works the same on all three OSes.

**Bench wiring:** use a female OBD-II (J1962) connector.
- Pin 6 = CAN-H, pin 14 = CAN-L, with 120 Ω termination at the simulator end.
- Pins 4 and 5 = ground.
- **Pin 16 = +12 V from a bench supply.** Handheld scan tools are powered from this pin.

---

## 4. Plant model

All values below are targets for the default calibration. Calibration tables live in data files so they can be tuned.

### 4.1 Air path
- **Air filter:** a small pressure drop proportional to flow². The "restricted filter" fault scales it up.
- **MAF location:** upstream of the throttle. It measures true airflow *through the throttle* only, so it does not include vacuum-leak air or EVAP purge flow.
- **Throttle:** compressible orifice flow. Effective area is a function of throttle angle, including a 1.5–2% mechanical rest stop and a carbon-deposit factor used by the dirty-throttle fault. The throttle motor is modelled as a second-order system (τ ≈ 30 ms) tracking the ECU's target angle.
- **Intake manifold:** filling and emptying dynamics.
  - dP/dt = (R·T/V)·(ṁ_in − ṁ_cyl), with manifold volume ≈ 2.5 L.
  - ṁ_in includes throttle flow, vacuum leak, purge flow and PCV.
- **Cylinder flow:** ṁ_cyl = VE(rpm, MAP, VVT) · V_d · (rpm/120) · ρ(MAP, T_charge).
  - Charge temperature T_charge blends IAT with ECT at low flow, which gives heat-soak behaviour.
- Target values:

| Condition | MAP | MAF | Calculated load (PID 04) |
|---|---|---|---|
| Warm idle, 750 rpm | 30–34 kPa | 2.5–3.0 g/s | ~20–25% |
| Cold fast idle, 1150 rpm, 15 °C | ~38 kPa | ~4.5 g/s | |
| Cruise 100 km/h, 5th gear | ~55 kPa | ~12–15 g/s | 6th: ~60 kPa |
| WOT, 6000 rpm | baro − 3 kPa | ~85–95 g/s | ~95–100% |

- **Baro:** user-set altitude gives baro (sea level = 101 kPa). The ECU learns baro from MAP at key-on and again at WOT.

### 4.2 Fuel path
- Injected mass per cylinder = ECU command (pulse width − dead time(V_batt)) × flow rate × per-injector health factor.
- **Wall wetting (x-τ model):** a fraction x of injected fuel deposits on the port wall and evaporates with time constant τ. Both are larger when cold. This produces realistic lean tip-in and rich tip-out spikes, which the ECU's transient compensation partly cancels.
- **Purge vapour:** adds fuel mass when the canister holds vapour (see 4.7).
- **Leaking injector fault:** adds fuel, including after shutdown, which gives a rich hot restart.
- **True lambda** per cylinder = air ÷ (fuel × 14.7). The exhaust sees the mixed value after a transport delay.
- Target pulse widths:
  - Warm idle ≈ 3.3 ms.
  - Cold idle at 15 °C ≈ 4.0–4.5 ms.
  - Cranking ≈ 10–15 ms.
  - WOT at 6000 rpm ≈ 13.5 ms, which is ~68% duty.

### 4.3 Combustion and torque
- Indicated torque = air mass per cycle × fuel conversion efficiency × η_spark(Δ from MBT) × η_lambda(λ) × misfire factor.
  - η_spark is a parabolic loss for spark away from MBT. About −10° from MBT gives ~10% torque loss.
  - η_lambda peaks at λ ≈ 0.88 (best torque) and falls off when lean.
- Losses:
  - **Friction (FMEP):** a function of rpm and oil temperature. Cold friction is ~40% higher at 15 °C.
  - **Pumping:** from MAP versus exhaust back-pressure.
  - **Accessories:** alternator (from electrical load), A/C compressor, power steering.
- **Engine speed:** J·dω/dt = T_engine − T_clutch − T_losses. Stalls below ~300 rpm when the clutch is engaged.
- **Misfire:** each cylinder has a misfire probability per event, set by faults (coil, plug, injector, lean limit, compression). A misfire produces:
  - no torque from that event, so the crank decelerates and the CKP signal shows it;
  - unburnt mixture to the exhaust, so the cat heats up and the upstream O2 reads lean from the extra oxygen.
- **Knock:** knock intensity rises when spark advance exceeds the knock-limited spark advance (KLSA). KLSA depends on load, rpm, IAT, ECT and fuel octane. "Low-octane fuel" and "carbon build-up" faults lower KLSA.

### 4.4 Rotation and crank/cam signals
- The CKP and CMP signals are not modelled as waveforms. The plant gives per-tooth-event timing so the ECU can work out sync status, per-cylinder segment speed (for misfire detection) and cam phase.
- Cranking: starter drives the engine at ~200–250 rpm (lower with a weak battery or when cold).
  - Sync needs the CKP gap (~1 revolution) and then a CMP edge.
  - First firing comes about 1.0–1.5 s after the starter engages.
- Faults:
  - CKP loss: the engine dies or won't start, and the tachometer drops to 0.
  - CMP loss: the engine still starts but takes longer, using batch fire and waste spark.
  - Timing-chain stretch: the cam/crank offset error grows.

### 4.5 Thermal model
- **Coolant (engine loop before the thermostat):** effective thermal mass ≈ 25 kJ/K.
  - Heat in = ~30% of fuel energy, plus friction.
  - Heat out = block-to-ambient, plus the cabin heater core (switchable), plus the radiator (once the thermostat opens).
- **Thermostat:** starts opening at 88 °C and is fully open at 100 °C. Faults: stuck open, stuck closed.
- **Radiator:** heat transfer (UA) depends on ram airflow from vehicle speed plus the fan (2 speeds).
- **Fan:** low speed on at 98 °C and off at 94 °C. High speed on at 105 °C. Also on with A/C.
- **Oil:** lags coolant and settles 5–15 °C above it under load.
- **IAT:** ambient plus under-hood heat-soak at low vehicle speed and idle. Pulls back toward ambient with airflow. Hot restarts show high IAT.
- **Catalyst:** a lumped thermal mass heated by exhaust gas temperature. EGT depends on load, spark retard and lambda. The catalyst also gains exothermic heat from unburnt HC and O2, which is how misfire overheats it.
  - Light-off ≈ 280 °C. Normal operation 400–750 °C. Damage above ~950 °C.
- **Soak:** at key-off, temperatures decay toward ambient with an engine-off time constant (~2 h to fall within 5 °C of ambient). The UI can skip ahead in soak time.
- Target behaviour: from 15 °C, about 12–15 min at idle or 5–8 min of mixed driving to reach 90 °C.

### 4.6 Exhaust, catalyst and O2 sensors
- **Transport delay** from exhaust port to B1S1 ≈ 0.25 s at idle, falling to ~40 ms at high flow (scales with 1/ṁ).
- **Wideband B1S1:**
  - Lambda range 0.65–3.0 (reads "air" during fuel cut). First-order response, τ ≈ 80–120 ms.
  - Heater warm-up ≈ 15 s from cold.
  - The ECU reports equivalence ratio and pump current (PID 34) and an equivalent voltage (PID 24).
  - Faults: slow response, offset/bias, heater open, signal stuck.
- **Catalyst oxygen storage:**
  - Storage state s ∈ [0, 1]; capacity C (mg O2) ≈ health × temperature factor × nominal.
  - Lean gas fills s and rich gas drains it. When the cat is full or empty, the excursion passes through to the downstream gas.
- **Narrowband B1S2:**
  - Output 0.05–0.95 V with a steep switch near λ = 1. Response τ ≈ 150 ms.
  - Dew-point protection: the heater stays at low power until the cat outlet passes ~100 °C, so the signal sits around 0.45 V until then.
  - With a healthy, lit-off cat it holds steady at ~0.6–0.75 V. A worn cat makes it follow the upstream oscillation.
  - Faults: slow, stuck low or high, heater open.

### 4.7 EVAP system
- **Tank:** vapour generation depends on fuel temperature and fill level. The canister load state is 0–1.
- **Purge valve:** PWM. Flow depends on duty and manifold vacuum. Vapour content depends on canister load.
- **Canister vent valve:** normally open. The ECU closes it for leak tests.
- **Tank pressure sensor:** PID 32.
- **Leak:** an orifice size of 0, 0.5, 1.0 mm or a large leak (missing fuel cap), as faults.
- **Test (vacuum decay):**
  1. Close the vent and pull −2 kPa with purge.
  2. Seal the system and watch the pressure rise over ~20 s.
  3. Compare the rise rate with thresholds for 1.0 mm (P0442) and large leak (P0455). A separate engine-off natural-vacuum test checks for 0.5 mm (P0456, US region only).

### 4.8 Electrical
- **Battery:** state of charge, internal resistance and open-circuit voltage ≈ 12.6 V. A "weak battery" fault raises resistance and lowers capacity.
- **Starter:** ~150 A, so voltage dips to ~10–10.5 V while cranking. Below ~8 V during crank the ECU resets and the engine won't start.
- **Alternator:** regulates to 14.2–14.4 V when running, with a current limit. Fault: no output (P0562 after a delay, battery lamp on), or over-voltage (P0563).
- **Loads:** headlights, blower, rear demister, fan and O2 heaters. They change alternator torque, which the idle controller must catch.

### 4.9 Vehicle dynamics
- Longitudinal model only: tractive force from clutch torque through gear and final drive, minus aero drag, rolling resistance, grade and brakes.
- **Clutch:** pedal position gives clamp force. Friction torque is limited by slip, with a stick-slip transition. Releasing too fast at low rpm stalls the engine.
- **Gear changes:** only in neutral or with the clutch pressed past ~80% travel. Otherwise the UI refuses the change with a "grind" indication.
- **Starter interlock:** the engine cranks only with the clutch pressed or the gearbox in neutral (configurable).

---

## 5. ECU logic

### 5.1 Operating modes
| Mode | Entry | Behaviour |
|---|---|---|
| Key off | — | No CAN traffic. Keep-alive memory retained. |
| KOEO (key on, engine off) | Key to ON | Fuel pump primes 2 s, throttle self-test, MIL bulb check, baro learn from MAP. Answers OBD. |
| Crank | Starter running, RPM below 400 | Sync, cranking fuel from ECT table, fixed spark ≈ 5–10° BTDC. Pressing the pedal fully gives clear-flood (no fuel). |
| Start flare / post-start | RPM above 400 | Post-start enrichment decaying over a time set by start ECT (≈ 40 s at 15 °C), idle target from ECT table |
| Catalyst heating | Start ECT 5–60 °C, first ~30 s | Retarded spark (−2…+3°), raised idle airflow, slightly lean (λ 1.00–1.02) once closed loop |
| Open loop – cold | Wideband not ready, or post-start enrichment active | Commanded λ from ECT table (0.85–0.95). Fuel status 1. |
| Closed loop | Wideband ready, enrichment done, no fault | λ target 1.00, wideband PI loop (STFT), LTFT learning, downstream trim. Fuel status 2. |
| Open loop – drive | Power enrichment (high load above threshold) or decel fuel cut | Fuel status 4 |
| Open loop – fault | Wideband fault, MAF fault, etc. | Fuel status 8 (or 16 if closed loop with a degraded sensor) |
| Limp home | APP/TPS/throttle faults | Throttle at limp position (~7% via spring), idle ~1200 rpm, power limited, MIL on |
| Rev limit | RPM ≥ 6700 | Fuel cut, resumes at 6600 |

Typical cold start at 15 °C ambient: closed loop at ~25–45 s, catalyst lit off by ~30–40 s, downstream heater at full power by ~60–90 s, warm idle of 750 rpm reached at ECT ≈ 75–80 °C.

### 5.2 Torque and throttle control
- APP gives the driver's **load demand**, not a throttle angle: 0 % pedal = idle air, 100 % = full charge at the
  current rpm, linear in between (`PEDAL_LOAD_GAMMA` = 1). The ECU's speed-density model turns that into an air
  flow and the manifold pressure it settles at, and the inverse throttle model gives the opening. So torque grows
  evenly with pedal travel at every engine speed (an angle map would reach full load at ~40 % pedal at low rpm).
  From 90 % pedal the blade is also driven towards fully open. While cranking, a direct pedal-to-angle map is used.
- Arbitration with the idle controller, rev limiter, limp mode and brake override (brake plus pedal → reduced demand) gives the throttle target angle.
- Dual-track plausibility checks:
  - APP D vs APP E: D = 2 × E scaling, tolerance 5%.
  - TPS A vs TPS B: complementary tracks.
  - Commanded vs actual throttle (P2101).

### 5.3 Idle-speed control
- Target rpm vs ECT: 15 °C → 1150, 40 °C → 1000, 70 °C → 850, ≥ 85 °C → 750. Add +100 rpm with A/C on and +50 rpm at low battery voltage.
- Airflow path: PI on throttle position, plus an adaptive learned offset (idle-air learning, reset by battery disconnect).
- Fast path: spark reserve held ~4–6° retarded from MBT at idle so torque can be added instantly. This makes timing advance wander visibly at idle, as on real cars.
- Feed-forward for A/C, fan, electrical loads and clutch disengage.
- Dashpot on throttle closing to prevent stall.

### 5.4 Fuelling
1. Air per cylinder from the MAF, with a manifold-filling correction and predicted to the intake valve closing point. In MAF-fault backup it comes from MAP with speed-density instead.
2. Base fuel = air ÷ (14.7 × λ_target).
3. × (1 + STFT + LTFT(cell) + purge correction).
4. + transient compensation (inverse x-τ wall-wetting model).
5. Add injector dead time by battery voltage → pulse width.
6. Injection end angle ≈ 400° BTDC firing (closed-valve injection). Open-valve injection is used during cranking and high load.
- **STFT:** PI on wideband error, range ±25%, about 3 Hz bandwidth. It hovers around 0 ±2–3% because it is wideband-controlled, with no narrowband sawtooth.
- **LTFT:** 4 cells (idle, low, mid, high load). Each learns 0.5%/s toward mean STFT once its cell has been stable for 5 s. Range ±25%. Stored in keep-alive memory.
- **Downstream trim:** slow adjustment of the λ target (±0.02) to keep B1S2 at ~0.65 V. Reported in PID 15 byte B.
- **Purge learning:** when purge is active, the vapour estimate absorbs the fuel shift so LTFT stays clean. Before the estimate converges, STFT goes negative.
- **Decel fuel cut:** enters when warm, throttle closed, rpm > 1300 and vehicle moving. Resumes below 1100 rpm or on pedal tip-in. Fuel status 4. Wideband reads air.
- **Power enrichment:** load > 85% for > 0.5 s, or cat-protection temperature model > 850 °C → λ 0.85–0.88.

### 5.5 Spark
- Base map (rpm × load) at MBT or KLSA:
  - Warm idle 10–14° BTDC (including reserve).
  - Light-load cruise 32–40°.
  - WOT 4000 rpm ≈ 18–22°.
  - WOT 6000 rpm ≈ 26–30°.
- Corrections:
  - ECT: cold adds advance at part load.
  - IAT: hot intake air retards.
  - Catalyst heating, idle-speed control, and transient (tip-in retard).
  - Knock retard per cylinder: 2° steps up to 8° max, recovering 0.5° per 2 s.
- PID 0E reports cylinder-1 spark (or the average).

### 5.6 VVT (intake cam)
- Target by rpm × load: 0° at idle, up to ~30° advance at mid-load cruise, ~10° at high rpm WOT.
- PI control of the oil-control valve. Response τ ≈ 150 ms when warm, slower with cold oil.
- Below ~40 °C oil the cam is held at its park position.
- Faults: solenoid stuck (P0011 / P0012 if over- or under-advanced versus target), chain stretch (P0016).

### 5.7 Cooling fan, A/C, charging
- Fan on/off by ECT, A/C pressure and ECT-sensor fault (fan forced on).
- A/C clutch is cut at WOT and ECT > 115 °C.
- Alternator monitor: voltage < 11.8 V for 30 s while running → P0562.

---

## 6. Diagnostics (OBD on-board side)

### 6.1 DTC lifecycle (J1979 / CARB-style)
| Event | Result |
|---|---|
| Monitor fails, 1st trip | **Pending** DTC (Mode 07). Freeze frame stored for misfire and fuel-system faults. |
| Same monitor fails, 2nd consecutive trip | **Confirmed** DTC (Mode 03), **MIL on**, freeze frame stored (Mode 02), **permanent** DTC (Mode 0A) |
| Catalyst-damaging misfire | MIL **flashes** while it occurs. Confirmed after 1 trip if it occurs again. |
| Monitor passes on 3 consecutive trips | MIL off. DTC kept as history. |
| 40 warm-up cycles with no recurrence | DTC erased |
| Pending, then passes the next trip | Pending cleared |
| Mode 04 (clear) | Clears confirmed and pending DTCs, freeze frame, Mode 06 results and monitor status (all incomplete). Resets distance/time since clear and warm-up count. **Permanent DTCs stay** until the monitor passes. LTFT reset is configurable (default: keep). |
| Battery disconnect (UI button) | Clears keep-alive memory: adaptives, idle learn, DTCs, monitors. Permanent DTCs stay (non-volatile). |

- **Warm-up cycle:** ECT rises ≥ 22 °C since start and reaches ≥ 70 °C.
- **Trip / drive cycle:** key-on, engine start, and the monitor's enabling conditions met, then key-off.

### 6.2 Readiness monitors (spark ignition)
| Monitor | Type | Enable conditions (simplified realistic) | Completes when |
|---|---|---|---|
| Misfire | Continuous | ECT > 0 °C, rpm 450–6500, not in fuel cut, no rough-road flag | 1000 revs evaluated |
| Fuel system | Continuous | Closed loop, ECT > 70 °C | 60 s of closed loop |
| Comprehensive components | Continuous | Key-on | Rationality tests done (MAF vs MAP, ECT warm-up rate, TPS/APP, IAT vs ECT at cold start) |
| Catalyst | Non-continuous | Warm, closed loop, cat > 450 °C, steady cruise 40–100 km/h, ≥ 60 s | Oxygen-storage index computed (downstream/upstream switch ratio, or rich/lean step test) |
| Heated catalyst | Not supported | | |
| EVAP | Non-continuous | Cold start (ECT − IAT < 7 °C), ambient 4–35 °C, fuel 15–85%, steady cruise or idle after > 10 min run | Vacuum-decay test done |
| Secondary air | Not supported | | |
| A/C refrigerant | Not supported | | |
| O2 sensor | Non-continuous | Closed loop, warm. Response test during a decel fuel-cut event and on rich/lean steps | B1S1 response + B1S2 switch tests pass |
| O2 sensor heater | Non-continuous | Cold start | Heater warm-up time measured |
| EGR / VVT | Non-continuous | Oil > 60 °C, cruise | VVT tracking test done |

Every monitor has a **"Force complete / Force incomplete / Auto"** selector in the UI. A **drive-cycle helper** shows which enable conditions are still missing, for example "Catalyst: need steady 40–100 km/h for 47 more seconds".

### 6.3 DTC catalogue (v1)
| Code | Description | Detected by |
|---|---|---|
| P0010 / P0011 / P0012 | Intake cam actuator circuit / over-advanced / over-retarded | VVT monitor |
| P0016 | Crank/cam correlation | CKP/CMP phase |
| P0030 / P0036 | HO2S heater control circuit B1S1 / B1S2 | Circuit check |
| P0101 / P0102 / P0103 | MAF range/performance, low, high | MAF vs MAP-model rationality, voltage limits |
| P0106 / P0107 / P0108 | MAP range/performance, low, high | MAP vs baro at key-on, vs MAF model |
| P0111 / P0112 / P0113 | IAT range/performance, low, high | Cold-start comparison with ECT, limits |
| P0116 / P0117 / P0118 | ECT range/performance, low, high | Warm-up rate model, limits |
| P0121 / P0122 / P0123 | TPS A range/performance, low, high | |
| P0221 / P0222 / P0223 | TPS B range/performance, low, high | |
| P0128 | Coolant below thermostat regulating temperature | Warm-up model vs actual |
| P0130 / P0131 / P0132 / P0133 / P0134 / P0135 | B1S1 circuit / low / high / slow / no activity / heater | |
| P0136 / P0137 / P0138 / P0139 / P0140 / P0141 | B1S2 circuit / low / high / slow / no activity / heater | |
| P2195 / P2196 | B1S1 signal stuck lean / rich | Downstream disagrees with upstream |
| P0171 / P0172 | System too lean / rich | Total trim > +25% / < −25% for 30 s |
| P0201–P0204 | Injector 1–4 circuit | Driver feedback |
| P0300 / P0301–P0304 | Random / cylinder-specific misfire | Crank-speed variance |
| P0325 / P0327 / P0328 | Knock sensor circuit / low / high | |
| P0335 / P0336 | CKP circuit / range | |
| P0340 / P0341 | CMP circuit / range | |
| P0351–P0354 | Ignition coil 1–4 primary | Dwell feedback |
| P0420 | Catalyst efficiency below threshold B1 | Catalyst monitor |
| P0441 | EVAP incorrect purge flow | |
| P0442 / P0455 / P0456 | EVAP leak small / large / very small (US) | EVAP monitor |
| P0443 | Purge valve circuit | |
| P0446 | Vent valve performance | |
| P0496 | EVAP high purge flow | Tank vacuum with purge commanded off |
| P0451 / P0452 / P0453 | Tank pressure sensor performance / low / high | |
| P0461 | Fuel level sensor range/performance | |
| P0480 | Fan 1 control circuit | |
| P0500 | Vehicle speed sensor | VSS vs load and rpm |
| P0506 / P0507 | Idle rpm lower / higher than expected | |
| P0562 / P0563 | System voltage low / high | |
| P2101 | Throttle actuator control motor performance | |
| P2122 / P2123 / P2127 / P2128 | APP D / E low / high | |
| P2135 | TPS A/B correlation | |
| P2138 | APP D/E correlation | |

### 6.4 Mode 06 (on-board monitor test results)
| OBDMID | Test | TIDs |
|---|---|---|
| 0x01 | O2 B1S1 | Response rate (lean→rich, rich→lean) |
| 0x02 | O2 B1S2 | Max/min voltage, switch time |
| 0x21 | Catalyst B1 | Oxygen-storage index |
| 0x35 | VVT B1 | Tracking error |
| 0x39 / 0x3A / 0x3B / 0x3C | EVAP 0.150" / 0.090" / 0.040" / 0.020" | Decay rate |
| 0x3D | Purge flow | |
| 0x41 / 0x42 | O2 heater B1S1 / B1S2 | Warm-up time / resistance |
| 0x81 | Fuel system B1 | Trim values |
| 0xA1 | Misfire general | Total count |
| 0xA2–0xA5 | Misfire cylinder 1–4 | TID 0x0B (exponentially weighted average, last 10 cycles), 0x0C (current/last cycle) |

Each result is reported as test value, minimum and maximum, with standardised unit/scaling IDs (UASIDs).

### 6.5 Freeze frame (Mode 02, frame 0)
Stores the DTC that triggered it plus PIDs 03, 04, 05, 06, 07, 0B, 0C, 0D, 0E, 0F, 10, 11, 1F, 2F, 33, 42, 44, 46. Misfire and fuel-system faults replace an older freeze frame. Other faults never do.

---

## 7. Diagnostic server (external CAN side)

### 7.1 Addressing and bus
| Setting | Default | Options |
|---|---|---|
| Bitrate | 500 kbit/s | 250 kbit/s |
| ID format | 11-bit | 29-bit |
| Functional request | `0x7DF` | `0x18DB33F1` |
| Physical request / response | `0x7E0` / `0x7E8` | `0x18DA10F1` / `0x18DAF110` |
| Frame padding | `0xAA` | `0x00`, `0x55`, `0xCC`, off (DLC-trimmed) |
| Silent when key off | yes | |

### 7.2 ISO-TP (ISO 15765-2)
- Single frame, first frame, consecutive frame and flow control.
- Honour the tester's block size (BS) and minimum separation time (STmin), including STmin values in the 0xF1–0xF9 range, which mean 100–900 µs.
- Timeouts: N_Bs = 1000 ms waiting for flow control. Abort when the time is exceeded.
- Receiving multi-frame requests is also supported, for future UDS.

### 7.3 OBD request rules (J1979)
- Mode 01 / 02 / 09 requests may carry **up to 6 PIDs**. The ECU answers with only the supported ones, in one response (multi-frame if needed).
- Unsupported PID or service on a **functional** request → **no response**.
- On a **physical** request → negative response `7F <SID> 12` (sub-function not supported) or `7F <SID> 11` (service not supported).
- Mode 04 with the engine running → `7F 04 22` (conditions not correct). Configurable, since some ECUs allow it.
- Support bitmaps for PIDs 00, 20, 40, 60, 80, A0 are generated from the PID registry.

### 7.4 Mode 01 PID list (scaling per SAE J1979)
| PID | Name | Bytes | Scaling |
|---|---|---|---|
| 00/20/40/60 | Supported PIDs | 4 | Bitmap |
| 01 | Monitor status since DTCs cleared | 4 | A7 = MIL, A0–6 = DTC count, B = continuous monitors, C/D = non-continuous supported / incomplete |
| 03 | Fuel system status | 2 | A: 1 = OL temp, 2 = CL, 4 = OL drive, 8 = OL fault, 16 = CL fault. B = 0. |
| 04 | Calculated engine load | 1 | A × 100/255 % |
| 05 | Coolant temperature | 1 | A − 40 °C |
| 06 / 07 | STFT / LTFT bank 1 | 1 | (A − 128) × 100/128 % |
| 0B | Intake manifold absolute pressure | 1 | A kPa |
| 0C | Engine RPM | 2 | (256A + B)/4 |
| 0D | Vehicle speed | 1 | A km/h |
| 0E | Timing advance | 1 | A/2 − 64 ° |
| 0F | Intake air temperature | 1 | A − 40 °C |
| 10 | MAF air flow | 2 | (256A + B)/100 g/s |
| 11 | Absolute throttle position | 1 | A × 100/255 % |
| 13 | O2 sensors present | 1 | 0x03 (B1S1, B1S2) |
| 15 | O2 B1S2 voltage + trim | 2 | A/200 V, (B − 128) × 100/128 % |
| 1C | OBD standard | 1 | Region: 0x01 OBD-II (CARB) / 0x06 EOBD / 0x09 EOBD + OBD + OBD-II |
| 1F | Run time since start | 2 | s |
| 21 | Distance with MIL on | 2 | km |
| 24 | O2 S1 wideband lambda + voltage | 4 | 2/65536 × (256A + B), 8/65536 × (256C + D) V |
| 2E | Commanded EVAP purge | 1 | A × 100/255 % |
| 2F | Fuel tank level | 1 | A × 100/255 % |
| 30 | Warm-ups since codes cleared | 1 | count |
| 31 | Distance since codes cleared | 2 | km |
| 32 | EVAP vapour pressure | 2 | signed (256A + B)/4 Pa |
| 33 | Barometric pressure | 1 | A kPa |
| 34 | O2 S1 wideband lambda + current | 4 | 2/65536 × (256A + B), (256C + D)/256 − 128 mA |
| 3C | Catalyst temperature B1S1 | 2 | (256A + B)/10 − 40 °C |
| 41 | Monitor status this drive cycle | 4 | Same layout as PID 01 |
| 42 | Control module voltage | 2 | (256A + B)/1000 V |
| 43 | Absolute load | 2 | (256A + B) × 100/255 % |
| 44 | Commanded equivalence ratio | 2 | 2/65536 × (256A + B) |
| 45 | Relative throttle position | 1 | A × 100/255 % |
| 46 | Ambient air temperature | 1 | A − 40 °C |
| 47 | Absolute throttle position B | 1 | A × 100/255 % |
| 49 / 4A | Accelerator pedal position D / E | 1 | A × 100/255 % |
| 4C | Commanded throttle actuator | 1 | A × 100/255 % |
| 4D | Time run with MIL on | 2 | min |
| 4E | Time since codes cleared | 2 | min |
| 51 | Fuel type | 1 | 0x01 gasoline |
| 5C | Engine oil temperature | 1 | A − 40 °C |
| 5E | Engine fuel rate | 2 | (256A + B)/20 L/h |

Warm idle fuel rate ≈ 0.85 L/h.

### 7.5 Mode 09 (vehicle information)
| PID | Item | Notes |
|---|---|---|
| 00 | Supported | |
| 02 | VIN | 17 ASCII characters plus a leading count byte 0x01 = 20-byte multi-frame response. The VIN is user-editable and the check digit is validated. |
| 04 | Calibration ID | Up to 16 ASCII characters, e.g. `SIM16DOHC-E0101` |
| 06 | CVN | 4 bytes, computed over the "calibration" (hash of the config tables) |
| 08 | In-use performance tracking (spark) | Counters for catalyst, O2, EVAP, EGR/VVT, secondary O2, plus ignition and general denominators |
| 0A | ECU name | 20 bytes, `ECM\0-EngineControl` padded |

### 7.6 Other modes
- **03 / 07 / 0A:** a count byte, then 2 bytes per DTC.
- **04:** clear, with the conditions in 6.1 and 7.3.
- **02:** frame 0 only. PID 02 returns the DTC that caused the freeze frame.
- **06:** see 6.4.

### 7.7 ELM327 adapter emulation (M7)

**Goal:** diagnostic software that expects an ELM327 adapter (USB, Bluetooth or Wi-Fi) can connect to ecusim
with **no CAN hardware**. ecusim pretends to be the adapter *and* the car:

```
diagnostic app ──ASCII──▶ transport (TCP / pty / COM / Bluetooth) ──▶ ELM327 emulator ──▶ ObdServer.handle()
               ◀─ASCII──                                           ◀── (formats replies) ◀──
```

The emulator runs **inside ecusim** and calls the same `ObdServer` as the CAN side, so every mode, PID, DTC,
freeze frame and Mode 06 result is identical. CAN and ELM327 can be on at the same time.

#### 7.7.1 Transports: each one switched on or off separately
Every transport is **off by default**. Each one is a separate emulated adapter with its own AT settings (echo,
headers, …), like plugging in several real adapters. Each one accepts **one client at a time**, as a real adapter
does. A second client is refused, with the reason shown in the UI.

| Transport | OS | How the app connects | Settings |
|---|---|---|---|
| **TCP ("Wi-Fi ELM327")** | all | Apps with a Wi-Fi adapter option (Torque, Car Scanner, OBD Auto Doctor), python-OBD with `socket://host:port` | Port (default **35000**). **Listen on:** this computer only (`127.0.0.1`, default) or the network (`0.0.0.0`, for phones on the classroom Wi-Fi). When on the network, the UI shows the IP address to type into the phone. |
| **Virtual serial port (pty)** | Linux, macOS | Any program that opens a serial port, including Windows tools under Wine (`~/.wine/dosdevices/comN` symlink) | ecusim's link (default `~/.local/share/ecusim/ttyELM327`), re-pointed at the new pty on every start and removed when switched off. **Linux, name in /dev** (default `ttyELM327`): programs look in `/dev`, which only root can write. A one-time systemd-tmpfiles rule (`L+ /dev/ttyELM327 - - - - <ecusim's link>`) creates the name at every boot; the tab and the start-up output show the commands, and ecusim never runs them itself. Programs that list only kernel-registered ports (`/sys/class/tty`, e.g. Qt's QSerialPortInfo) can't see any pty; for those: two crossed USB-serial adapters, or tty0tty. |
| **Existing serial port** | all | **Windows:** a com0com virtual cable pair (ecusim opens COM11, the app opens COM10). Also a real USB-serial null-modem cable to a second PC running the scan software. | Port, baud rate (default 38400) |
| **Bluetooth (SPP)** | Linux; Windows via a COM port | Android apps that pair with "OBDII" Bluetooth adapters | **Linux:** ecusim registers a Serial Port Profile with BlueZ over D-Bus and appears as an adapter named (default) `OBDII`. Pairing is done by the user in the OS Bluetooth settings. Needs an optional D-Bus package; the option is greyed out with the reason if it's missing. **Windows:** create an *incoming* COM port in Windows Bluetooth settings, then use **Existing serial port**. **macOS:** not supported. |

Notes:
- **iPhone/iPad** apps don't use classic Bluetooth serial; they use Wi-Fi (TCP transport) or BLE. BLE adapter
  emulation is out of scope (see §14).
- Ports that can't be opened (in use, no permission, missing driver) are reported in the UI and leave the other
  transports running.

#### 7.7.2 User controls
- **UI:** a new **ELM327** tab. One row per transport with an **On/Off switch**, its settings, a status
  (`off` / `waiting for app` / `connected: 192.168.1.23` / error text) and request/response counters.
  Emulator options are shared by all transports: identity string, default protocol, response latency.
- **Trace:** ELM327 traffic appears in the **CAN** tab trace, tagged `ELM`, both as the ASCII exchange and as
  the CAN frames a real adapter would have put on the bus. Students still see ISO-TP, without a CAN adapter.
- **Command line:** `--elm-tcp [HOST:]PORT`, `--elm-pty [PATH]`, `--elm-serial PORT[@BAUD]`, `--elm-bt [NAME]`.
  Any of them switches that transport on for that session. The same flags work in `headless` mode.
- **Persistence:** which transports are on and their settings are saved in `config.json`, so a classroom PC
  starts with them ready. A `--no-elm` flag starts with all of them off.

#### 7.7.3 What the emulator implements
Copy an ELM327 **v1.5** (the version clones report and most apps expect). The identity string can be changed,
because some apps look for v2.1.

- **Reset/identity:** `ATZ`, `ATWS`, `ATD`, `ATI`, `AT@1`, `ATRV` (battery voltage from the simulation, so it
  rises to ~14.2 V when the engine runs).
- **Formatting:** `ATE0/1` echo, `ATL0/1` line feeds, `ATS0/1` spaces, `ATH0/1` headers, `ATCAF0/1` automatic
  formatting, `ATD0/1` show DLC, `ATR0/1` responses.
- **Protocol:** `ATSP n`, `ATTP n`, `ATDP`, `ATDPN`. Protocol 0 (auto) "searches" on the first request
  (`SEARCHING...`), then settles on **6** (11-bit, 500k) or **7** (29-bit, 500k), whichever ecusim's CAN
  settings say. Protocols 8/9 (250k) are answered when ecusim is set to 250 kbit/s. A CAN protocol with the
  wrong ID format → `NO DATA`, the wrong bitrate → `CAN ERROR`. ISO 9141 / KWP → `BUS INIT: ...ERROR`, J1850
  and the rest → `NO DATA`. With the key off an automatic search ends in `UNABLE TO CONNECT`.
- **Addressing:** `ATSH` (functional `7DF` or physical `7E0`; the server's functional/physical rules apply),
  `ATCRA`, `ATCF`/`ATCM`. An unknown header gets `NO DATA`.
- **Timing:** `ATST`, `ATAT0/1/2`; a request ending with a response count (`010C1`) returns after that many
  replies, which fast apps rely on.
- **Replies:** single and multi-frame (headers off: `014` / `0: 49 02 01 …` / `1: …`; headers on: one line per
  CAN frame), negative responses (`7F 01 12`), `NO DATA` (unsupported PID on a functional request, or key off),
  `?` for unknown commands, `STOPPED` when the app sends a character while a request is running, the `>`
  prompt after every reply.
- **Not implemented:** `ATMA`/`ATMR`/`ATMT` bus monitoring (answered `?`), STN/OBDLink `ST…` commands,
  programmable parameters (`ATPP`), J1939. Apps that require them (FORScan, OBDLink app) are out of scope.

#### 7.7.4 Realism options
- **Response latency:** per-request delay, default 40 ms (a real ELM327 over USB), 0 for fast testing.
- **Serial speed:** on serial transports, replies are paced at the configured baud rate, so long multi-frame
  answers take as long as on a real adapter.
- **Key off:** the "car" stops answering (`NO DATA` / `UNABLE TO CONNECT`) but the adapter still does: `ATRV`
  still reads the battery voltage, like an adapter powered from the OBD socket.

#### 7.7.5 Code structure
- `ecusim/elm/emulator.py`: pure state machine, **no I/O**: bytes in, text out. It reports how long to
  "wait for the car" and the CAN frames a real adapter would exchange (for the trace).
- `ecusim/elm/transports.py`: TCP, pty, serial and Bluetooth transports, one thread each, each feeding its own
  emulator instance. Bluetooth uses `jeepney` (pure-Python D-Bus) to register the profile with BlueZ.
- `ecusim/elm/devlink.py`: the permanent /dev name (state check and setup commands).
- `ecusim/elm/manager.py`: settings, on/off, `config.json`, traces. `ecusim/elm/cli_args.py`: the flags.
- `ecusim/ui/elm_panel.py`: the ELM327 tab.

#### 7.7.6 Tests
- Unit tests of the state machine against recorded real-ELM327 transcripts (init sequences of python-OBD,
  Torque and ScanMaster; every formatting combination; multi-frame VIN; negative responses; `STOPPED`).
- python-OBD end-to-end over TCP and pty (`obd.OBD("socket://127.0.0.1:35000")`, `obd.OBD("/dev/ttyELM327")`).
- Manual: Torque / Car Scanner on Android over Wi-Fi and Bluetooth; ScanMaster-ELM on Windows through com0com.

---

## 8. Fault injection

Faults are applied **to the plant or the sensor/wiring layer only**. The ECU must discover them. Each fault has:
- an **on/off** toggle;
- a **severity** 0–100% where that makes sense;
- a **mode** for sensor faults: open, short to ground, short to 5 V/12 V, offset, gain error, stuck at current value, slow response, noisy, intermittent;
- optionally an **intermittency** setting (duty % and period).

### 8.1 Fault catalogue (v1)
| Group | Fault | Physical effect | Expected outcome |
|---|---|---|---|
| Air | Vacuum leak (size) | Unmetered air after MAF | Lean, LTFT up (mostly at idle), rough or high idle → P0171, possibly P0507 |
| | Dirty MAF (gain −5…−25%) | MAF under-reads, more so at high flow | Lean at load, MAF/MAP rationality → P0171, P0101 |
| | Restricted air filter | ΔP before throttle | Lower WOT MAP, reduced power. Usually no DTC. |
| | Dirty throttle body | Reduced effective area near closed | Idle drop or stall on clutch-in, idle learn compensates → P0506 |
| | PCV hose disconnected | Large unmetered air | P0171, high idle |
| Fuel | Low fuel pressure (severity) | Less fuel per ms | Lean at load, then all ranges → P0171, possible misfire at WOT |
| | Clogged injector n | −x% fuel on cylinder n | Lean cylinder, misfire at high severity → P030n, P0171 |
| | Leaking injector n | Extra fuel, also after key-off | Rich, hard hot start, P0172 |
| | Injector n open circuit | No fuel on cylinder n | P020n + P030n, MIL flashing |
| | Purge valve stuck open | Constant purge flow | Rich at idle after refuel, rough hot idle → P0496, P0172 |
| | Out of fuel / low fuel | Fuel pressure collapses | Lean misfire, then stall |
| | Bad fuel (low octane) | Lower KLSA | Knock retard visible, reduced power, no DTC |
| Ignition | Coil n failed (primary) | No spark on cylinder n | P035n + P030n |
| | Worn plug n (severity) | Misfire probability rises with load | P030n at load only |
| | Random misfire | Probability spread across cylinders | P0300 |
| Mechanical | Low compression cylinder n | Less torque, misfire at idle | P030n at idle |
| | Timing chain stretched (°) | Cam/crank offset | P0016, VVT learning offset |
| | VVT solenoid stuck | Cam stuck at an angle | P0011 / P0012, power loss |
| Cooling | Thermostat stuck open | Bypass to radiator | Slow warm-up, P0128, longer open loop |
| | Thermostat stuck closed | No radiator flow | Overheat, fan high, temp lamp, A/C cut |
| | Fan failure | No fan | Overheats at idle or in traffic → P0480 |
| Exhaust | Catalyst degraded (oxygen-storage health %) | Less oxygen storage | B1S2 follows B1S1 → P0420 |
| | Exhaust leak before B1S1 | O2 dilution at sensor | False lean, ECU runs rich, B1S2 rich → P2195 / P0172 |
| EVAP | Leak 0.5 / 1.0 mm / gross (cap off) | Orifice in EVAP system | P0456 / P0442 / P0455 after the EVAP monitor runs |
| | Vent valve stuck open | Cannot seal | P0446 |
| Electrical | Weak battery | Higher internal resistance | Slow crank, low voltage dip, possible no-start |
| | Alternator failure | No charging | Battery lamp, voltage falls, P0562 |
| | Over-voltage regulator | 15.5–16 V | P0563 |
| Sensors | ECT, IAT, MAF, MAP, TPS A/B, APP D/E, B1S1, B1S2, knock, CKP, CMP, tank pressure, fuel level, VSS | Per the sensor fault modes above | Each sensor's circuit DTCs, rationality DTCs and fail-safe behaviour (e.g. ECT open → default 80 °C, fan on, P0118) |
| Heaters | B1S1 / B1S2 heater open | Slower or no light-off | Longer open loop, P0135 / P0141 / P0030 / P0036 |

### 8.2 Scenario presets
One-click setups combining environment, faults and actions:
- "Cold morning, healthy car": 15 °C soak, full readiness.
- "Freshly cleared codes": all monitors incomplete. Shows the drive-cycle helper.
- "Vacuum leak at idle", "Tired catalyst", "Misfire cylinder 3 under load", "Stuck-open thermostat in winter (0 °C)", "Gas cap left off".
- User-defined presets saved to JSON.

---

## 9. User interface

### 9.1 Layout (main window)
```
┌──────────────────────────────────────────────────────────────────────────┐
│ [CAN: slcan /dev/ttyACM0 500k 11-bit ● online]  [Time ×1 ▸ ❚❚]  [Preset ▾] │
├──────────────────────────────────────────────────────────────────────────┤
│                  GAUGE CLUSTER                                            │
│   ( Tachometer 0–8000 )   [MIL][BATT][OIL][TEMP][EPC]   ( Speedometer )   │
│        coolant temp ▮▮▮▯▯   fuel ▮▮▮▮▯   gear: 3   odo / trip            │
├───────────────────────────┬──────────────────────────────────────────────┤
│ DRIVER CONTROLS           │  Tabs: Live data │ Charts │ Faults │          │
│  Key: OFF ACC ON (START)  │        Diagnostics │ Monitors │ Bus trace │    │
│  Clutch ▮  Brake ▮  Gas ▮ │        Environment │ Vehicle info │ Settings │ │
│  H-pattern shifter 1–6 R  │                                              │
│  Handbrake · A/C · Lights │                                              │
│  Heater · Demister        │                                              │
└───────────────────────────┴──────────────────────────────────────────────┘
```

### 9.2 Driver controls
- **Ignition key:** OFF / ACC / ON / START. START is momentary and spring-returns to ON.
- **Pedals:** vertical sliders that can be dragged with the mouse or touch. They return to zero on release by default, with a "hold" lock option.
- **Keyboard:**

| Key | Action |
|---|---|
| ↑ / W | Accelerator, progressive ramp |
| ↓ / S | Brake |
| Space / C | Clutch |
| 1–6, R, N | Gears (needs clutch) |
| K | Key: hold = start |
| H | Handbrake |
| A | A/C |
| L | Lights |

- **Shifter:** clickable H-pattern widget.
- **Later:** gamepad, or a USB wheel and pedals through SDL.

### 9.3 Gauges
- Analog tachometer (redline 6500) and speedometer (0–240 km/h), drawn with QPainter so they scale with DPI.
- Coolant temperature and fuel level gauges, damped like a real cluster (the coolant needle sits mid-scale from ~75 to 105 °C).
- **Warning lamps:**
  - MIL: solid or flashing.
  - Battery, oil pressure, coolant overheat.
  - EPC / throttle (limp mode).
  - Glow of the key-on bulb check.
- **Extra gauge page:** MAP, lambda, STFT/LTFT bars, timing advance, injector pulse width and duty, VVT angle, knock retard per cylinder.

### 9.4 Panels
- **Live data:** every Mode 01 PID with engineering value, unit and raw hex bytes, plus ECU-internal values that OBD can't see (pulse width, VVT, knock retard, idle-speed state, LTFT cells, catalyst oxygen storage). **"Show truth" toggle** puts true plant values next to sensor and ECU values.
- **Charts:** up to 8 strip charts (pyqtgraph) with selectable signals, freeze and cursor readout, CSV export.
- **Faults:** grouped tree with toggle, severity slider, mode, intermittency, and a "clear all faults" button.
- **Diagnostics:**
  - Confirmed, pending and permanent DTCs with status, freeze frame and MIL state.
  - Mode 06 table.
  - Counters: warm-ups, distance/time since clear, distance with MIL.
  - Buttons: **Clear codes (internal)**, **Battery disconnect**, **Soak for N hours**.
- **Monitors:** each readiness monitor with status (supported / complete / incomplete / this cycle), Auto / Force complete / Force incomplete, and the drive-cycle helper hint.
- **Bus trace:** live CAN frames (RX/TX, ID, DLC, data, ISO-TP decode, OBD decode), filters, pause, candump-format export.
- **Environment:** ambient temperature (−30 to +45 °C), altitude/baro, fuel level, fuel octane, road grade, electrical load, cabin heater.
- **Vehicle info:** VIN (with check-digit validator), Calibration ID, CVN, ECU name, OBD region (US / EU), odometer.
- **Settings:** CAN interface, channel, bitrate, ID format, padding, response delay (for testing tester timeouts), Mode 04 policy, LTFT-reset-on-clear policy, units (metric / imperial in the UI only; OBD is always metric).

---

### 9.5 Engine sound
Synthesized from the simulation, not played from recordings, so that what happens to each cylinder is heard
(`ecusim/sound/synth.py`, pure numpy; `ecusim/sound/player.py`, Qt Multimedia output, ~100 ms buffer).
- **Firing events** placed sample-accurately from the crank angle, firing order 1-3-4-2, rpm/30 per second.
  Each fires with probability 1 − (that cylinder's misfire fraction) and a strength from its charge,
  combustion efficiency (lambda) and compression (`EngineCore.cyl_strength`). A firing excites the exhaust:
  damped pipe resonances (68 Hz – 2.1 kHz) plus a short bright burst that grows with load; the same waveform
  every time, so the upper harmonics slide with rpm as in a real recording. A cylinder that does not burn
  (misfire, fuel cut, cranking) gives a soft pumping puff. Level ∝ (rpm/800)^0.9 × strength.
- **Misfire cues**, as in a real engine: without its power stroke the crank slows, so the interval after a
  missing firing is stretched (10 % × (750/rpm)^1.5, at most 15 %, scaled by how much torque is missing): the
  uneven "putt-putt-putt — pah". The intake roar pulses with each firing (12 ms bursts), so a missing firing
  silences it too. Measured at the firing times with a dead cylinder at idle: its slot is 10.6 dB quieter
  (stock) / 9.7 dB (sport) and its interval 11 % longer; at 2000 rpm 7 dB and 2.4 %.
- **Layers:** intake/mechanical roar with air flow, pulsing with the firings; knock ping (~6.7 kHz, the bore's
  first circumferential mode) on knocking firings, probability from the plant's knock intensity; exhaust-leak
  tick per firing; vacuum-leak hiss ∝ √(leak flow); starter whine (~11× crank speed) and gear noise; fuel-pump
  prime buzz while it runs with the engine stopped; cooling-fan noise by fan stage.
- **Calibration** against a reference recording of a 4-cylinder start-and-rev (not shipped): energy centroid
  ≈ 2 kHz on revs, ~20 dB between idle and blips. `tools/render_engine_sound.py` renders any scenario and
  fault to a WAV without an audio device.
- **Sound types** (`PROFILES`): *stock* passes everything leaving the tailpipe (exhaust body, combustion burst,
  pumping puffs) through a silencer: 4th-order low pass at 380 Hz with a chamber resonance at 105 Hz; intake
  roar 120 Hz–1.1 kHz; plus a quiet mechanical layer (valve clicks at 8 per camshaft revolution, injector and
  belt noise, 1.5–6.5 kHz) that carries the top end, as when standing next to a car. The silencer also damps
  the pipe resonances (ring × 0.4), so each beat dies away before the next and a missing one leaves a gap. *Sport* is a straight
  pipe (no silencer, brighter burst, roar to 3 kHz, no mechanical layer). Knock (engine block) and an exhaust
  leak before the catalyst are never muffled.
- **UI:** *Engine sound (M)*, volume and sound type under *Switches*, saved in `config.json`; silent while paused.

## 10. Persistence
| File | Contents | Survives |
|---|---|---|
| `config.json` | CAN settings, ELM327 transports and their settings, UI layout, vehicle info, region | Everything |
| `kam.json` (keep-alive memory) | LTFT cells, idle-air learn, purge learn, knock adaptives, DTCs (confirmed, pending, history), freeze frame, monitor status, counters, in-use performance counters, odometer | Key off. Wiped by Battery disconnect. |
| `nvm.json` | Permanent DTCs, VIN, CALID/CVN | Battery disconnect |
| `presets/*.json` | Scenario presets | |
| On exit | Thermal state and timestamp. On next launch, soak is computed from wall-clock time elapsed, capped. | |

---

## 11. Project structure (planned)
```
ecu/
  docs/DESIGN.md
  pyproject.toml
  ecusim/
    app.py                 # entry point
    core/
      clock.py             # sim time, acceleration, stepping
      snapshot.py          # immutable state published per step
      calib/               # tables (YAML/JSON): VE, spark, idle, enrichment, thresholds
    plant/
      air.py fuel.py combustion.py rotation.py thermal.py
      exhaust.py catalyst.py evap.py electrical.py vehicle.py
    sensors/
      base.py              # transfer functions, fault modes
      definitions.py       # every sensor's wiring and fault hooks
    ecu/
      modes.py torque.py idle.py fuelling.py spark.py vvt.py
      fan.py charging.py limp.py
      diag/
        dtc.py monitors.py freeze_frame.py mode06.py iumpr.py
        rationality.py misfire.py catalyst_mon.py o2_mon.py evap_mon.py
    faults/
      catalog.py presets.py
    obd/
      can_transport.py     # python-can wrapper, adapter discovery
      isotp.py
      server.py            # request routing, functional/physical rules
      services/
        mode01.py mode02.py mode03_07_0a.py mode04.py mode06.py mode09.py
      pids.py              # PID registry: id, length, encoder, supported flag
    persistence/
      kam.py nvm.py
    ui/
      main_window.py
      widgets/ gauge.py tach.py lamps.py pedal.py shifter.py key_switch.py
      panels/ live_data.py charts.py faults.py diagnostics.py monitors.py
              bus_trace.py environment.py vehicle_info.py settings.py
  tests/
    test_isotp.py test_pid_encoding.py test_obd_rules.py
    scenarios/ test_cold_start.py test_warmup.py test_faults_*.py
  tools/
    tester.py              # minimal OBD tester for vcan/virtual bus
```

---

## 12. Verification

### 12.1 Automated
- **Protocol unit tests:**
  - ISO-TP segmentation and reassembly, BS and STmin handling, timeouts.
  - Every PID encoder checked against J1979 worked examples.
  - Multi-PID requests.
  - Functional vs physical negative-response rules.
- **Headless scenario tests** (time-accelerated). Each asserts behaviour, for example:
  - Cold start at 15 °C: crank-to-run < 2 s, flare to 1400–1600 rpm, closed loop within 60 s, fuel status 1 → 2, cat > 300 °C within 45 s.
  - Warm-up at idle: ECT 15 → 90 °C in 10–16 min, idle 1150 → 750 rpm.
  - Healthy closed loop: |STFT| < 5%, |LTFT| < 3%, B1S2 0.6–0.75 V steady.
  - 1.5 mm vacuum leak: LTFT idle cell > +15% within 5 min. P0171 pending on trip 1, confirmed on trip 2 with MIL.
  - Catalyst at 20% health: P0420 pending after the first catalyst monitor run.
  - Misfire cylinder 3 at 20%: MIL flashing, P0303.
  - Mode 04: monitors all incomplete, DTCs gone, permanent DTC retained.
  - WOT 2nd gear pull: rev limiter at 6700, 0–100 km/h in a plausible 10–12 s.

### 12.2 With real tools
- Linux `vcan0` plus `tools/tester.py`, then a real adapter loopback (two adapters).
- python-OBD, ELM327-based phone apps (Torque, Car Scanner), OBDLink MX+/SX, and a generic handheld scan tool. Check protocol auto-detect, VIN read, readiness, DTC read and clear, freeze frame, Mode 06.
- Test 250 kbit/s and 29-bit modes against tools that probe every protocol.

---

## 13. Milestones
| # | Deliverable | Done when |
|---|---|---|
| M1 | Headless plant + core ECU (air, fuel, spark, idle, thermal, closed loop), plotting script | Cold-start and warm-up scenario tests pass |
| M2 | CAN transport, ISO-TP, Mode 01 / 09 server on vcan or virtual bus | python-OBD reads RPM, ECT and VIN live |
| M3 | Qt UI: driver controls, gauges, live data, charts, CAN setup, vehicle model | Can drive away, shift, stall, cruise |
| M4 | Diagnostics: DTC manager, monitors, freeze frame, Mode 02/03/04/06/07/0A, persistence | Two-trip logic and Mode 04 scenarios pass |
| M5 | Fault catalogue + presets, EVAP, catalyst and O2 monitors, drive-cycle helper | All fault scenario tests pass |
| M6 | Hardware validation on Linux, Windows and macOS with CANable and PCAN; packaging | Real scan tools work on all 3 OSes |
| M7 | ELM327 adapter emulation (§7.7): TCP, pty, serial, Bluetooth, each switchable | python-OBD works over TCP and pty; an Android app works over Wi-Fi and Bluetooth; a Windows app works through com0com |
| M8 | Automatic gearbox with torque converter and TCM as a second diagnostic module (§15) | Stall test, shifts, lock-up and creep tests pass; scan tools and the ELM327 emulation see both modules; every transmission fault sets its codes |
| M9 | Selectable engine: 1.6 L or 2.0 L, each with its own ECU calibration (§16) | The 1.6 results are unchanged; the 2.0 passes the start, idle, full-load and stall tests; every fault sets its codes on both engines with both gearboxes |
| M10 | 1.6 L common-rail turbo diesel (Euro 5: oxidation catalyst + DPF, VGT, EGR, glow plugs) with diesel OBD (§17) | Cold and warm starts with glow plugs, boost and rail pressure follow their setpoints, a DPF regeneration runs end to end; diesel PIDs and the compression-ignition readiness set read correctly in python-OBD; every diesel fault sets its codes with both gearboxes; the petrol results are unchanged |
| M11 | Power-split hybrid and plug-in hybrid (eCVT, two motor-generators, high-voltage battery, charging) with a hybrid control module and a battery module on the bus (§18) | Engine start/stop, EV driving, regenerative braking and charging behave as designed; hybrid PIDs and codes read correctly in python-OBD from all three modules; every hybrid fault sets its codes; the petrol and diesel results are unchanged |

---

## 14. Open items / future
- UDS (ISO 14229) on the same ISO-TP stack: `0x10`, `0x22` (VIN `F190`, pulse width, VVT and other internal values), `0x19`, `0x14`, `0x3E`, `0x27` with a simulated seed/key.
- A third module (ABS) for tools that scan several modules (the TCM arrives with M8, §15).
- Replaying recorded real-car logs to tune the calibration tables.
- Gamepad, wheel and pedal input.
- BLE (Bluetooth Low Energy) ELM327 emulation, for iPhone apps that only support BLE adapters.

---

## 15. Automatic gearbox and transmission control module (M8)

**Goal:** the car can be set up with the 6-speed manual or a **6-speed automatic with a torque converter**,
controlled by its own **transmission control module (TCM)**. The TCM is a second diagnostic module on the
bus, as in a real car, so scan tools find two modules, each with its own codes.

### 15.1 Choosing the gearbox
- *Vehicle info* tab: **Gearbox: 6-speed manual / 6-speed automatic**. It is part of the car, so it can only be
  changed with the key off; saved in `config.json`. Default: manual (everything in §1–14 stays true).
- Command line: `--gearbox manual|automatic`.

### 15.2 Torque converter (plant)
Pump on the crankshaft, turbine on the gearbox input, capacity factor model:
- Pump torque `T_p = (n_p / K(SR))²` with `n_p` in rpm and `K` in rpm/√Nm; speed ratio `SR = n_t / n_p`.
- Turbine torque `T_t = TR(SR) · T_p`: torque ratio **2.0 at stall**, falling linearly to **1.0 at the coupling
  point SR ≈ 0.85**; above it the converter is a fluid coupling.
- **K ≈ 200 rpm/√Nm** at stall, so a **stall test** (brake held, full throttle in D) settles at **≈ 2,400 rpm**.
- **Creep:** in D at idle the converter loads the engine ~10–15 Nm and pushes the car at walking pace with
  the brake released.
- **Lock-up clutch** (TCC) in parallel: capacity commanded by the TCM; slipping (≈ 50 rpm, controlled) or
  fully applied. Engaged from 3rd/4th above ≈ 50–60 km/h at light load, released for kickdown and braking.
- Slip power (pump − turbine speed × torque) heats the fluid (§15.6).

### 15.3 Gearbox (plant)
- 6 forward ratios **4.15 · 2.37 · 1.56 · 1.16 · 0.86 · 0.69**, R 3.39, final drive 3.75: 100 km/h in 6th
  locked ≈ 2,200 rpm, close to the manual's 6th.
- **Clutch-to-clutch shifts** in two phases, ≈ 0.4 s at light throttle to ≈ 0.25 s at full: *torque phase*
  (torque moves from the off-going to the on-coming clutch) then *inertia phase* (engine speed moves to the new
  gear). During the inertia phase the TCM asks the ECM for a **torque reduction**, done with spark retard;
  visible in live data as a spark dip on every shift.
- A slipping clutch (fault) stretches the inertia phase and lets the engine flare; the measured gear ratio is
  wrong while it slips.
- Parking pawl in P: locks the output below ≈ 5 km/h (ratchets above).

### 15.4 TCM logic
- **Selector P R N D M** with **+/−** in M (manual mode). Shift interlock: leaving P needs the brake. The
  starter only cranks in P or N (range sensor).
- **Shift schedule:** up/downshift speed as a function of pedal (economy at light pedal, late shifts at full
  pedal), with hysteresis; **kickdown** above ≈ 90 % pedal; coast downshifts when braking; no upshift while
  the wheels are being braked hard.
- **Manual mode:** holds the gear; refuses a downshift that would over-rev; shifts up itself at the rev limiter.
- **Lock-up control** (§15.2) and **N→D engagement** (a soft clunk: torque ramps over ≈ 0.3 s).
- **Failsafes / limp:** with a failed shift solenoid or speed sensor: fixed 3rd gear (or the gear it is stuck in),
  no lock-up, MIL via the ECM.
- Talks to the ECM over a simulated powertrain bus: torque reduction request, engine speed and torque,
  pedal, TCC state. Not on the diagnostic CAN (that only carries diagnostics, as on a real car's OBD port
  behind a gateway).

### 15.5 Engine side (ECM)
- Idle-speed control sees the converter's load in D (feed-forward on N→D and D→N, idle-up while the A/C
  and D load add up), so the idle dips slightly and recovers on engagement.
- Torque reduction on request (spark retard, then fuel cut for large requests).
- New Mode 01 PIDs (both gearboxes): **61** driver's demand torque %, **62** actual engine torque %,
  **63** engine reference torque (Nm), **8E** engine friction torque %. **65** auxiliary input/output status:
  "automatic transmission in neutral/drive" or "manual transmission in neutral/gear".
- **P0700** "TCM requested MIL": the ECM stores it when the TCM has a confirmed emission-related code and
  lights the MIL, as on real cars.

### 15.6 Fluid temperature
Warms with the engine (cooler in the radiator) plus converter and clutch slip power; cooled with road speed.
Normal 70–95 °C; towing or a long climb in a low gear with the converter unlocked can reach 120 °C+, where the
TCM locks the converter earlier and above 130 °C sets **P0218** (fluid over temperature). New environment
setting: **trailer mass** (0–1,500 kg).

### 15.7 TCM on the diagnostic bus
| | 11-bit | 29-bit |
|---|---|---|
| Functional request (both modules answer) | `0x7DF` | `0x18DB33F1` |
| TCM physical request / response | `0x7E1` / `0x7E9` | `0x18DA18F1` / `0x18DAF118` |

- `EcuCanServer` gets one ISO-TP link and one response ID per module; a functional request gets an answer
  from each module (the TCM a few ms after the ECM, as real modules are not simultaneous).
- **TCM generic OBD:** Mode 01: supported-PID bitmaps, **01** (its own MIL request / DTC count; comprehensive
  component monitor), **A4** transmission actual gear and actual gear ratio. Modes **03 / 07 / 0A** its codes,
  **04** clears its codes, **02** freeze frame (gear, speed, TFT, engine speed and load at the fault), **09**
  CALID / CVN / ECU name "TCM-AT6".
- The **ELM327 emulation** forwards both answers: with headers on one line per frame (`7E8 …`, `7E9 …`), with
  headers off both responses in turn, as a real ELM327 prints them; `ATSH7E1` talks to the TCM alone.
- Fluid temperature, turbine and output speed, slip and solenoid states are not generic OBD (manufacturer
  Mode 22 on real cars); the simulator shows them in its own live data and charts.

### 15.8 Transmission codes
| Code | Meaning | Set by |
|---|---|---|
| P0705 | Range sensor circuit | selector position implausible |
| P0711 / P0712 / P0713 | Fluid temperature sensor range / low / high | sensor faults |
| P0715 | Input (turbine) speed sensor | sensor fault, implausible vs engine speed with TCC locked |
| P0720 | Output speed sensor | sensor fault, implausible vs vehicle speed |
| P0730, P0731–P0736 | Incorrect gear ratio (any / 1st–6th) | measured ratio ≠ commanded after the shift settles |
| P0741 / P0742 | Converter clutch stuck off / on | slip too high when commanded locked / too low when released |
| P0750 / P0755 / P0760 / P0765 | Shift solenoid A / B / C / D | solenoid circuit fault (limp mode) |
| P0218 | Fluid over temperature | > 130 °C for 10 s |
| P0700 (ECM) | TCM requested MIL | any confirmed emission-related TCM code |

### 15.9 Faults to inject
Slipping clutch in a chosen gear (severity), converter clutch stuck off / stuck on, shift solenoid A–D stuck
(limp), input / output speed sensor (open, noisy), fluid temperature sensor (open, short, offset), low fluid
level (slip in all gears, overheating), and trailer towing (Environment).

### 15.10 User interface
- **Driver panel (automatic):** the clutch pedal is replaced by the selector **P R N D M** and **+ / −**;
  keys **P R N D M**, **+ / −** (and **1–6** to pick a gear in M). The cluster shows `P`, `R`, `N`, `D4`, `M3`.
- **Live data / charts:** TCM values (selector, commanded and actual gear, turbine and output speed, converter
  slip, lock-up state, fluid temperature, line pressure) and a *Transmission* chart preset.
- **Diagnostics / Monitors:** a module selector (ECM / TCM).

### 15.11 Teaching scenarios
Stall test (good converter vs slipping clutch); watching lock-up engage on a cruise (rpm drop, slip → 0);
a slipping 3rd gear diagnosed from P0733 and its freeze frame; limp mode from a shift solenoid; overheating
fluid while towing up a grade.

### 15.12 Verification
Unit tests for the converter curves (stall speed 2,300–2,500 rpm at full throttle, creep speed, coupling
point), shift sequence and timing, kickdown, lock-up engage/release, torque reduction; OBD tests with two
responders (functional and physical, 11- and 29-bit, multi-frame from both); ELM327 with headers on/off;
every transmission fault in the fault sweep with the expected codes; python-OBD lists both modules' codes.

---

## 16. Selectable engine (M9)

**Goal:** the car can be built with the **1.6 L** (everything in §1–15) or a **2.0 L** version of the same
engine family: same layout (4 cylinders, DOHC, port injection, same sensors and diagnostics), more torque. The
6-speed gearboxes do not need the bigger engine; it is a choice of performance, like on a real model range.

### 16.1 Choosing the engine
- *Vehicle info* tab: **Engine: 1.6 L / 2.0 L** with a **Fit engine** button, next to the gearbox. Key off only;
  saved in `config.json` (`"vehicle": {"engine": "1.6", "gearbox": ...}`). Default 1.6.
- Command line: `--engine 1.6|2.0`.
- Fitting the other engine also fits **its ECU calibration**, as a dealer reflash would: the ECM's codes,
  freeze frames, learned values (fuel trims, idle learning) and readiness are cleared. Readiness then has to be
  earned again with a drive cycle, a teaching point of its own. The TCM keeps its codes.

### 16.2 The two engines
| | 1.6 L | 2.0 L |
|---|---|---|
| Displacement | 1,598 cc | 1,999 cc |
| Peak torque (PID 63 reference) | ≈ 158 Nm | ≈ 196 Nm |
| Peak power | ≈ 90 kW (120 hp) | ≈ 109 kW (146 hp) |
| Throttle body | 52 mm | 58 mm |
| Intake manifold | 2.5 L | 3.0 L |
| Injectors (at 300 kPa) | 2.75 mg/ms | 3.45 mg/ms |
| Rotating inertia | 0.15 kg·m² | 0.18 kg·m² |
| Coolant / oil heat capacity | 24 / 8 kJ/K | 27 / 9 kJ/K |
| Catalyst oxygen storage | 0.6 g | 0.75 g |
| Rev limiter (cut / resume) | 6,700 / 6,600 rpm | 6,500 / 6,400 rpm (longer stroke) |
| Clutch capacity (manual) | 250 Nm | 300 Nm |
| Converter K at stall (automatic) | 200 rpm/√Nm | 180 rpm/√Nm (stall ≈ 2,450 rpm) |
| Calibration ID | `SIM16DOHC-E0101` | `SIM20DOHC-E0101` |
| Default VIN (engine code, positions 5–7) | `1SMEC16D…` | `1SMEC20D…` |

Shared by both: VE and MBT shapes (same head design), friction curve, starter, fuel system pressure, sensor
types, gear ratios and final drive, idle speeds, all diagnostic thresholds that are relative (load, trims,
misfire %, catalyst index). The CVN differs because it is computed from the calibration (§7.5).

### 16.3 Calibration as data
Today the ECU calibration is module constants (`ecusim/ecu/cal.py`, ~90 names) and the plant has one
`EngineSpec`. M9 turns both into **per-variant data**:
- `calib/engines.py` holds the variants: the 1.6 values are the base, and a variant is the base plus a short
  list of overrides (the table above). One place to read what differs; a 1.8 L later is one more entry.
- The plant gets `replace(SPEC, **overrides)`; it already takes its spec as an argument.
- The ECM, its fuel, spark, air and input modules read `self.cal` instead of the module, built from the
  variant when the ECM is created. Values that follow from others are computed, not repeated
  (full cylinder charge from displacement, reference and indicated torque from the torque curve).
- Two simulators with different engines can therefore live in one process (tests, and the UI replacing the
  car when the engine is changed).
- Sensor transfer functions and the TCM calibration stay shared.

### 16.4 Things the bigger engine changes on purpose
- **MAF range:** the same 150 g/s sensor fits. Peak airflow at full load is ≈ 120 g/s warm (4.2 V) and
  ≈ 145 g/s at −20 °C (4.5 V), below the 4.8 V *circuit high* limit (the 1.6: 96 / 115 g/s). A test keeps it so.
- **Idle air:** the feed-forward airflow scales with friction: `IDLE_FF_GPS` +15 %, cat-heating and dashpot
  air +20 %, so the idle integrator sits near zero when warm, as on the 1.6; the idle PI gains stay.
- **Converter:** a tighter converter (lower K) keeps the stall speed near the 1.6's, as a real converter is
  matched to its engine; gear-clutch capacity is checked against the 2.0's turbine torque.
- **Torque PIDs:** 61/62/8E are percentages of the new reference torque; PID 63 reports 196 Nm.
- **ECU models of the engine:** the thermostat monitor's coolant warm-up model (P0128, heat capacity) and the
  exhaust temperature model behind the catalyst estimate (full-load airflow) are calibration values, so the 2.0's
  larger coolant volume does not set a false P0128 after a cold start.
- **Automatic, M mode:** the TCM shifts up by itself at 6,300 rpm instead of 6,500, below the 2.0's limiter.
- **VSS plausibility (P0500):** tested above 30 % relative load on the 1.6 and 24 % on the 2.0, which does the
  same driving at a lower relative load.
- **Window title, cluster and docs:** "1.6 DOHC" becomes the fitted engine's name.

### 16.5 Verification
- The 1.6 stays the reference: every existing test and the fault sweep must give the same results unchanged.
- 2.0 tests: cold and warm start; idle 750 ± 50 rpm with stable trims; full-load torque 190–200 Nm and
  no MAF code at −20 °C full throttle (MAF below 4.7 V); rev limiter at 6,500 rpm; stall test 2,300–2,600 rpm; 0–100 km/h
  quicker than the 1.6 with both gearboxes.
- Fault sweep on the 2.0 with the manual and with the automatic: every fault sets its expected codes
  (`tools/fault_sweep.py --engine 2.0 [--automatic]`). Result: the same codes as the 1.6, except that a 40 % dirty
  MAF also misfires on the 2.0: it runs lean (λ ≈ 1.45) during open-loop accelerations, as the 1.6 does, but for
  longer.
- OBD: CALID, CVN and PID 63 follow the fitted engine; changing the engine with the key off clears the
  ECM's codes and readiness, and is refused with the key on.

---

## 17. Common-rail turbo diesel (M10)

**Goal:** a third engine choice, a **1.6 L common-rail turbo diesel** of around 2014 (Euro 5), so the simulator
teaches the diesel systems a technician meets: **variable-geometry turbo, common rail, glow plugs, EGR,
oxidation catalyst and diesel particulate filter (DPF)**, with the generic OBD a scan tool reads from a diesel.
Euro 6 SCR / AdBlue (NOx sensors, dosing) is left for later (§17.12).

### 17.1 Choosing it
*Vehicle info → Engine:* **1.6 L CR turbo diesel**, a variant of §16 (`"1.6d"`, `--engine 1.6d`), fitted the same
way (ignition off, a reflash: the ECM's memory starts empty). Unlike the 1.6 / 2.0 it is a different **engine
family**: the variant selects the diesel plant and the diesel ECM strategy instead of only overriding numbers.
Both gearboxes: the manual with a 280 Nm-rated clutch and a taller final drive; the automatic with a converter
matched to the diesel's low-speed torque (stall ≈ 2,000 rpm).

### 17.2 The engine
| | |
|---|---|
| Displacement, layout | 1,598 cc, 4 cylinders, 16 valves, compression 16:1 |
| Output | ≈ 85 kW (115 hp) at 3,750 rpm; ≈ 270 Nm from 1,750 to 2,500 rpm |
| Speeds | idle 800 rpm (≈ 950 cold); governor from 4,500, fuel off at 5,000 rpm |
| Fuel | common rail, 250 bar at idle to 1,800 bar at full load; solenoid injectors, pilot + main + post injection |
| Air | variable-geometry turbo, ≈ 2.4 bar absolute boost, intercooler, EGR with cooler, intake throttle |
| Exhaust | oxidation catalyst (DOC) and DPF in one can close to the turbo, wideband O2 sensor before it |
| Start | glow plugs, one per cylinder, driven by a glow-plug control module |

Identity: CALID `SIM16CRTD-D0101`, engine code `D6` in the VIN, Mode 01 PID **51 = 4 (diesel)**.

### 17.3 Plant (`ecusim/plant/diesel/`)
- **Combustion:** torque from the injected quantity (mg/stroke) and injection timing, no throttling losses;
  λ from ≈ 1.2 at full load to > 6 at idle. Too little air for the fuel (λ < ≈ 1.15) gives **smoke** and no
  more torque; the smoke is visible in the soot rate and the λ PID.
- **Ignition by compression:** a cylinder fires when the compression temperature (from intake temperature,
  cranking speed, glow-plug temperature) exceeds the fuel's ignition point. Cold and slow cranking without
  glow plugs misfires until the engine warms; a dead plug makes its cylinder rough for the first minute.
- **Common rail:** rail volume and pressure from the high-pressure pump (driven by the engine, ≈ 1:2), the
  **inlet metering valve** (sets how much fuel the pump compresses), the **pressure-control valve** on the rail
  (relief), injector consumption and leak-back. Cranking must build ≈ 150 bar before injection is allowed.
- **Turbocharger:** shaft speed (to ≈ 200,000 rpm) from turbine power minus compressor power and bearing
  losses; turbine flow area set by the **VGT vanes** (closed = more boost at low speed, more back-pressure);
  compressor pressure ratio and efficiency from a simple map; real **turbo lag**. Intercooler outlet
  temperature from road speed and charge flow.
- **EGR:** flow through the valve from exhaust back-pressure minus boost; cooled; it displaces fresh air, so
  the MAF reading falls as EGR opens. The intake throttle closes a little to drive EGR at light load.
- **DOC:** burns HC and CO; post-injected fuel releases heat in it (raises the DPF inlet temperature).
- **DPF:** soot mass (g) from engine-out soot; **passive** burn above ≈ 300 °C (NO₂), **active** above
  ≈ 580 °C (O₂); ash grows slowly and is never burnt. **Differential pressure** from exhaust flow, soot and
  ash (≈ 1–3 kPa clean at cruise, 15–25 kPa loaded at high flow).
- **Glow plugs:** tip temperature from power and cylinder cooling; ≈ 1,000 °C in 2–3 s.
- **Thermal:** a diesel warms up slowly (little waste heat at light load); the coolant model takes the
  smaller heat input into account.

### 17.4 Sensors and actuators
New sensors (each with circuit faults like the petrol ones): **rail pressure** (0.5–4.5 V, 0–2,000 bar),
**boost pressure + charge air temperature** (0.5–4.5 V, 20–350 kPa), **DPF differential pressure**
(0.5–4.5 V, 0–100 kPa), **exhaust temperature** ×3 (before the turbo, before the DOC, before the DPF),
**fuel temperature**, **EGR valve position**, **VGT position**. Kept: MAF, wideband O2 (before the DOC),
coolant, oil, intake air, pedal, crank and cam, battery. The MAF has a larger housing than the petrol's (full
scale 260 g/s: a boost leak's escaping air passes it too). There is no turbo speed sensor, so PID 74 is not
supported. Not on the diesel: knock, narrow-band O2, EVAP pressure, the second throttle track.

Actuators: injectors (quantity and timing per pulse), inlet metering valve, rail pressure-control valve,
VGT, EGR valve, intake throttle, glow-plug module (with a diagnostic line, so it reports a failed plug).

### 17.5 ECU strategy (`ecusim/ecu/diesel/`)
- **Torque structure:** pedal → torque request → injected quantity, limited by the **smoke limiter** (minimum
  λ from the MAF and boost), the torque limiter, the TCM's torque reduction, and the governor at high rpm.
- **Idle:** speed control by fuel quantity (no throttle), with A/C and drive-engaged feed-forward.
- **Rail pressure:** setpoint map (rpm × quantity), closed loop on the metering valve; the pressure-control
  valve for fast pressure drops and cold fuel.
- **Boost:** setpoint map, closed loop on the VGT with a feed-forward position; overboost protection.
- **EGR:** MAF setpoint map (rpm × quantity); the EGR valve (and the intake throttle at light load) trims
  the measured MAF to it; EGR off when cold, at full load and during regeneration.
- **Injection:** pilot (noise), main, timing by rpm, quantity and coolant temperature; **cylinder balance**
  at idle (per-cylinder corrections from crankshaft speed, as a real diesel ECU learns them).
- **Glow plugs:** pre-glow 0–8 s by coolant temperature (lamp on), glow during cranking, post-glow up to
  3 min below ≈ 20 °C.
- **DPF management:** a **soot model** (from fuel used, driving and the differential pressure, the larger of
  the two); **active regeneration** at ≈ 80 % load target: post-injection, intake throttle, EGR off, raised
  idle, until the soot model is near zero; the DPF lamp when it cannot regenerate (short trips). A
  **service regeneration** from the Diagnostics tab, as a scan tool's service function would start.

### 17.6 Generic OBD on the diesel
- **PID 01** reports *compression ignition* and the diesel monitor set: **NMHC catalyst** (the DOC),
  **boost pressure**, **exhaust gas sensor**, **PM filter**, **EGR**; misfire, fuel system and comprehensive
  components as before. No catalyst / O2 / EVAP / heated catalyst / secondary air bits.
- **Live PIDs added:** 23 rail pressure; 2C/2D commanded EGR and EGR error; 5D injection timing; 5E fuel rate;
  69 commanded/actual EGR; 6A commanded intake air flow; 6B EGR temperature; 6D fuel pressure control
  (commanded/actual rail pressure, fuel temperature); 70 boost pressure control (commanded/actual); 71 VGT
  control (commanded/actual position); 75 turbo inlet/outlet temperatures; 77 charge air
  temperature; 78 exhaust temperatures (bank 1, sensors 1–3); 7A DPF (differential pressure); 7C DPF
  temperature; 8B aftertreatment status (regeneration in progress, normalised trigger); 87 manifold pressure
  wide range (boost above 255 kPa); A2 cylinder fuel rate; 65 includes the **glow-plug lamp** bit.
- **Not supported on the diesel:** 03 fuel system status, 06–09 fuel trims, 0E timing advance, 14/15 narrow-band
  O2, 2E/32 EVAP. The supported-PID bitmaps follow the fitted engine, as on a real car.
- **Mode 06:** test results for boost (overboost / underboost), EGR flow, rail pressure, the DOC, the DPF
  (efficiency from differential pressure vs flow) and the wide-range O2 sensor, using the J1979 diesel
  monitor IDs (exact MID / TID pairs fixed during implementation).
- **Misfire** is monitored at idle (as OBD requires on diesels), from the cylinder-balance corrections and
  crankshaft speed.

### 17.7 Diesel codes
| Code | Meaning | Set by |
|---|---|---|
| P0087 / P0088 | Rail pressure too low / too high | actual vs setpoint, metering valve at its limit |
| P0093 | Fuel system large leak | pressure falls faster than injection explains |
| P0191–P0193 | Rail pressure sensor range / low / high | sensor faults |
| P0001–P0003 | Fuel volume (metering valve) regulator circuit | actuator faults |
| P0234 / P0299 | Overboost / underboost | boost vs setpoint for > 5 s |
| P2263 | Boost system performance | slow response to a step in the setpoint |
| P0236–P0238 | Boost sensor range / low / high | sensor faults |
| P0045 / P2563 | VGT actuator circuit / position sensor | actuator faults |
| P0380, P0671–P0674 | Glow plug circuit / cylinder 1–4 | glow-plug module diagnosis |
| P0401 / P0402 | EGR flow insufficient / excessive | MAF vs setpoint with the valve at its limit |
| P0403, P0405 / P0406 | EGR control / position sensor | actuator and sensor faults |
| P0420 | Oxidation catalyst efficiency | too little heat release during post-injection |
| P2002 | DPF efficiency below threshold | differential pressure too low for the flow (cracked or removed) |
| P2463 | DPF soot accumulation | soot model over the limit, regeneration not possible |
| P2459 | DPF regeneration frequency | regenerations too close together |
| P2453 | DPF pressure sensor range / performance | not zero at standstill, or no pressure under flow (pipe off) |
| P2454 / P2455 | DPF pressure sensor circuit low / high | sensor faults |
| P0545/P0546, P2032/P2033, P242C/P242D | Exhaust temperature sensors 1 / 2 / 3, circuit low / high | sensor faults |
| P0097 / P0098 | Charge air temperature sensor circuit low / high | sensor faults |
| P0182 / P0183 | Fuel temperature sensor | sensor faults |
| P0263, P0266, P0269, P0272 | Cylinder 1–4 contribution / balance | balance correction at its limit |
| P0101 | MAF range / performance | MAF vs the boost-and-speed model |

### 17.8 Faults to inject
Boost leak after the intercooler (severity), VGT stuck open / closed / sticking, weak high-pressure pump,
leaking injector (return flow), injector delivering too much / too little (one cylinder), rail pressure sensor
faults, metering valve stuck, glow plug open (one cylinder) and glow-plug module failure, EGR stuck open /
closed, blocked DPF (heavy soot or ash), cracked / removed DPF, DPF pressure pipe off or blocked, exhaust
temperature sensor faults, dirty MAF, intake restriction. The petrol-only faults (spark, knock, EVAP, O2
heaters, catalyst oxygen storage) are hidden on the diesel, as the transmission faults are on the manual.

### 17.9 User interface
- **Cluster:** glow-plug lamp (amber coil) and DPF lamp; tachometer red zone from 4,500 rpm. Start sequence:
  key on, wait for the glow-plug lamp, then crank.
- **Live data / charts:** the diesel values (boost and VGT, rail pressure and both valves, EGR and MAF
  setpoint, injected quantity, injection timing, glow-plug state, exhaust temperatures, soot load, DPF
  differential pressure, regeneration state, cylinder-balance corrections) and presets: *Boost*, *Rail
  pressure*, *EGR*, *DPF / regeneration*, *Glow plugs / cold start*.
- **Diagnostics:** *Start DPF regeneration* (service), next to *Clear codes*.
- **Environment:** a **soot-load preset** (empty / normal / needs regeneration / blocked) so regeneration can
  be shown without hours of driving; the time-scale control speeds up the regeneration itself.
- **Sound:** a diesel voice: harder combustion knock (strongest cold and at idle), turbo whistle rising with
  shaft speed, the injector tick, a quieter overrun; the petrol voice is unchanged.

### 17.10 Code structure
The diesel is a second engine family next to the petrol one, sharing everything around it:
- `Plant` builds the petrol or the diesel engine parts from the variant's family; `Readings` and
  `Actuators` gain the diesel channels (unused on the petrol, and the other way round).
- `DieselECM` shares the ECM's modes, inputs framework, diagnostics, DTC manager, freeze frame and KAM; its
  controllers and monitors are the diesel set. The OBD server takes the supported PIDs and the PID 01 layout
  from the ECM.
- The fault catalogue gains a `family` filter like the gearbox one (`needs`).

### 17.11 Teaching scenarios
Cold start at −10 °C with a dead glow plug (rough running for the first half-minute, P067x); a boost leak (the
MAF counts the escaping air: P0401, the VGT closes further; a big leak sets P0299); a VGT stuck closed (overboost P0234) and stuck open (lag,
P0299); a weak high-pressure pump (P0087, long cranking, cutting out at full load); watching an active
regeneration (post-injection, temperatures climbing, soot falling, raised idle) and why short trips block it
(P2463, DPF lamp); a cracked DPF (P2002, differential pressure near zero); a DPF pressure pipe off (P2453);
EGR stuck open (smoke, low MAF, P0402). See USAGE scenarios K, L and M.

### 17.12 Later (not in M10)
Euro 6 SCR with AdBlue (NOx sensors before / after, dosing, PIDs 83 / 85 / 8B extension, P20xx codes), a lean
NOx trap, a wastegate turbo option, the 2.0 diesel, UDS service functions (injector coding, DPF reset).

### 17.13 Verification
- Starts: warm; cold at −10 °C with and without glow plugs (start time, smoke, misfire at idle settling);
  cranking builds rail pressure before injection.
- Steady state: idle 800 ± 30 rpm; full-load torque 260–280 Nm at 2,000 rpm, ≈ 85 kW at 3,750 rpm; boost and
  rail pressure within 5 % of their setpoints in steady state; turbo lag (boost reaches 90 % of the setpoint
  1–2 s after a step from light load at 2,000 rpm).
- EGR lowers the MAF to its setpoint at part load and closes at full load; λ never below the smoke limit.
- A full active regeneration: DPF inlet ≥ 580 °C, soot model and differential pressure fall, ends by itself.
- OBD: python-OBD reads the diesel PIDs, PID 01 decodes as compression ignition with the diesel monitors, the
  supported-PID bitmaps change when the engine is changed.
- Fault sweep with the diesel on both gearboxes: every diesel fault sets its codes; the petrol sweeps unchanged.

### 17.14 As built (M10)
**Code:** `calib/diesel.py` (the engine), `plant/diesel.py` (combustion, rail, air path with VGT and EGR,
aftertreatment, glow plugs), `sensors/diesel.py`, `ecu/diesel/` (calibration, ECM, inputs, monitors). The
simulator builds the diesel parts when the variant's family is `"diesel"`; the OBD server takes the supported
PIDs, freeze-frame PIDs and the in-use counter PID (08 / 0B) from the ECM's snapshot. Faults carry a `family`
(petrol-only faults are hidden and skipped on the diesel); `tools/fault_sweep.py --engine 1.6d [--automatic]`.

**Solvers:** the intake manifold is integrated implicitly (backward Euler, root-found each step, like the
petrol's); the exhaust manifold is quasi-steady (its volume fills in milliseconds); the rail's leakage term is
implicit (stiff at 1,800 bar).

**How the diesel monitors decide** (all complete on the standard drive cycle with either gearbox):
- *NMHC catalyst:* at a steady warm cruise, 40 s of intrusive 2 mg post-injection; the ECU models the catalyst
  outlet with and without that heat (first order: catalyst heat capacity over the exhaust's heat flow) and needs
  at least 40 % of the expected rise. Healthy ≈ 75 %.
- *Boost:* overboost / underboost 3 s outside ±40 / 35 kPa (underboost only with the VGT at its limit);
  response to a step (90 % within 4 s, P2263); ready after 3 s on target under boost.
- *Exhaust gas sensor:* in an overrun fuel cut the exhaust is fresh air: the wideband must read λ > 3 within 4 s
  (P0133).
- *PM filter:* differential pressure over flow (from MAF and fuel, at ≥ 0.04 m³/s) against a clean filter's
  (P2002 below 40 %); soot estimate over 30 g (P2463); regenerations too close together (P2459).
- *EGR:* with the valve shut the MAF must match the cylinder-filling model; the EGR position sensor decides
  whether a low MAF is a leaking valve (P0402) or a MAF fault (P0101). With EGR flowing the MAF must fall (P0401).
  When the drive offers no closed-valve case the monitor shuts the valve for a few seconds itself.
- *Fuel system (continuous):* rail pressure 250 bar off its setpoint with the metering valve at its limit (P0087 /
  P0088); once per drive an **intrusive decay test**: in an overrun fuel cut the metering valve shuts for about a
  second and the rail's pressure decay is measured (healthy ≈ 0.2 /s, a worn injector's leak-back ≈ 1.2 /s,
  limit 0.6 /s: P0093). A weak pump and a leaking injector look the same at idle (more metering), so the decay
  test is what tells them apart. Cylinder balance corrections at their ±2.5 mg limit for 10 s: P0263–P0272.
- *Misfire:* at idle only, from crankshaft speed, as OBD asks of diesels; the MIL does not flash.

**Calibration notes:** boost and EGR setpoints follow the driver's demand, not the smoke-limited quantity (keyed
on the limited quantity they hold each other back at low speed). The VGT has a small derivative term on the boost
rate; overboost protection cuts the quantity at once. The ECU's coolant and exhaust temperature models use the
diesel's own heat figures. The automatic's shift schedule scales with the engine's speed range (the diesel shifts
by about 4,400 rpm at full throttle), and the static brake hold was raised to 2.4 × the braking force so the
brakes hold the diesel's stall test (~2,100 rpm).

**Measured:** 261 Nm at 2,000-2,500 rpm, 85 kW at 3,750 rpm; boost lag about 1.2 s from light load at
2,000 rpm; 0–100 km/h about 9 s with the automatic; 100 km/h in 6th at about 2,050 rpm, 3.9 L/100 km; idle
800 rpm with about 30 % EGR; a service regeneration takes about 21 minutes from 12 g of soot (about 4 of them
heating the filter), at 620 °C before the filter. Fault sweep: every diesel fault sets its codes on both gearboxes. The petrol sweeps with the manual are
identical to before M10; with the automatic they set the same codes, except which cylinders a coolant-sensor
fault's random misfires land on (the stronger static brake hold changes the run slightly).

---

## 18. Power-split hybrid and plug-in hybrid (M11)

**Goal:** a **full hybrid** and a **plug-in hybrid** with a **power-split eCVT**, the design most hybrids on the
road use (a planetary gear and two motor-generators; Toyota's hybrids work this way). It teaches what a technician
meets on hybrids: the READY state, an engine that starts and stops on its own, electric driving, regenerative
braking, the high-voltage battery and its safety systems, plug-in charging, and the diagnostic modules involved.
The simulator models the principle generically, not any manufacturer's product.

### 18.1 Choosing it
*Vehicle info → Engine:* **2.0 L hybrid (power split)** or **2.0 L plug-in hybrid** (`--engine 2.0h` /
`--engine 2.0p`), fitted like the other engines (ignition off, a reflash). The powertrain comes with its own
transmission: the gearbox choice is replaced by the eCVT while a hybrid is fitted. The plug-in is the hybrid plus a
larger battery, a charger and the charge-depleting mode: one implementation, two variants. Built on its own branch
(`m11-hybrid`), the regular hybrid first, then the plug-in.

### 18.2 The powertrain
| | Hybrid | Plug-in hybrid |
|---|---|---|
| Engine | 2.0 L petrol, efficiency (Atkinson-cycle) tune: late intake closing, high compression, cooled EGR; ≈ 100 kW, ≈ 180 Nm, no starter motor | same |
| Power split | planetary gear: engine on the carrier, MG1 on the sun, output (and MG2) on the ring | same, plus a one-way clutch that holds the engine still so MG1 can also drive |
| MG1 (generator / starter) | ≈ 40 kW | ≈ 50 kW |
| MG2 (traction motor) | ≈ 70 kW, through a reduction gear | ≈ 120 kW |
| System power | ≈ 145 kW | ≈ 165 kW |
| HV battery | ≈ 1.3 kWh, ≈ 200 V nominal | ≈ 14 kWh, ≈ 350 V nominal |
| HV bus | boost converter to ≈ 650 V for the inverters | same |
| Electric range | a few km at low speed | ≈ 60–70 km, up to ≈ 135 km/h |
| Charging | — | AC on-board charger, 3.3 or 6.6 kW (230 V) |

Shared by both: the 12 V system is fed by a **DC-DC converter** from the HV battery (no alternator); the HV system
has contactors (main positive, main negative, pre-charge), insulation monitoring and a **high-voltage interlock
loop (HVIL)** through its connectors and covers. Selector **P R N D B** (B: more engine braking on long descents);
an **EV mode** button.

### 18.3 Plant
- **Planetary gear (eCVT):** speeds tied by the planetary equation (engine speed = weighted mean of MG1 and ring
  speed); the engine's torque splits about 28 % to the sun (MG1, which turns it into electricity) and 72 % to the
  ring (the wheels). MG1's torque sets the engine speed; MG2 adds or recovers torque at the wheels. No clutch, no
  gear steps: the ratio is whatever MG1 makes it.
- **Motor-generators and inverters:** torque limits by speed (constant torque, then constant power), losses
  (copper, iron, inverter switching) as heat into the inverter coolant loop; resolver (position sensor) per motor.
- **HV battery:** a cell model (open-circuit voltage by state of charge, internal resistance by temperature and
  age, capacity), grouped in modules with their own voltage taps, temperatures from three or four sensors, a
  cooling fan (hybrid) or liquid loop (plug-in). Charge and discharge power limits that fall when cold, hot, full or
  empty. Ageing: capacity loss and resistance growth (a severity for faults).
- **Engine:** the existing petrol model in the 2.0's Atkinson tune (lower pumping loss, lower peak torque); started
  by MG1 spinning it to ≈ 1,000 rpm before fuelling; its exhaust, catalyst, EVAP and sensors as on the petrol car.
- **Brakes:** regenerative braking from MG2 blended with the friction brakes; regeneration limited by the
  battery's charge limit and by speed.
- **Charger (plug-in):** AC input, on-board charger efficiency, charge port with lock and a pilot signal (J1772 /
  IEC 61851 states: not connected, connected, charging); charging power limited by the battery's temperature and
  state of charge (taper near full).
- **12 V:** DC-DC converter instead of the alternator; the 12 V battery only has to wake the system up.

### 18.4 Control (three control modules)
- **Hybrid control module (HCM)**, the master: reads the pedal and speed, computes the wheel torque the driver
  wants and the power to deliver, and decides the operating mode: EV (engine off), engine on (power split),
  regeneration, charge-sustaining or charge-depleting (plug-in). The engine starts when power demand is high, the
  battery is low, the speed exceeds the EV limit, the catalyst or the cabin needs heat, or the ECM asks for it; it
  stops when none of these hold. With the engine on, it runs on its efficiency line (speed and torque for the
  requested power), MG1 holds that speed, MG2 makes up the wheel torque. Requests to the ECM: start/stop, engine
  torque, catalyst warm-up.
- **Engine ECM:** the petrol strategy with torque requests from the HCM instead of the pedal; the engine is
  started by MG1 (no starter, no cranking enrichment of a slow crank); a dedicated warm-up mode (fixed speed,
  retarded spark) on the first start; fuel cut and stop on request. **Inspection mode** (a hidden sequence on real
  cars, here a Diagnostics button): the engine keeps running, for emission tests and for completing readiness.
  Plug-in: **engine maintenance runs** when the engine has not run for weeks or the fuel is old.
- **Battery module (BMS):** state of charge and health, cell and module voltages and temperatures, current,
  power limits to the HCM, cooling, contactor sequence (pre-charge before closing), insulation monitoring, charging
  control (plug-in).
- **READY:** power button with the brake pressed: the BMS closes the contactors after pre-charge, the cluster
  shows READY; the car can move silently with the engine off. Without READY (isolation fault, HVIL open, 12 V too
  weak) nothing moves.

### 18.5 Generic OBD on the hybrid
- The **ECM** answers the petrol's generic OBD; readiness monitors only run while the engine runs, so they need
  longer drives (or inspection mode); in-use counters count engine running time. PID 51 fuel type reports a hybrid.
- The **HCM** and the **BMS** are further modules on the bus, with their own codes, freeze frames and Mode 09
  identity, addressed like the TCM (11-bit 7E2/7EA and 7E3/7EB, 29-bit with their own addresses). They answer the
  hybrid PIDs: **5B hybrid battery pack remaining life**, **9A hybrid/EV system data** (battery voltage, current,
  charging state), and the plug-in's **charging and energy data**. The EU fuel and energy consumption records
  (OBFCM: total fuel, total distance, distance driven with the engine off, grid energy charged) and the
  plug-in-specific Mode 09 data are included.
- **Exact numbers to be checked against SAE J1979-DA and J2012 before implementing:** which hybrid PIDs and Mode 09
  info types apply, their byte layouts, the fuel-type values, and the code numbers in 18.6. Nothing in this
  section is final until checked.
- Confirmed HCM or BMS codes light the MIL through the ECM, as the TCM's do (P0700's hybrid equivalent, to be
  chosen in the check above).

### 18.6 Codes (candidates, to be checked)
| Area | Typical codes |
|---|---|
| HV battery | pack deterioration / replace pack (P0A7F, P0A80), module voltage and imbalance, temperature sensors (P0A9C–P0AA0 range), cooling fan or pump (P0A81, P0A82 range), current sensor |
| HV safety | insulation (isolation) fault (P0AA6), HVIL open (P0A0A, P0A0D range), contactor / pre-charge faults |
| Motors and inverters | MG1 / MG2 position sensors (resolvers), motor temperature, inverter performance and over-temperature, boost converter |
| Engine in a hybrid | engine failed to start (P0A0F), plus all the petrol codes |
| 12 V | DC-DC converter performance |
| Charging (plug-in) | charger input / output, charge port lock, pilot signal |

### 18.7 Faults to inject
A weak or ageing battery module (more resistance, less capacity: the state of charge swings, P0A80), a battery
temperature sensor, a blocked battery cooling fan (hot battery, reduced power), an insulation fault (READY refused
or contactors opened: P0AA6), an open HVIL connector, an MG2 resolver fault, inverter coolant pump failure
(over-temperature, reduced power), a DC-DC converter failure (the 12 V battery runs down), an engine that cannot
start (no fuel or spark: P0A0F after MG1 spins it), and, for the plug-in, a charger fault, a stuck charge-port lock
and a faulty pilot signal. All the petrol engine's faults stay available on the hybrid's engine.

### 18.8 User interface
- **Cluster:** READY lamp, EV indicator, a hybrid power meter (charge / eco / power) in place of the tachometer
  (power at the wheels: driving in % of the system's power, regeneration in % of MG2's; the engine's speed or
  ENGINE OFF in its centre), an HV battery gauge (state of charge, an arrow for charging or assist); messages
  ("PRESS BRAKE TO START", "UNPLUG TO DRIVE", "CHECK HYBRID SYSTEM", "CHARGING xx %").
- **Driver panel:** power button (key on / READY), selector P R N D B, EV mode button.
- **Environment (plug-in):** plug in / unplug, charger power (3.3 / 6.6 kW), "charge to" target.
- **Diagnostics:** module selector ECM / HCM / BMS (like ECM / TCM), inspection mode.
- **Live data / charts:** engine, MG1 and MG2 speed and torque, battery voltage, current, SOC, temperatures, power
  limits, operating mode, regeneration and friction braking, charger state; presets *Power split*, *Battery*,
  *Regeneration*, *Charging*.
- **Sound:** the engine only when it runs; the motors' whine; the pedestrian warning sound below about 20 km/h.

### 18.9 Code structure
- `plant/hybrid/` (planetary eCVT driveline, motor-generators and inverters, HV battery, charger, DC-DC); the
  vehicle model gains the eCVT driveline beside the manual and the automatic.
- `hcm/` and `bms/` like `tcm/`: control logic, their own DTC managers, generic OBD views; the CAN server gets two
  more modules (the M8 multi-module design already allows it).
- The petrol ECM gains a hybrid mode (torque requests and start/stop from the HCM, MG1 starting, inspection mode),
  switched off on the conventional cars so their behaviour does not change.
- Variants `2.0h` and `2.0p` in `calib/engines.py` with the family `"hybrid"`; faults gain the family filter's
  hybrid entries; the fault sweep and the drive-cycle helpers learn the eCVT selector.

### 18.10 Teaching scenarios
READY with the engine off and silent pull-away; when and why the engine starts and stops (power demand, speed,
battery, heat); watching energy flow in regeneration; why the readiness monitors stay incomplete after a week of
short trips and how inspection mode completes them; a weak battery module (state of charge swinging, power
limited, P0A80); an insulation fault (READY refused, P0AA6) and why the HV system shuts down; P0A0F: the engine
turns but does not start; plug-in: charging, electric range in cold weather, and the engine maintenance run.

### 18.11 Phases (on the branch)
1. Hybrid plant and control: eCVT, motors, battery, HCM, ECM start/stop, READY; drives, regenerates, starts and
   stops sensibly.
2. Modules and OBD: HCM and BMS on the bus, hybrid PIDs, codes and monitors (numbers checked first).
3. Plug-in variant: large battery, charging, charge-depleting mode, maintenance runs, the plug-in OBD data.
4. Faults, fault sweep, UI, sound, docs; full tests and sweeps; merge to main through a pull request.

### 18.12 Verification
- Driving: silent EV pull-away and cruise; engine start at the expected power, speed and state of charge; engine
  speed follows the efficiency line; state of charge stays in its window in charge-sustaining driving;
  regeneration recovers energy and the friction brakes take over below a few km/h or with a full battery.
- Plug-in: electric range ≈ 60–70 km on a mixed cycle, charge-depleting then charge-sustaining; charging time
  consistent with charger power and taper.
- Starting: MG1 starts the engine within about 0.5 s without a starter; P0A0F when it cannot start.
- OBD: the three modules answer functional requests; hybrid PIDs decode in python-OBD; codes come from the right
  module and light the MIL through the ECM.
- Fault sweep on both variants: every hybrid fault sets its codes; the petrol and diesel sweeps unchanged.

### 18.13 As built (M11)
**Code:** `calib/hybrid.py` (power split, motors, battery), `plant/hybrid.py` (eCVT driveline with the engine held
at rest by its friction or the one-way clutch, motor-generators with speed-dependent limits and temperatures, a
lithium-ion pack in four modules with resistance by temperature and age, DC-DC converter, charger),
`sensors/hybrid.py`, `hcm/` and `bms/` (control modules with their own codes and OBD views). The petrol plant's
step is split into stages the hybrid overrides; the conventional cars run bit-identically. The ECM gains a hybrid
mode: engine start/stop and torque from the HCM, starting by MG1 in about 0.35 s, catalyst heating in the HCM's
warm-up.

**Control notes:** wheel torque from the pedal (creep, coasting and braking regeneration blended with the friction
brakes); engine on/off by power demand with hysteresis, EV speed limit, state of charge, kickdown and inspection
mode; engine speed on an efficiency line, bounded so MG1 stays inside its speed and power range; engine torque
ramped in after a start and cut back if the engine runs ahead of its target; MG2 within the battery's limits, the
measured pack power trimming the allowance. Plug-in: charge-depleting down to 18 %, then charge-sustaining; MG1
adds drive with the engine held; maintenance runs after 500 km electric-only; AC charging with the car off,
tapering near full, a drive-away interlock while plugged in.

**OBD as checked (Wikipedia's J1979 tables; the standard itself is not public):** PID 5B (1 byte, 100/255·A %)
is implemented on the BMS; PID 51 fuel type 17 = hybrid gasoline. PID 9A (6 bytes) and the plug-in Mode 09
consumption records are left out: no source gave their layouts. Code meanings checked against public code
references and manufacturer bulletins (P0AA6, P0A80, P0A7F, P0A0F, P0A0A, P0A81, P0A9C, P0ABF, P0D27, P0CF4); the
motor, inverter and DC-DC codes (P0A3F, P0A4B, P0A78, P0A93, P0A94) follow common manufacturer usage.

**Measured:** 0-100 km/h 9.4 s (hybrid) / 8.0 s (plug-in) with the battery within its limits; electric
pull-away to about 40 km/h at light throttle; a cold 9-minute drive runs the engine about half the time and
completes few monitors (the plug-in, driving electrically, none: inspection mode completes them); plug-in electric
range about 80 km on a gentle mixed cycle; charging 20 % to full in about 4 h at 3.3 kW.

**Fault sweep** (`tools/fault_sweep.py --engine 2.0h` / `2.0p`): every hybrid fault sets its code (the charger
and pilot faults with the plug-in parked and plugged in). The engine's own faults run in inspection mode, as a
technician would test them; driven normally the engine runs too little (the plug-in: not at all) for most of its
monitors to finish. A dead fuel pump or a stuck MAF then shows as P0A0F (the engine turns but will not run) with
electric limp.
