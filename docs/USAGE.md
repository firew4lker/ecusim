# ECU Simulator — User Guide

The ECU Simulator behaves like the engine control unit of a petrol car: a 1.6 litre (or 2.0 litre), 4-cylinder,
16-valve engine with port fuel injection and a 6-speed manual (or automatic) gearbox, from around 2015. You drive the car on
screen, and any **generic OBD-II scan tool** plugged into a real CAN bus reads it exactly as it would read a car:
live data, trouble codes, freeze frames, readiness monitors, Mode 06 test results and the VIN.

You can also break the car on purpose. About 50 faults (vacuum leaks, misfires, worn catalysts, broken sensors,
EVAP leaks and more) act on the simulated engine and its wiring only. The simulated ECU has to *find* them itself,
using the same strategies a real one uses. That makes it a safe, repeatable training car for a classroom.

![Main window](images/overview.png)

---

## Contents

1. [Quick start](#1-quick-start)
2. [The window at a glance](#2-the-window-at-a-glance)
3. [Driving the car](#3-driving-the-car)
4. [The tabs](#4-the-tabs)
5. [Connecting a scan tool](#5-connecting-a-scan-tool)
6. [Teaching scenarios](#6-teaching-scenarios)
   - [A. Cold start and warm-up: open and closed loop](#a-cold-start-and-warm-up-open-and-closed-loop)
   - [B. Reading fuel trims: the vacuum leak](#b-reading-fuel-trims-the-vacuum-leak)
   - [C. Fuel-trim fingerprints: which fault is it?](#c-fuel-trim-fingerprints-which-fault-is-it)
   - [D. Misfire diagnosis with Mode 06 and freeze frame](#d-misfire-diagnosis-with-mode-06-and-freeze-frame)
   - [E. Catalyst efficiency and the two oxygen sensors](#e-catalyst-efficiency-and-the-two-oxygen-sensors)
   - [F. Broken sensors, failsafes and limp home](#f-broken-sensors-failsafes-and-limp-home)
   - [G. Readiness monitors and the emissions inspection](#g-readiness-monitors-and-the-emissions-inspection)
   - [H. The mystery car (assessment)](#h-the-mystery-car-assessment)
   - [I. Listening to the engine](#i-listening-to-the-engine)
   - [J. The automatic gearbox: converter, lock-up and a slipping clutch](#j-the-automatic-gearbox-converter-lock-up-and-a-slipping-clutch)
   - [K. Diesel: cold start and glow plugs](#k-diesel-cold-start-and-glow-plugs)
   - [L. Diesel: turbo, boost and EGR](#l-diesel-turbo-boost-and-egr)
   - [M. Diesel: the particulate filter and its regeneration](#m-diesel-the-particulate-filter-and-its-regeneration)
   - [N. Hybrid: READY, the engine that starts by itself, and regeneration](#n-hybrid-ready-the-engine-that-starts-by-itself-and-regeneration)
   - [O. Hybrid: high-voltage faults and the battery](#o-hybrid-high-voltage-faults-and-the-battery)
   - [P. Plug-in hybrid: charging, electric range and readiness](#p-plug-in-hybrid-charging-electric-range-and-readiness)
7. [Tips for the classroom](#7-tips-for-the-classroom)
8. [Troubleshooting](#8-troubleshooting)
9. [Reference](#9-reference)

---

## 1. Quick start

**On Linux** the simulator is a single file, `ecusim`. Nothing needs installing.

```bash
./ecusim                                              # just the simulator, no CAN hardware
./ecusim --interface socketcan --channel can0         # on a real CAN bus (see section 5)
```

To drive it for the first time:

1. Click **ON** in the *Ignition* box. The dashboard lamps light for a bulb check and the fuel pump primes.
2. Press and **hold START** (or hold the **K** key) until the engine runs, about one second, then let go.
3. Watch the rev counter flare and settle to idle.

What the car has learned and stored (fuel trims, trouble codes, readiness, odometer and trip) is kept when you close the
program, the way a real car's ECU keeps it with the battery connected. It is stored in `~/.local/share/ecusim`
(Windows: `%APPDATA%\ecusim`). Start with `--no-state` for a clean car that forgets everything on exit.

| Command line option | What it does |
|---|---|
| `--interface`, `--channel` | CAN adapter to use (section 5). Without hardware the default needs no setup. |
| `--bitrate 500000` | CAN bitrate (500 kbit/s is standard for OBD-II). |
| `--29bit` | Use 29-bit CAN identifiers instead of 11-bit. |
| `--ambient 5` | Outside temperature in °C. |
| `--no-can` | Start without connecting to CAN. |
| `--no-state` | Do not load or save the ECU memory. |
| `--time-scale 5` | Run the simulation 5× faster than real time. |
| `./ecusim headless …` | Run the ECU without a window (on a CAN bus, with a text console). |
| `./ecusim tester …` | A simple built-in scan tool, for checking a bench set-up. |

---

## 2. The window at a glance

| Area | What it is |
|---|---|
| **Instrument cluster** (top) | Rev counter, speedometer, coolant and fuel gauges, gear, odometer and trip, outside temperature, and warning lamps. Click the centre display to reset the trip. |
| **Driver controls** (left) | Ignition key, clutch, brake and gas pedals, hand throttle, gear lever and switches. |
| **Tabs** (right) | Live data, Charts, Faults, Diagnostics, Monitors, CAN, Environment and Vehicle info. |
| **Status bar** (bottom) | ECU state (off, key on, cranking, running), fuel system status, simulated time, CAN connection. |

![Instrument cluster](images/cluster.png)

| Lamp | Meaning |
|---|---|
| **CHECK** (amber) | Malfunction indicator lamp (MIL). Steady: an emission fault is confirmed. **Flashing**: a misfire bad enough to damage the catalyst. All lamps light briefly at key-on (bulb check). |
| **EPC** (amber) | Throttle or pedal fault. The engine is in *limp home* or reduced-power mode. |
| **BATT** (red) | The alternator is not charging (normal with the key on and the engine stopped). |
| **OIL** (red) | No oil pressure (normal with the key on and the engine stopped). |
| **TEMP** (red) | Coolant above 115 °C. |
| **BRAKE** (red) | Handbrake on. |
| **FAN** (blue) | Radiator fan running. |
| **LIGHTS** (green) | Headlights on. |

The coolant gauge behaves like a real one: the needle stays in the middle across the whole normal range
(about 75–105 °C). Use **Live data** when you need the exact temperature.

---

## 3. Driving the car

![Driver controls](images/driver_panel.png)

| Control | Mouse | Keyboard |
|---|---|---|
| Ignition | OFF, ACC, ON buttons; **START** is held down while cranking | hold **K** to crank |
| Gas | drag the green pedal down | hold **W** or **↑** |
| Brake | drag the red pedal | hold **S** or **↓** |
| Clutch | drag the blue pedal | hold **Space** (it goes in quickly and comes out slowly, so you can pull away) |
| **Hand throttle** | slider under the pedals: holds the gas at a set level | **[** and **]** move it in 5 % steps, **G** releases it |
| Gears | click a position on the gear lever | **1**–**6**, **R**, **N** |
| Handbrake, lights, A/C | tick boxes | **H**, **L** |
| **Engine sound** | *Engine sound* tick box, volume slider and sound type under *Switches* | **M** |

Right-click a pedal to make it stay where you leave it. The pedal also adds gas on top of the hand throttle;
when you release it, the gas returns to the hand-throttle level.

**Starting.** The starter only turns with the gearbox in neutral or the clutch pressed, as on most manual cars.
"PRESS CLUTCH TO START" appears in the cluster otherwise.

**Pulling away.** Press the clutch (hold Space), select 1st (press 1), add a little gas, then let the clutch
out (release Space). The clutch has a bite point, as in a real car, and you can stall: let it out too quickly
with no gas, or hold the brake, and the engine stops. Gear changes need the clutch pressed; otherwise the lever
is refused and the cluster says "PRESS CLUTCH TO SHIFT".

**Holding a steady speed.** Put the car in 4th, 5th or 6th and use the **hand throttle** instead of holding a key.
Several tests (catalyst, EVAP) need a steady cruise, and the hand throttle makes that easy. As a guide, about
60 % holds 100 km/h in 5th, about 63 % in 6th, and about 40 % holds 60 km/h in 4th on a flat road.
6th is a tall economy gear: at 100 km/h the engine turns 2,250 rpm instead of 2,700 in 5th, so it works harder
(higher MAP and load) for the same speed. Compare the two in live data.

**Engine sound.** Tick **Engine sound** (or press **M**) to hear the engine: the starter, the fuel pump at key-on,
every cylinder firing, the cooling fan. Faults are heard too: a misfire is a missing beat, knock a metallic
rattle, a vacuum leak a hiss, an exhaust leak a tick (scenario [I](#i-listening-to-the-engine)). Choose the
sound type: **Stock (silencer)**, an ordinary car, or **Sport (straight pipe)**, loud and bright. On the stock
car knock and an exhaust leak stand out more, as they do in real life: they do not pass through the silencer.
The sound stops while the simulation is paused. It needs an audio output; on Arch Linux also the `qt6-multimedia`
package. The choice and volume are remembered.

**Engine.** The car comes with the **1.6 L** (120 hp, 158 Nm) or the **2.0 L** (145 hp, 196 Nm) of the same
engine family: *Vehicle info → Engine*, ignition **off**; the choice is remembered (command line: `--engine 2.0`).
The 2.0 pulls harder everywhere, revs to 6,500 rpm instead of 6,700, and has its own clutch and torque converter.
Fitting the other engine also loads **its own ECU calibration**, like a dealer reflash: the calibration ID, the
CVN and the engine code in the VIN change, PID 63 reports the new reference torque, and the engine's trouble codes,
learned fuel trims and readiness start again from scratch. Drive a cycle to complete the monitors. The TCM keeps
its codes.

**The hybrids.** Two more choices under *Vehicle info → Engine*: a **2.0 L hybrid** and a **2.0 L plug-in hybrid**,
both with a **power-split eCVT**: a planetary gear and two motor-generators instead of a gearbox (the design most
hybrids on the road use). The 2.0 engine runs in an efficiency (Atkinson-cycle) tune and has no starter: MG1 spins
it up. To drive: press the brake and turn the key to START (or press **K**): the cluster shows **READY**, usually
with the engine stopped. Select **D** (with the brake) and drive; the car pulls away electrically and the engine
starts and stops by itself depending on the power you ask for, the speed and the battery. Lifting off and braking
recover energy into the battery (regeneration); **B** recovers more when you lift off. On the hybrids the
cluster has a **power meter** in place of the rev counter: the needle drops into **CHARGE** while you regenerate, sits
in **ECO** for gentle driving and moves into **POWER** under hard acceleration; its centre shows the engine's speed or
ENGINE OFF. Beside the fuel gauge, the **HV battery gauge** shows the state of charge and an arrow for the energy
flow: blue *CHARGING* into the battery (braking, lifting off, the engine charging, the charger), amber *ASSIST* out
of it to the motors. **EV mode** keeps it
electric while the battery and the speed allow. The plug-in has a 14 kWh battery (about 60-80 km electric, up to
135 km/h) and charges from the mains: *Environment → Charging*, **Plugged in** with the car switched off (3.3 or
6.6 kW); it will not drive while plugged in. A scan tool finds three modules: the engine ECM, the **hybrid
control module (HCM)** and the **battery module (BMS)**, each with its own codes (scenarios
[N](#n-hybrid-ready-the-engine-that-starts-by-itself-and-regeneration) to
[P](#p-plug-in-hybrid-charging-electric-range-and-readiness)).

**The diesel.** A further choice under *Vehicle info → Engine*: a **1.6 L common-rail turbo diesel** (115 hp,
270 Nm from 1,750 rpm) of around 2014, Euro 5: variable-geometry turbo, EGR, glow plugs, oxidation catalyst and
particulate filter (DPF). It drives like a diesel: idle 800 rpm, a governor from 4,500 rpm, strong low-speed pull
once the turbo spools. Before starting a cold diesel, switch the ignition on and **wait for the glow-plug lamp
to go out** (the cluster says "PREHEATING - WAIT"); in frost the engine will not start without working glow
plugs. The cluster also has a **DPF lamp**: the filter is full and needs a drive at speed (the cluster says
"DPF FULL - DRIVE AT SPEED"); "DPF CLEANING" means a regeneration is running. A scan tool sees a
compression-ignition engine: rail pressure, boost and VGT, EGR, exhaust temperatures, DPF pressure and
regeneration status, and the diesel readiness monitors (scenarios [K](#k-diesel-cold-start-and-glow-plugs) to
[M](#m-diesel-the-particulate-filter-and-its-regeneration)).

**Automatic gearbox.** Instead of the manual, the car can have a **6-speed automatic** with a torque converter:
*Vehicle info → Gearbox*, with the ignition **off**. The choice is remembered. The clutch pedal and the gear
lever are then replaced by a selector:

| Control | Mouse | Keyboard |
|---|---|---|
| Selector P R N D | the buttons under *Automatic gearbox* | **P**, **R**, **N**, **D** |
| Manual mode (M) | **M**, then **−** / **+** | **+** / **−** (from D this switches to M), **1**–**6** in M |

As in a real car: the engine only starts in **P** or **N**; leaving **P** needs the **brake** pressed (the cluster
says "PRESS BRAKE TO SHIFT"); in **D** the car **creeps** at walking pace when you release the brake; flooring
the pedal gives a **kickdown** (one to three gears down); at a steady cruise the **lock-up clutch** closes and
the engine speed drops to match the gearbox exactly. The cluster shows the selector and gear: P, R, N, D3, M2.
The automatic has its own control module, the **TCM**, which a scan tool sees as a second module (section 5).

**Speeding up time.** A real warm-up takes 12–15 minutes at idle. **Environment → Time acceleration** runs the
simulation up to 20× faster. A scan tool connected over CAN still sees correct, real-time responses.

---

## 4. The tabs

**Live data.** On the left are all 42 standard OBD-II values (Mode 01 PIDs) exactly as a scan tool decodes them,
with the raw bytes. On the right are ECU internals that generic OBD-II cannot show: injector pulse width, spark
advance, idle target, catalyst-heating state, cam timing and more.
Tick **Show plant truth (what the ECU can't see)** to add the *real* engine values in orange: true air flow,
true lambda, true coolant temperature and so on. Comparing what a sensor says with what is really happening is a
powerful way to teach.

**Charts.** Four live strip charts covering the last two minutes. Pick what each one shows: Engine speed, Vehicle
speed, Pedals, Temperatures, Catalyst, MAP / MAF, Lambda, Fuel trims, Spark, Injector PW, Downstream O2, Load
and Battery. **Pause** freezes the charts for discussion.

**Faults.** Every fault the car can have, grouped by system. Select one to see what it should cause, tick
**Fault active**, and set its strength, cylinder or (for sensors) the failure mode: open circuit, short to
ground, short to 5 V, offset, gain error, stuck, slow or noisy. **Intermittent** makes a fault come and go.
The **Scenario** list at the top sets up a whole lesson in one click. **Save current as preset…** keeps your own
scenarios. **Clear all faults** repairs the car.

![Faults tab](images/faults_tab.png)

**Diagnostics.** What the ECU has stored (with the automatic, choose the module: *ECM* or *TCM*). It shows the MIL state; the trouble codes as *pending* (Mode 07),
*confirmed* (Mode 03) and *permanent* (Mode 0A); the freeze frame (Mode 02); and the Mode 06 test results. The
counters are the ones the OBD standard defines: warm-ups, distance and time since codes were cleared, distance
with the MIL on, trips and ignition cycles. Its buttons:
- **Clear codes (same as Mode 04)**: what a scan tool's "clear codes" does.
- **Battery disconnect…**: the ECU forgets everything except permanent codes.
- **Key off and soak**: switches off and lets the engine cool for a chosen number of hours, instantly.

**Monitors.** The readiness monitors as an inspection station sees them, one row per monitor. Each shows whether
it is complete since codes were cleared (PID 01) and this drive cycle (PID 41). The last column explains
**what the monitor is still waiting for**, for example "needs a steady 40–110 km/h cruise". Each monitor can
follow the real logic (*auto*) or be forced *complete* or *incomplete*.

**CAN.** Choose and connect the CAN adapter, and watch the bus trace. Every frame is decoded, so students can
follow a request and its multi-frame answer. Requests that came through the emulated ELM327 are marked *ELM*.

**ELM327.** Makes the simulator look like an ELM327 adapter to phone apps and PC programs, over Wi-Fi, a serial
port or Bluetooth. See [section 5](#with-an-elm327-app-no-hardware-at-all).

**Environment.** Outside temperature, air pressure (altitude), road grade, fuel level and time acceleration.
**Cold soak (overnight at ambient)** and **Hot soak (stopped a few minutes ago)** reset the engine temperatures.
Both keep the odometer, the fuel and the learned trims.
**Reset trip** sets the trip to 0 (so does clicking the centre display of the cluster). **Reset odometer…** sets
the odometer and the trip to 0 after asking. Neither touches the ECU's own OBD counters (distance since codes
cleared, distance with the MIL on): those reset with *Diagnostics → Clear codes*, as in a real car.

![Environment tab](images/environment_tab.png)

**Vehicle info.** The VIN, calibration ID, CVN and ECU name reported to scan tools. **Fix check digit** corrects
an invented VIN. *OBD standard* switches between EU (EOBD) and US (OBD-II) behaviour. In US mode, for example,
the EVAP test also looks for very small leaks (P0456). **Engine** fits the 1.6 L or the 2.0 L with its own ECU
calibration, and **Gearbox** fits the 6-speed manual or the 6-speed automatic (both with the ignition off).

With the **diesel** fitted, the tabs show the diesel's own parts: *Live data* lists the injected quantity, rail
pressure and both rail valves, boost and VGT, EGR and its MAF setpoint, glow plugs, the three exhaust
temperatures, DPF pressure and soot, and the cylinder-balance corrections; *Charts* has diesel presets (*Boost*,
*Rail pressure*, *EGR / MAF*, *Injection*, *DPF / regeneration*, *Exhaust temps*, *Glow plugs / cold start*,
*Cylinder balance*); *Faults* lists the diesel's faults (turbo, glow plugs, EGR, rail, DPF) and hides the
petrol-only ones; *Diagnostics* has **Start DPF regeneration (service)**, the scan-tool service function (engine
running and warm, in neutral: the idle rises to 2,000 rpm while the soot burns); *Environment* has a **DPF soot
load** preset, so a full filter and its regeneration can be shown without hours of driving.

With the automatic, *Live data* also lists what the TCM sees (turbine and output speed, converter slip, lock-up
command, fluid temperature, line pressure, torque-reduction request); *Charts* offers *Transmission speeds*,
*Converter*, *Gear (automatic)* and *Transmission fluid*; the *Faults* tab's **Transmission** group (slipping
clutch, converter clutch stuck, shift solenoid, low fluid, gearbox sensors) becomes available; and *Environment →
Trailer* adds a towing load (a long climb with a trailer heats the gearbox oil).

---

## 5. Connecting a scan tool

### Without any hardware

The built-in tester needs nothing extra. Start the simulator normally and, in a second terminal:

```bash
./ecusim tester                                   # reads VIN, codes, readiness and live values
./ecusim tester --live 0C,05,0B,10,0E,06          # live RPM, coolant, MAP, MAF, timing, STFT
```

### With an ELM327 app (no hardware at all)

ecusim can pretend to be an **ELM327 adapter**, the cheap USB, Bluetooth and Wi-Fi adapters that most
diagnostic apps and PC programs use. The app then talks to the simulated car directly: no CAN adapter, no OBD
socket, no cables. This is the easiest way to give every student a scan tool, on their own phone or laptop.

Open the **ELM327** tab and switch on the connections you need. Each one is a separate adapter, all are off
until you switch them on, and the choice is remembered for next time.

![ELM327 tab](images/elm327_tab.png)

| Connection | Use it for | In the app |
|---|---|---|
| **Wi-Fi / TCP** | Phone apps (Torque, Car Scanner, OBD Auto Doctor, …) and python-OBD | Choose a **Wi-Fi** adapter and enter the IP and port the tab shows (default port 35000). Tick *Allow phones and other computers to connect* first; the phone must be on the same network. If the computer is on several networks, all its addresses are listed, the Wi-Fi one first. |
| **Virtual serial port** (Linux, macOS) | PC programs that open a serial port; Windows programs under Wine | Linux: choose **/dev/ttyELM327** after the one-time setup below. Under Wine, link it to a COM port: `ln -s /dev/ttyELM327 ~/.wine/dosdevices/com5`. macOS: use the path shown on the tab. |
| **Existing serial port** | **Windows** programs (ScanMaster-ELM, OBD Auto Doctor, …), or a second PC on a null-modem cable | Install [com0com](https://com0com.sourceforge.net/): it creates a linked pair such as COM10 ↔ COM11. Choose COM11 here and COM10 in the program. |
| **Bluetooth** (Linux) | Android apps that pair with "OBDII" Bluetooth adapters | Pair the phone with this computer in the system Bluetooth settings, then choose this computer in the app. Many apps only list devices named *OBDII*; tick *Rename this computer's Bluetooth* for those. On Windows, add an *incoming* COM port in the Bluetooth settings and use it as an existing serial port. |

iPhones and iPads can only use **Wi-Fi**: iOS apps do not use classic Bluetooth adapters.

**One-time setup for the virtual serial port (Linux).** Linux programs look for serial ports in `/dev`, and only
the administrator can add names there. Click **One-time setup…** next to *Name in /dev* and run the two commands
it shows in a terminal (they ask for your password; ecusim never runs them itself). They add a small system rule
that creates `/dev/ttyELM327` at every boot, pointing at the port ecusim opens, so you never have to do it again.
The tab then says *“/dev/ttyELM327 is set up”*. Some programs only list ports with names like `ttyUSB…`; give it
such a name (e.g. `ttyUSB-ELM327`, not an existing one) before the setup. A few programs (most Qt-based ones)
list only ports the kernel itself created and will not show any virtual port: type the path into them if they
allow it, or use two USB-serial adapters wired to each other with *Existing serial port*.

The same switches exist on the command line, for one session only:

```bash
./ecusim --elm-tcp 0.0.0.0:35000          # phones on the network can connect
./ecusim --elm-pty --elm-serial COM11      # virtual serial port and a com0com port
./ecusim headless --no-can --elm-tcp --start   # no window, no CAN, just the adapter
```

The right half of the tab shows what the app sends and what the adapter answers, and the **CAN** tab shows the
CAN frames a real adapter would have sent (marked *ELM*). So students can still follow the whole exchange.

The adapter answers like an ELM327 v1.5 (the version clones report). The car follows the CAN tab's settings
(11- or 29-bit, 500 or 250 kbit/s), so an app's protocol search finds what a real car of that type would have.
*Reports itself as* changes the version string for apps that insist on v2.1. Apps that need an OBDLink/STN
adapter or a brand's own protocols (FORScan, for example) will not work.

### The automatic gearbox: two modules on the bus

With the automatic fitted, the car has a second diagnostic module, the **TCM**, at its own CAN address
(request 0x7E1, answer 0x7E9; 29-bit 0x18DA18F1 / 0x18DAF118). A generic request then gets **two answers**, one
from the engine ECU (0x7E8) and one from the TCM (0x7E9), as on a real car: scan tools list two modules, each with
its own codes, freeze frame and Mode 09 name ("TCM-TransmissionCtl"). The TCM reports the gear and its ratio
(PID A4). The ELM327 emulation passes both answers on; `ATSH7E1` talks to the TCM alone.

### With a real scan tool

You need a USB–CAN adapter for the PC and a female OBD-II socket to plug the scan tool into.

![Bench wiring](images/bench_wiring.svg)

**Important:** most scan tools take their power from **pin 16 (+12 V)** of the socket. Without a 12 V supply
on pin 16 and ground on pins 4/5, the tool stays dark and "cannot find the vehicle".

| Adapter | How to start the simulator |
|---|---|
| CANable / candleLight, PCAN or Kvaser on **Linux** | `./ecusim --interface socketcan --channel can0` (first: `sudo ip link set can0 up type can bitrate 500000`) |
| CANable with **slcan** firmware, or another serial adapter | `./ecusim --interface slcan --channel /dev/ttyACM0` (Windows: `COM3`) |
| Serial adapter behind a USB–serial chip (ttyUSB) | add `--tty-baudrate 115200` (or whatever the adapter documentation says) |
| CANable / candleLight on **Windows or macOS** | `--interface gs_usb --channel 0` |
| PEAK PCAN on Windows | `--interface pcan --channel PCAN_USBBUS1` |

The same choices are on the **CAN** tab. Once connected, the trace shows every request and answer:

![CAN tab](images/can_tab.png)

The scan tool must be set to (or will auto-detect) **ISO 15765-4 CAN, 11-bit, 500 kbit/s**. The ECU only answers
while the ignition is **ON** or the engine is running, as a real car does.

---

## 6. Teaching scenarios

Each scenario lists the set-up, the steps, what students should see and questions to ask. The answers are for
the teacher. The numbers quoted come from runs of the simulator itself.

Before each scenario: **Faults → Clear all faults**, and if old codes would confuse things,
**Diagnostics → Clear codes**.

---

### A. Cold start and warm-up: open and closed loop

**Goal:** understand why a cold engine runs rich, what "closed loop" means, and how the idle speed and the
oxygen sensor behave while the engine warms up.
**Time:** 15 minutes (5 at 4× time acceleration).

**Set-up:** Environment → Ambient temperature **10 °C**, then **Cold soak (overnight at ambient)**.
Charts: *Engine speed*, *Temperatures*, *Lambda*, *Fuel trims*.

**Steps:**
1. Key **ON**. Ask students to read coolant and intake air temperature on the scan tool. Both read 10 °C, since
   the engine has stood overnight.
2. Start the engine. Watch the first minute closely, then let it idle.
3. On the scan tool, follow **fuel system status** (PID 03), **commanded lambda** (PID 44) and **STFT**
   (PID 06).

![Cold start, 10 minutes](images/cold_start_charts.png)

**What students should see:**
- A start flare to about 1,500 rpm, then a fast idle of about 1,150 rpm that falls slowly to 750 rpm as the
  coolant warms.
- Fuel system status **"open loop, insufficient temperature"**, with commanded lambda starting around 0.80 and
  rising towards 0.9: deliberately rich. STFT stays at 0 %, because the ECU is not using the oxygen sensor yet.
- After about 25–30 seconds the status changes to **"closed loop"**: the lambda reading starts to wobble around
  1.00 and STFT starts moving.
- In the first 30 seconds the spark timing (PID 0E) is around **0°**, very late. This is *catalyst heating*: the
  ECU sends heat into the exhaust to light off the catalytic converter quickly.

**Questions:**
1. Why does a cold engine need a richer mixture?
2. Why can't the ECU use closed loop straight after start-up?
3. Why is the ignition timing so late in the first half minute, and why doesn't the engine stall?
4. Why does the idle speed come down as the engine warms up?

<details><summary>Answers</summary>

1. Petrol evaporates poorly on cold metal. Part of the fuel stays on the port walls as a liquid film, so extra fuel is needed for the cylinder to receive enough vapour.
2. The oxygen sensor only works hot (above about 700 °C for the wideband sensor). Its heater needs around 15 seconds; until then the ECU uses its open-loop tables.
3. Late spark wastes energy into the exhaust, which heats the catalyst to its light-off temperature (about 280 °C) within about 30 seconds. The ECU opens the throttle a little more to keep the idle speed. Look at *Throttle opening* in Live data.
4. A cold engine has more friction (thick oil) and needs more air to keep running smoothly. The target idle is a table against coolant temperature.
</details>

---

### B. Reading fuel trims: the vacuum leak

**Goal:** understand short-term (STFT) and long-term (LTFT) fuel trim, and use them to recognise a vacuum leak.
**Time:** 15 minutes.

**Set-up:** Scenario **"Vacuum leak at idle"**, then **Apply preset** (warm engine, a 2.6 mm hole in the intake
after the air-flow meter). Charts: *Fuel trims*, *MAP / MAF*, *Lambda*, *Engine speed*.
A good variation is to start the engine healthy, show normal trims, and *then* tick the fault on in the Faults
tab, so students see the moment it happens.

**Steps:**
1. Start the engine and let it idle. On the scan tool, show STFT, LTFT, MAF, MAP and RPM.
2. Switch the vacuum leak on (if it isn't already) and watch the next three minutes.
3. Then raise the engine speed in neutral with the **hand throttle**: about 15 % (about 1,500 rpm), then about
   35 % (about 3,300 rpm). Note the trims at each speed. Return to idle.

![Vacuum leak: trims](images/vacuum_leak_charts.png)

**What students should see:**
- The moment the leak opens, lambda jumps lean and **STFT shoots to its +25 % limit** within a couple of seconds.
- Over the next two minutes **LTFT climbs** (it learns slowly) while STFT relaxes. The ECU is moving the
  correction from "short-term" to "learned".
- **MAF reads less than normal**: 1.5–1.6 g/s instead of about 2.3 g/s at idle. The leaking air bypasses the
  air-flow meter, and the idle control closes the throttle to hold the speed.
- **MAP is unchanged** (about 34 kPa). The engine still gets the same air, just partly through the wrong path.
- After about three minutes the scan tool shows a **pending P0171** (system too lean, bank 1).
- With the hand throttle, the leak "disappears" as the engine draws more air:

| Engine speed (neutral) | STFT + LTFT (total correction) |
|---|---|
| Idle, 750 rpm | **+45 %** |
| Hand throttle 15 %, about 1,500 rpm | +20 % |
| Hand throttle 35 %, about 3,300 rpm | +6 % |

![Vacuum leak: live data](images/vacuum_leak_live.png)

**Questions:**
1. What is the difference between STFT and LTFT, and why does a car need both?
2. A positive trim means the ECU is *adding* or *removing* fuel?
3. Why does the MAF reading *drop* when there is a vacuum leak?
4. Why is the leak so much smaller in percentage terms at 3,500 rpm?
5. What simple test would you do on a real car to confirm a vacuum leak?

<details><summary>Answers</summary>

1. STFT is the fast correction from the oxygen sensor. It reacts within a fraction of a second and is limited to ±25 %. LTFT learns the average of STFT over minutes and is kept in memory, so the next time the engine starts (even before the sensor is warm) the correction is already in place.
2. Adding. Positive = the ECU saw a lean mixture and is adding fuel.
3. Part of the air enters after the MAF. To hold idle speed, the ECU closes the throttle a little, so less air goes through the MAF. Total air into the engine is the same.
4. The leak lets in a roughly fixed amount of air (it depends on the manifold vacuum, not on engine speed). At idle the engine only uses about 2.5 g/s, so the leak is a large share; at 3,500 rpm the engine draws about 11 g/s.
5. Raise the revs and watch the trims come down (exactly what we did). Then, on a real car, spray a little propane or carburettor cleaner around the intake joints at idle: the trims drop sharply when the spray reaches the leak. Or use a smoke tester.
</details>

---

### C. Fuel-trim fingerprints: which fault is it?

**Goal:** use *where* the trims are wrong (idle or load, lean or rich) to tell faults apart.
**Time:** 30–45 minutes (groups).

**Set-up:** for each fault, start warm (Environment → **Hot soak**), switch on one fault from the Faults tab,
idle for 4 minutes, then drive at a steady 80 km/h in 4th for 4 minutes (hand throttle). Record STFT and LTFT at
idle and at 80 km/h.

Results from the simulator with the default fault strengths:

| Fault (Faults tab) | LTFT at idle | LTFT at 80 km/h | Code |
|---|---|---|---|
| *(healthy car)* | −1 % | +1 % | — |
| Air → **Vacuum leak** | **+25 %** (at the limit) | +7 % | P0171 |
| Fuel → **Low fuel pressure (weak pump)** | +25 % | **+25 %** | P0171 |
| Air → **Dirty MAF sensor** | +24 % | +25 %, and STFT another +10 % | P0171, P0101 |
| Fuel → **Leaking injector** | **−25 %** (rich) | −1 % | P0172 |
| Exhaust → **Exhaust leak before B1S1** | +11 % | +12 % | none at first; P2195 later |

**Questions:**
1. Two faults both give P0171. How do the trims tell a vacuum leak from a weak fuel pump?
2. Why does a leaking injector make the engine rich mainly at idle?
3. The dirty MAF gets *worse* at higher load. Why?
4. With an exhaust leak before the oxygen sensor, the trims say "lean". Is the engine really lean?
   *(Tick "Show plant truth" in Live data and compare **Wideband lambda (sensor)** with **Exhaust lambda (true)**.)*

<details><summary>Answers</summary>

1. A vacuum leak adds a fixed amount of air, so it matters most at idle and fades at load. A weak pump lowers fuel pressure, so every injection delivers less fuel: lean everywhere, often worst at high load.
2. The leak adds a roughly constant amount of fuel per second. At idle the engine uses very little fuel, so the leak is a large share; at 80 km/h it is small.
3. A contaminated hot-film element under-reads more at high air flow, so the ECU under-estimates the air (and the fuel needed) more and more as load increases.
4. No. Outside air is drawn into the exhaust at the leak (between pulses) and dilutes the gas the sensor sees, so it reads lean. The ECU adds fuel and the engine actually runs **rich**. The downstream oxygen sensor (after the catalyst) shows it: it stays high (rich). This is why the ECU eventually sets P2195 (upstream sensor stuck lean). Trims are only as good as the sensor feeding them.
</details>

---

### D. Misfire diagnosis with Mode 06 and freeze frame

**Goal:** understand how an ECU detects misfires, the two-trip logic for trouble codes, the freeze frame and the
per-cylinder misfire counters in Mode 06.
**Time:** 20 minutes.

**Set-up:** Scenario **"Misfire cylinder 3 under load"** (a worn spark plug in cylinder 3, which only misfires
when the engine works hard), then **Apply preset**.

**Steps:**
1. Start the engine. At idle everything looks normal; the plug only fails under load.
2. **Trip 1:** drive with plenty of gas: 2nd and 3rd gear, 60–80 % pedal, then 70 km/h for a minute or two.
   Check the scan tool: **pending P0303**, MIL still **off**.
3. Switch the key **OFF**, then **ON**, and start again. This begins a new trip.
4. **Trip 2:** drive the same way. Now P0303 is **confirmed**, the **MIL is on** and the code is also
   **permanent**.
5. Read the **freeze frame** (Mode 02) and **Mode 06** on the scan tool, or on the Diagnostics tab.

![Misfire: diagnostics](images/misfire_diagnostics.png)

**What students should see:**
- Mode 06, MID **A4** (cylinder 3): misfire count this drive cycle (TID 0C) about 300; all other cylinders 0.
- The freeze frame captured the conditions of the misfire: high engine load (about 90 %), MAP near
  atmospheric, fuel system in open loop for power enrichment. That is the clue that the fault is load-related.
- Variation: Faults → Ignition → **Ignition coil failed**, cylinder 3. The MIL **flashes** at once (a misfire bad
  enough to damage the catalyst) and the ECU switches off cylinder 3's injector to protect the catalyst.

**Questions:**
1. How can the ECU know that a cylinder misfired, without any sensor inside the cylinder?
2. Why didn't the MIL light on the first trip?
3. What does the freeze frame tell you that the trouble code alone does not?
4. Why does the ECU cut the injector of a cylinder whose coil has failed?
5. After you replace the plug, how many trips until the MIL goes off by itself? And what about the
   *permanent* code?

<details><summary>Answers</summary>

1. From the crankshaft speed sensor. Each firing cylinder accelerates the crankshaft slightly; a cylinder that does not fire leaves a small slowdown in its part of the revolution. The ECU counts these per cylinder, over windows of 200 and 1,000 revolutions.
2. Two-trip logic: the first failure only stores a *pending* code. If the same fault appears on the next trip, it is confirmed and the MIL lights. This avoids lighting the lamp for a one-off event.
3. The operating conditions at the moment of the fault: load, speed, temperature, fuel trims. Here: high load, so the problem appears only when the cylinder pressure is high, which points to the ignition (plug, coil, lead).
4. Unburned fuel from that cylinder would burn inside the catalytic converter and overheat it.
5. The MIL goes off after **three** consecutive good trips; the confirmed code stays in memory as history for 40 warm-up cycles. The **permanent** code is erased when the monitor has run and passed; scan-tool "clear codes" (Mode 04) does *not* erase it.
</details>

---

### E. Catalyst efficiency and the two oxygen sensors

**Goal:** understand oxygen storage in the catalyst and how the ECU uses the second oxygen sensor to judge it.
**Time:** 20 minutes.

**Set-up:** first a healthy car (Hot soak, no faults). Charts: *Lambda*, *Downstream O2*, *Vehicle speed*,
*Fuel trims*. Drive to a steady **70 km/h** in 4th and hold it with the hand throttle for a minute. Then
**Pause** the charts. Repeat with the scenario **"Tired catalyst"**.

**Healthy catalyst:**
![Healthy catalyst](images/catalyst_healthy.png)

**Worn catalyst:**
![Worn catalyst](images/catalyst_worn.png)

**What students should see:**
- Upstream (wideband lambda): in both cases a steady wobble of about ±2 % around lambda 1.00, about once a
  second. The ECU does this on purpose.
- Downstream (narrowband, volts): with the healthy catalyst it stays almost **flat at about 0.65 V**; with the
  worn one it swings **0.1–0.85 V**, following the upstream signal.
- With the worn catalyst, after 40 seconds of steady cruising the ECU sets **pending P0420**. Mode 06 MID 21
  shows the catalyst index (0 = perfect, the limit is 500).

**Questions:**
1. Why does the ECU make the mixture wobble on purpose?
2. Why is the downstream signal flat when the catalyst is good?
3. Why does the test need a steady cruise, and not idle?
4. A customer's car has P0420 *and* P0171. What should you fix first, and why?

<details><summary>Answers</summary>

1. A three-way catalyst needs an exhaust that alternates slightly between rich and lean. It stores oxygen during the lean moments and uses it during the rich ones. The small, regular wobble keeps it working and also gives the ECU a known "test signal".
2. A healthy catalyst stores and releases oxygen, smoothing out the wobble, so the gas after it is steady.
3. The monitor needs a stable, warm catalyst and enough exhaust flow for the wobble to be meaningful. At idle the flow is so small that even a worn catalyst can hide the wobble.
4. The P0171 (lean). A wrong mixture upsets the catalyst and its test. Fix the fuel fault, clear the codes, then re-check the catalyst. In the simulator, as in many real ECUs, the catalyst monitor will not even run while the fuel trims are at their limit or the engine misfires.
</details>

---

### F. Broken sensors, failsafes and limp home

**Goal:** see what the ECU does when a sensor fails, how the fault shows on a scan tool, and why the car can
still run.
**Time:** 20 minutes.

**Part 1: scenario "Dead coolant temperature sensor"** (the sensor wire is open).

![Coolant sensor open](images/ect_open_live.png)

- The scan tool shows coolant temperature **−40 °C**, the classic sign of an open circuit (the input is pulled
  up to 5 V, which the sensor curve reads as the coldest possible value).
- The engine still runs normally. The ECU noticed the impossible voltage, stored **P0118**, and now uses a
  *model* of the coolant temperature built from the fuel it has burned.
- The **radiator fan runs all the time** (FAN lamp), since the ECU can no longer tell if the engine is hot.
- Try **short to ground** instead: the reading jumps to a very high temperature and the code is **P0117**.

**Part 2: scenario "Throttle sensors disagree (limp home)".**

![Limp home](images/limp_cluster.png)

- The electronic throttle has two position sensors that must always agree. Here one is wrong by 15 %. Within a
  fraction of a second the ECU sets **P2135**, switches off the throttle motor, and the **EPC** lamp lights.
- The throttle springs to a small fixed opening. The engine runs at about 1,000 rpm and the gas pedal no
  longer does anything. In gear the car can only creep along on that engine speed: enough to get off the road
  slowly.
- Compare **Faults → Sensors → Pedal position sensor D**: the car goes into *reduced power* instead (the pedal
  works, but only up to about 40 %).

**Questions:**
1. How can the ECU tell an open circuit from a genuinely cold engine?
2. Why does a broken throttle sensor cause limp home, when a broken coolant sensor does not?
3. Why do throttles and pedals have *two* sensors each?

<details><summary>Answers</summary>

1. By the voltage. In normal use the coolant sensor voltage stays between roughly 0.5 and 4.8 V. An open circuit pulls it to 5 V (outside the possible range), a short to ground pulls it to 0 V.
2. If the ECU cannot be sure where the throttle is, it cannot safely control engine power; the car could accelerate unexpectedly. With a failed coolant sensor, a reasonable estimate is enough to keep running.
3. Safety: two independent sensors with different characteristics can check each other. If they disagree, the ECU knows *something* is wrong even if it cannot tell which one.
</details>

---

### G. Readiness monitors and the emissions inspection

**Goal:** understand readiness monitors, why clearing codes before an inspection does not help, and what a
"drive cycle" is.
**Time:** 25 minutes (or 10 with time acceleration).

**Set-up:** scenario **"Freshly cleared codes (readiness incomplete)"**. Open the **Monitors** tab and the scan
tool's readiness (I/M) screen side by side.

![Monitors](images/monitors_tab.png)

**Steps:**
1. After clearing, every monitor reads *incomplete*. This is what an inspection station sees if someone cleared
   the codes just before the test.
2. Read the right-hand column: each monitor explains what it still needs.
3. Do a full drive cycle:
   - **Environment → Cold soak**, then key on and start. The *O2 sensor heater* and *EVAP* tests need a cold
     start.
   - Idle about a minute.
   - Drive to a steady 60 km/h for about 7 minutes (hand throttle). The *catalyst* and, after 5 minutes of
     running, *EVAP* complete.
   - Lift off the gas in gear for a few seconds (a deceleration fuel cut). The *O2 sensor* test needs this.
   - Stop and idle a minute. *EGR/VVT* completes here: it compares the cam position during the cruise with its
     rest position at a warm idle.
4. Watch the monitors turn *complete* one by one, on the Monitors tab and on the scan tool.
5. For a quick demonstration of an inspection screen, set a monitor to **complete** or **incomplete** in the
   *Readiness* column.

**Questions:**
1. Why does clearing codes not get a car through an inspection?
2. Why do the EVAP and O2-heater tests need a cold start?
3. What is the difference between PID 01 (since codes cleared) and PID 41 (this drive cycle)?

<details><summary>Answers</summary>

1. Clearing codes also resets all monitors to *incomplete*. The inspection fails (or refuses to test) until enough monitors have run again, and if the fault is still there it comes straight back.
2. The EVAP test needs the fuel tank at a stable, known temperature, close to the air temperature. The heater test measures how long the sensors take to warm up from cold.
3. PID 01 shows which monitors have completed at least once since the codes were last cleared (what inspections use). PID 41 shows only the current trip.
</details>

---

### H. The mystery car (assessment)

**Goal:** a complete diagnosis using only a scan tool, as in a workshop.

**Set-up (teacher, before the students arrive):**
1. Choose a fault on the Faults tab, or a scenario. Good candidates: worn plug in one cylinder, vacuum leak,
   leaking injector, lazy upstream O2 sensor, stuck-open thermostat, fuel cap loose, low fuel pressure.
2. For an advanced class, tick **Intermittent** so the fault only appears part of the time. Or combine two
   faults.
3. Drive one or two trips so that codes and a freeze frame are stored, then key **OFF**.
4. Hide the simulator screen (a second monitor turned away, or a second PC running `./ecusim headless` on the
   same CAN bus). Students only get the scan tool.

**Student task:** read codes, freeze frame, readiness, live data and Mode 06; decide on the cause; write down
the evidence; say which repair they would do and how they would prove it is fixed.

**Checking the repair:** the student tells you the repair; you clear that fault on the Faults tab. Students then
show that the trims are normal, the monitor passes and, after the right number of trips, the MIL goes off.

---

### I. Listening to the engine

**Goal:** recognise faults by ear before reaching for the scan tool, and connect each sound to its cause.

**Time:** 20 minutes. Speakers or headphones; switch on **Engine sound (M)** under *Switches*.

The sound is made from the simulation itself: every cylinder firing is heard as one beat, in the firing order
1-3-4-2, with a strength that follows that cylinder's charge, mixture and compression. So whatever upsets a
cylinder in the simulation is also heard, at the same moment.

**Steps** (warm engine; repair the car between steps with *Clear all faults*):

| Do this | What students hear | Then confirm with |
|---|---|---|
| Idle a healthy engine; blip the gas | An even beat; a smooth rise and fall in pitch | Live data: RPM steady |
| Faults → **Ignition coil failed**, cylinder 3 | A regular stumble, "putt-putt-putt — pah": one beat in four missing and the next one late, because the crank slows without that power stroke | Mode 06 misfire counts: only cylinder 3; P0303, P0353 |
| Faults → **Random misfire** | Occasional single missing beats, never in the same place | Misfires spread over all cylinders; P0300 |
| Faults → **Worn spark plug**, cylinder 2; idle, then 3rd gear at full throttle | Smooth at idle, stumbling under load | Misfires appear only under load |
| Faults → **Low-octane fuel**; 3rd gear, full throttle from 1,500 rpm | A metallic rattle ("pinking") on top of the engine note, which fades as the ECU retards the spark | Live data: knock retard rises |
| Faults → **Vacuum leak** | A hiss at idle, and the idle a little high | STFT/LTFT positive; P0171 |
| Faults → **Exhaust leak before B1S1** | A sharp ticking in time with the engine | Upstream O2 reads lean, the engine runs rich; P2195 |
| Faults → **Weak battery**; cold soak; start | The starter turns slowly and labours before the engine catches | Battery voltage dips while cranking |
| Key **ON** without starting | The fuel pump primes for about two seconds | |

**Questions:**
1. A cylinder that does not fire is still heard faintly. Why? (What is still happening in that cylinder?)
2. Why is a dead cylinder heard as a *regular* stumble but a random misfire as an *irregular* one?
3. Why does the knock rattle fade after a second or two even though the fuel is still bad?
4. Why can a vacuum leak be heard at idle but hardly at higher engine speed?

**Answers (for the teacher):**
1. It still pumps air: the piston compresses and expels the charge, a soft puff instead of a bang.
2. A failed coil kills the same cylinder every cycle, every fourth beat. A random misfire picks a different
   cylinder each time. (The beat after a missing one also comes a little late: without that power stroke the
   crankshaft slows down. The ECU's misfire monitor measures exactly this speed dip on the crank sensor.)
3. The knock control retards the spark until the knocking stops (knock retard in live data).
4. At idle the manifold vacuum is high and the leak is a large share of the engine's air; with more throttle
   the vacuum drops and the leak flow becomes small compared with the air through the throttle.

---

### J. The automatic gearbox: converter, lock-up and a slipping clutch

**Goal:** understand what a torque converter does, see the lock-up clutch work, and diagnose a slipping clutch
from the gearbox's own codes.

**Set-up:** *Vehicle info → Gearbox: 6-speed automatic* (ignition off), start the engine, Charts: *Transmission
speeds*, *Converter*, *Gear (automatic)*, *Transmission fluid*.

**Steps:**
1. **Stall test.** Brake fully, select **D**, floor the gas for **no more than 5 seconds**. The engine settles at
   about **2,400 rpm** (the converter's stall speed) while the car stays still; the fluid temperature climbs fast.
2. Release the gas, then the brake: the car **creeps**. Accelerate gently to 70 km/h and hold it. Watch the
   *converter slip* (engine minus turbine speed): hundreds of rpm while pulling away, then it falls to **zero**
   when the lock-up clutch closes. The engine speed drops by the same amount.
3. **Kickdown:** floor the pedal at 70 km/h. The gearbox drops two or three gears and the lock-up opens.
4. Faults → **Slipping clutch in a gear**, gear 3. Drive away again with moderate gas. The shift into 3rd takes
   far longer and the engine **flares** (it races ahead of the road speed). The TCM stores **P0733**. Read the
   codes with the scan tool: they come from the **TCM**, not the engine ECU.
![Automatic: pulling away, shifting up and locking up](images/automatic_charts.png)

5. After a second drive cycle the code is confirmed, the TCM asks for the MIL, and the engine ECU stores **P0700**
   ("TCM requested MIL"): a generic scan tool that only reads the engine sees just P0700.

**Questions:**
1. Why does the engine not stall when you stop in D, while it would with a manual car in gear?
2. What would a stall speed of 3,200 rpm suggest? And 1,600 rpm?
3. Why does the lock-up clutch open for every gear change and for a kickdown?
4. Why does a slipping clutch show up as a wrong *gear ratio*?
5. A customer's car has P0700 only. What is the next step?

**Answers (for the teacher):**
1. The converter is a fluid coupling: it slips, so the engine idles against a stationary turbine (about 15 Nm
   of load, which the idle control covers with extra air).
2. Too high: slipping clutches (or a low fluid level). Too low: the engine is down on power (or the converter's
   one-way clutch slips).
3. Shifts and kickdowns need the converter's slip and torque multiplication; a locked converter would pass every
   torque jolt straight to the wheels.
4. The TCM measures input (turbine) and output speed. Their ratio must equal the gear's ratio; a slipping clutch
   lets the input run faster.
5. Read the TCM itself (on a scan tool: the transmission module, or the second answer to a generic request); P0700
   only says that the TCM has a code.

### K. Diesel: cold start and glow plugs

**Goal:** see why a diesel needs glow plugs, and diagnose a dead one.

**Set-up:** *Vehicle info → Engine: 1.6 L common-rail turbo diesel* (ignition off). *Environment → Ambient*
−10 °C, *Cold soak*. Charts: *Glow plugs / cold start*, *Engine speed*.

**Steps:**
1. Ignition **on**: the glow-plug lamp lights for about 7 s. Wait for it to go out, then start: the engine
   catches within a second and fast-idles at about 950 rpm; the glow plugs stay on (post-glow) to smooth the
   first minutes.
2. Faults → **Glow plug open circuit**, cylinder 3. Cold soak again and start. It starts, but runs rough for the
   first 15-30 seconds: cylinder 3 misfires until the walls warm up. The glow-plug module reports the open plug:
   **P0673**.
3. Faults → **Glow-plug module failed** instead. At −10 °C the engine cranks and cranks without starting
   (**P0380**). Set the ambient to +5 °C: it starts after a long crank; at +20 °C it starts almost normally.

**Questions:**
1. What ignites the fuel in a diesel, and why is it harder when cold?
2. Why does a dead glow plug only matter for a minute?
3. Why does the module know which plug has failed?

**Answers (for the teacher):**
1. The heat of compression (16:1). Cold walls and slow cranking take heat out of the air during compression, so
   it does not get hot enough; a glow plug adds a hot spot.
2. Once the engine runs, combustion heats the cylinder walls and the compression temperature rises above the
   ignition point without help.
3. It drives each plug through its own output and checks the current; an open plug draws none.

### L. Diesel: turbo, boost and EGR

**Goal:** read boost and EGR control like a technician, and tell a turbo fault from a boost leak.

**Set-up:** diesel, warm engine. Charts: *Boost (diesel)* and *EGR / MAF (diesel)*.

**Steps:**
1. Drive in 2nd at 2,000 rpm with light gas, then floor it. Boost (*map_kpa*) follows its setpoint about a second
   later: **turbo lag**. The VGT command (*vgt_cmd*) jumps to nearly closed to spool the turbo, then opens again.
2. Cruise at 60 km/h. EGR is open (about 25-30 % of the charge is exhaust gas): the MAF reads only what the
   *maf_set* asks for. Lift off: in the fuel cut EGR stays as it is; floor it: EGR closes at once.
3. Faults → **VGT vanes stuck open**. Pull away hard: boost hardly rises below 2,500 rpm, the setpoint is far
   above it with the VGT command at its limit → **P0299** (underboost), **P2563** (the vanes do not follow the
   command), reduced power.
4. Faults → **EGR valve stuck open** instead: at a cruise the MAF reads far below the setpoint even with the
   valve commanded shut; under load the engine smokes (λ near 1.2), boost suffers → **P0402**, often **P0299**.
5. Faults → **Boost leak**: the MAF reads *more* than the engine can take (the leaked air passes it first), so the
   ECU thinks EGR is not flowing → **P0401**; the VGT closes further to keep the boost.

**Questions:**
1. Why does EGR make the MAF read less?
2. Why does a boost leak set an EGR code?
3. What would a smoke-limited engine show in live data?

**Answers (for the teacher):**
1. The cylinders take the same volume, but part of it is exhaust gas from the EGR valve; the MAF only measures the
   fresh air.
2. The ECU judges EGR flow by how far the fresh air falls below what the cylinders take; leaked air also passed
   the MAF, so the fall looks too small.
3. Injected quantity (*q_mg*) held down to the smoke-limit quantity (*q_smoke*) instead of the driver's demand;
   lambda near 1.2-1.3.

### N. Hybrid: READY, the engine that starts by itself, and regeneration

**Goal:** understand what the power split does and when the engine runs.

**Set-up:** *Vehicle info → Engine: 2.0 L hybrid* (ignition off). Charts: *Power split (hybrid)*, *Battery
(hybrid)*, *Regeneration (hybrid)*.

**Steps:**
1. Brake and START: READY, silent. Select D, release the brake: the car creeps on MG2 alone.
2. Pull away gently to 40 km/h: still electric (*hcm_mode* 2 = EV; MG1 turns backwards, the engine stands still).
3. Press harder: the engine starts in about a third of a second (MG1 spins it up) and settles on its efficiency
   line; the engine speed no longer follows the road speed, MG1's speed makes up the difference.
4. Hold a steady 60 km/h: the engine runs a while to charge, then stops; the battery's state of charge swings
   gently around 55 %.
5. Brake from 80 km/h: the battery takes the energy (negative battery power), the friction share of braking stays
   low until the last few km/h.

**Questions:**
1. Why does MG1 turn backwards when the car drives electrically?
2. Why can the engine run at 1,500 rpm at 100 km/h and at 4,500 rpm at 50 km/h?
3. Why do the friction brakes take over at the very end of a stop?

**Answers (for the teacher):**
1. The engine (the carrier) stands still, the ring turns with the wheels, so the sun (MG1) must turn the other way.
2. The planetary gear has no fixed ratio: MG1's speed sets it. The HCM picks the engine speed for the power needed.
3. Below a few km/h MG2 can no longer brake usefully (little energy, and it cannot hold a stopped car).

### O. Hybrid: high-voltage faults and the battery

**Goal:** see how the HV safety systems react, and diagnose the battery from its own module.

**Set-up:** hybrid. *Diagnostics → module: BMS (hybrid battery)* and *HCM (hybrid control)*.

**Steps:**
1. Faults → **HV insulation fault** (40 kΩ). Try to get READY: refused, "CHECK HYBRID SYSTEM". The BMS stores
   **P0AA6** and keeps the contactors open: a leak to the body is a shock hazard.
2. Clear it. Faults → **HV interlock (HVIL) open**: same reaction, **P0A0A** (a connector or cover is open).
3. Faults → **Battery module drifting**, module 2, 15 %. Drive a few minutes: **P0A80** (replace hybrid battery
   pack): the module voltages in the BMS differ too much.
4. Faults → **Battery pack worn** (80 %): accelerate and brake hard a few times: the state of health falls (PID
   5B), the power limits shrink, **P0A7F**.
5. Faults → **Fuel pump failed** on the hybrid: MG1 spins the engine but it never runs: **P0A0F** (engine failed
   to start) in the HCM; the car limps on electricity.

**Questions:**
1. Why does a hybrid refuse READY with an insulation fault, rather than just setting a code?
2. Which module do you ask for the battery's codes, and why might a generic tool miss them?
3. What does P0A0F tell you, and where do you look next?

**Answers (for the teacher):**
1. A path from the HV system to the body could put several hundred volts on the car's metal; the contactors stay
   open until it is repaired.
2. The BMS (battery module): it answers as its own module; a tool that only reads the engine ECM sees none of it.
3. The engine turned (MG1 spun it) but did not run: a fuel, spark or compression problem: diagnose the engine as
   on any petrol car (the ECM's own codes and data help).

### P. Plug-in hybrid: charging, electric range and readiness

**Goal:** charging, charge-depleting and charge-sustaining driving, and why plug-ins struggle with readiness.

**Set-up:** *Vehicle info → Engine: 2.0 L plug-in hybrid*. Charts: *Battery (hybrid)*, *Charging (plug-in)*.

**Steps:**
1. Drive normally at up to 100 km/h: the engine does not start (charge-depleting) unless you floor it.
2. Read the readiness (Monitors tab): almost nothing completes, because the engine never ran. Switch on
   *Diagnostics → Inspection mode* and drive: the engine keeps running and the monitors can complete.
3. Drive until the battery is down to about 18 %: the car switches to charge-sustaining and behaves like the
   regular hybrid.
4. Stop, switch off, *Environment → Plugged in*: the cluster shows CHARGING; at 3.3 kW the battery takes about
   four hours from 20 % to full (*Time acceleration* helps). Try to drive away while plugged in: refused.
5. Faults → **On-board charger failed**: plugged in but no current flows: **P0D27**.

---

### M. Diesel: the particulate filter and its regeneration

**Goal:** understand soot loading, active regeneration and the DPF codes.

**Set-up:** diesel, warm engine, standing in neutral. Charts: *DPF / regeneration* and *Exhaust temps (diesel)*.
*Environment → DPF soot load: needs a regeneration* (or *full*), **Set**.

**Steps:**
1. Hold the engine at about 2,000 rpm for a few seconds (the pressure reading needs some exhaust flow): the
   ECU's estimate (*soot_est*) rises, read from the differential pressure. Over about 24 g (*full*) the DPF lamp
   lights.
2. *Diagnostics → Start DPF regeneration (service)*. The idle rises to 2,000 rpm; post-injection (*post_mg*)
   burns in the oxidation catalyst, and the temperature before the DPF climbs to about 620 °C. Heating the filter
   takes a few minutes, then the soot burns off: about 20 minutes in all from "needs a regeneration"
   (*Environment → Time acceleration* ×10 helps). The scan tool shows it in PID 8B.
3. Faults → **DPF cracked / removed**, drive a few minutes: the differential pressure stays near zero however
   hard you drive → **P2002**.
4. Faults → **DPF pressure pipe off**: the sensor reads nothing even under load → **P2453**; the ECU carries on
   with its soot model alone.
5. Faults → **DPF blocked with ash**: high pressure that no regeneration can clear → **P2463**; the car keeps
   trying to regenerate.

**Questions:**
1. Why do short trips fill a DPF?
2. Why does a regeneration need the oxidation catalyst?
3. How can the ECU tell a cracked filter from a pipe that has come off?

**Answers (for the teacher):**
1. Soot only burns off above about 300 °C (slowly) and 550 °C (fast); town driving never gets the filter that hot,
   and an active regeneration needs a few minutes of steady driving to finish.
2. Post-injected fuel does not burn in the cylinder: it burns on the catalyst, which turns it into the heat that
   brings the filter to 600 °C.
3. A cracked filter still shows a little pressure that rises with the flow; with the pipe off the sensor sees no
   difference at all.

---

## 7. Tips for the classroom

- **Repair the car between lessons:** *Faults → Clear all faults*, then *Diagnostics → Clear codes*. For a
  completely fresh car, use *Diagnostics → Battery disconnect…* (permanent codes still survive, as in a real
  car), or start the program with `--no-state`.
- **Save your own lessons** with *Save current as preset…*. They appear in the Scenario list next time.
- **Speed things up** with *Environment → Time acceleration* during warm-ups and long cruises. Use 1× while
  students are driving.
- **Show cause and effect** with *Live data → Show plant truth*. It shows what the engine is really doing
  next to what the sensors report.
- **Pause the charts** before asking a question about them.
- A projector works well with the window full-screen; the cluster, charts and lamps are readable at a distance.
- On a real scan tool, "no communication" almost always means the key is not ON, or pin 16 has no 12 V
  (section 8).
- **A scan tool for everyone:** switch on *ELM327 → Wi-Fi / TCP* with *Allow phones…* ticked and let the
  students connect their phones' OBD apps. Only one app can be connected at a time per adapter, so pass the
  car around, or run one simulator per group.

---

## 8. Troubleshooting

| Problem | What to check |
|---|---|
| The engine will not crank | Gearbox in neutral, or the clutch pressed (the cluster says "PRESS CLUTCH TO START"). Is a *Weak battery* or *Crankshaft position sensor* fault active? |
| The engine cranks but will not start | Faults tab: *Fuel pump failed*, *Crankshaft position sensor*, or an empty tank (Environment → Fuel level). |
| The scan tool says "no communication" | Ignition ON? CAN tab shows *Connected*? 12 V on pin 16 and ground on 4/5? Bus terminated (about 60 Ω between pins 6 and 14 with power off)? Tool set to CAN 11-bit 500 kbit/s? |
| CAN tab: "cannot open CAN interface" | Linux: is the interface up (`ip link show can0`)? For `/dev/ttyACM0`, your user must be in the `dialout` group (`uucp` on Arch Linux). Windows: is the adapter's driver installed? |
| Occasional slow or missing answers with an slcan adapter on a busy bus | slcan firmware can drop frames under heavy bus traffic (the scan tool just retries). candleLight firmware on the same CANable does not. |
| The window does not open (Linux) | Run it from a terminal to see the message. If `/tmp` does not allow running programs, start it with `TMPDIR=$HOME/.cache ./ecusim`. |
| An ELM327 app says "unable to connect" or "no data" | Ignition ON? (The adapter answers with the key off, the car does not.) Is the app set to *automatic* protocol, or to CAN 11-bit 500 kbit/s? |
| A phone can't reach the Wi-Fi adapter | Is *Allow phones and other computers to connect* ticked? Same Wi-Fi network as the computer? Some school networks block devices from reaching each other; a phone hotspot that the computer joins works around that. Check the computer's firewall allows the port (35000). |
| A Linux program does not list /dev/ttyELM327 | Has the one-time setup been done (the tab says so)? Is the virtual serial port switched **On**? Try a name the program looks for, e.g. `ttyUSB-ELM327` (run the setup again for the new name). Programs that list only kernel devices never show virtual ports: type the path, or use two crossed USB-serial adapters. |
| The ELM327 tab says the port is in use | Another program (or a second ecusim) already uses that TCP port or serial port. Pick another one. |
| A monitor never completes | Read its hint on the Monitors tab. EVAP and the O2 heater need a cold start (Environment → Cold soak). |

---

## 9. Reference

**OBD-II services the simulator answers:**

| Mode | What it is |
|---|---|
| 01 | Live data: 47 PIDs, including fuel trims, both O2 sensors, catalyst temperature, readiness, engine torque (61/62/63/8E), gear selector status (65); the TCM: actual gear and ratio (A4) |
| 02 | Freeze frame |
| 03 / 07 / 0A | Confirmed / pending / permanent trouble codes |
| 04 | Clear codes (refused while the engine is running, as many ECUs do) |
| 06 | On-board monitor test results: misfire counts per cylinder, O2 sensor response, catalyst, EVAP, VVT, heaters |
| 09 | VIN, calibration ID, CVN, ECU name, in-use monitor performance counters |

**Trouble codes the ECU can set:** around 90, covering misfire (P0300–P0304), fuel system (P0171/P0172),
catalyst (P0420), oxygen sensors and heaters (P0130–P0141, P2195/P2196, P0030/P0036), EVAP (P0441–P0456,
P0496), sensor circuits (MAF, MAP, coolant, intake air, throttle, pedal, knock, crank, cam, tank pressure, fuel
level, vehicle speed), injector and coil circuits, VVT and timing chain (P0011, P0012, P0016), thermostat
(P0128), idle speed (P0506/P0507) and system voltage (P0562/P0563). The Diagnostics tab shows a description for
each code it stores.

**Trouble codes the TCM can set (automatic):** range switch (P0705), fluid temperature sensor (P0711–P0713),
input and output speed sensors (P0715, P0720), gear ratio (P0731–P0736, one per gear), converter clutch stuck
off / on (P0741 / P0742), shift solenoids A–D (P0750, P0755, P0760, P0765) and fluid over temperature (P0218).
Confirmed TCM codes make the engine ECU store **P0700** and light the MIL.

**The diesel's generic OBD:** PID 01 reports a compression-ignition engine with the diesel monitors (NMHC
catalyst, boost pressure, exhaust gas sensor, PM filter, EGR; plus misfire, fuel system and comprehensive
components); fuel type (51) is diesel. Diesel PIDs: 23 rail pressure, 2C/2D EGR, 5D injection timing, 5E fuel
rate, 69 commanded / actual EGR, 6A intake throttle, 6B EGR temperature, 6D fuel pressure control, 70 boost
control, 71 VGT, 75 turbocharger temperatures, 77 charge air, 78 exhaust temperatures, 7A DPF pressures, 7C DPF
temperatures, 87 wide-range manifold pressure, 8B aftertreatment (regeneration), A2 injected quantity. Mode 09
answers the compression-ignition in-use counters (0B) instead of 08. There are no fuel trims, spark timing,
narrow-band O2 or EVAP PIDs on a diesel.

**Diesel trouble codes:** rail pressure (P0087, P0088, P0093, P0191-P0193), metering valve (P0001), boost
(P0234, P0299, P2263, P0236-P0238), VGT (P0045, P2563), glow plugs (P0380, P0671-P0674), EGR (P0401-P0406),
oxidation catalyst (P0420), DPF (P2002, P2453-P2455, P2459, P2463), exhaust temperature sensors (P0545/P0546,
P2032/P2033, P242C/P242D), fuel and charge-air temperature (P0182/P0183, P0097/P0098), cylinder balance
(P0263, P0266, P0269, P0272), plus the shared ones (MAF, coolant, intake air, pedal, crank, cam, O2 sensor, VSS,
voltage, thermostat, misfire at idle).

**The hybrids' generic OBD:** three modules. The engine ECM reports fuel type 17 (hybrid gasoline) and the petrol
engine's PIDs; the hybrid control module (11-bit 7E2/7EA) answers its monitor status, vehicle speed, codes and
identity; the battery module (7E3/7EB) answers PID 5B (hybrid battery pack remaining life) and its codes. PID 9A
(hybrid/EV system data) and the plug-ins' Mode 09 consumption records are not simulated: their exact layouts could
not be checked. **Hybrid codes:** P0AA6 (insulation), P0A0A (HV interlock), P0A0F (engine failed to start), P0A3F
/ P0A4B (MG2 / MG1 position sensors), P0A78 (inverter), P0A93 (inverter cooling), P0A94 (DC/DC converter),
P0A80 (replace pack: modules differ), P0A7F (pack deterioration), P0A7E (pack over temperature), P0A81 (cooling
fan), P0A9C-P0A9E (battery temperature sensors), P0ABF (current sensor), and for the plug-in P0D27 (charger) and
P0CF4 (pilot signal).

**Hybrid data:** 2.0 L Atkinson-cycle engine (about 175 Nm), MG1 40 kW, MG2 70 kW, 1.4 kWh battery, 1,420 kg,
0-100 km/h about 9.5 s. Plug-in: MG1 50 kW, MG2 120 kW, 14 kWh battery, 1,600 kg, 0-100 km/h about 8 s,
charging 3.3 or 6.6 kW.

**Diesel engine data:** 1,598 cc, compression 16:1, 4 cylinders, 16 valves, common rail 250-1,800 bar,
variable-geometry turbo up to about 2.4 bar absolute, 85 kW at 3,750 rpm, about 260 Nm at 2,000-2,500 rpm,
idle 800 rpm warm, governor from 4,500 rpm. Final drive 3.65 with the manual (100 km/h in 6th at about
2,050 rpm); with the automatic, stall speed about 2,100 rpm.

**Engine data (1.6 petrol):** 1,598 cc, 4 cylinders, 16 valves, intake cam phasing, 90 kW at 6,000 rpm, 158 Nm at
4,000–4,500 rpm, idle 750 rpm warm, rev limit 6,700 rpm. 6-speed manual gearbox, 1,250 kg; 100 km/h is about 2,700 rpm in 5th
and 2,250 rpm in 6th. Automatic: 6 speeds (4.15 / 2.37 / 1.56 / 1.16 / 0.86 / 0.69, final drive 3.75), torque
converter with lock-up, stall speed about 2,400 rpm.

The technical design (how the engine, sensors and ECU are modelled) is described in [DESIGN.md](DESIGN.md).
