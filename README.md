# Flying Probe Tester

A desktop **flying-probe PCB tester** for continuity and isolation testing. Two
five-bar parallel arms carry spring-loaded probes over a bare board; a shared
Z-axis lowers them onto pads, and a two-wire resistance measurement tells you
whether the board's nets are connected (continuity) and whether neighbours are
separated (isolation).

Everything runs from a **static browser app** (no server, no build step): drop in
a board's Gerbers, build a test plan, and run it on the **built-in simulator**
(which can inject faults) or on the **real machine** over Web Serial.

---

## The problem

Verifying a bare PCB after manufacturing — that every net is actually connected
and that no adjacent traces are shorted — is normally done on a commercial
flying-probe / ICT machine (expensive, service-lab equipment) or by hand with a
multimeter (slow, error-prone, impractical beyond a handful of nets). This
project is an attempt at a **low-cost, open, desktop flying-probe tester** that
automates the *continuity* and *isolation* pass over a bare board using hobby
servos, a stepper Z-axis, and an ESP32-C3.

## Target users

- **Hobbyists & makers** doing low-volume or one-off PCBs who want an automated
  continuity/isolation check without buying test-lab time.
- **Students & educators** learning about kinematics, resistance measurement, and
  automated test.
- **Hackathon / prototype builders** who need a quick sanity check on a hand-built
  or low-cost-fab board.

It is **not** intended to replace a production flying-probe tester or full ICT —
see [Limitations](#limitations).

---

## How it works

1. **Load a board** — Gerber X2 (copper / mask / silk / profile) + Excellon drill
   files, or a zip of them. The app builds the pads and netlist (from Gerber net
   attributes, or by rasterising the copper and tracing connectivity through plated
   holes when there are none).
2. **Plan tests** — continuity as a spanning tree over each net's probe-able pads,
   plus isolation between nets whose copper comes within a chosen gap. A motion
   planner inserts detours so the two heads never collide, and skips anything out
   of reach.
3. **Run** — the app drives the machine (or the simulator) through
   `GO -> Z down -> MEAS -> Z up` per test, and marks each one PASS / FAIL against
   resistance thresholds.

---

## Repository layout

```
pcb/                   KiCad source + Gerbers
  kicad_desig_files/   KiCad project (Hardware_Hackathon) + production BOM/positions
  gerbers/             fab-ready gerber zip (Hardware_Hackathon.zip)
firmware/              PlatformIO firmware (ESP32-C3)    (src/, backup/, .vscode/)
  src/main.cpp         servos, Z axis, measurement, serial protocol
  src/kinematics.h     five-bar forward/inverse kinematics + collision check
  backup/              older bring-up tests (servo/stepper/full hardware)
ui/                    The browser app (open ui/index.html, no build step)
  js/geometry.js       machine geometry + kinematics (mirrors src/kinematics.h)
  js/gerber.js         Gerber / Excellon parser
  js/board.js          pads, netlist, test-plan + motion planning
  js/machine.js        SimMachine + SerialMachine (Web Serial)
  js/view.js           canvas rendering of board, arms, results
  js/demo.js           demo board written out as real Gerber X2 + drill files
cad/                   STEP assembly + parts.json + geometry-extraction tools
  Laser_cuts/          laser-cut DXF/PDF, printed parts, renders, cut list
firmgen/               FirmGen export (submission zip + built .bin)  (screenshots TODO)
photos/                build photos (photo-01..04.jpeg)
docs/                  additional notes
```

---

## Hardware

| Part | Qty | Role |
|------|----:|------|
| ESP32-C3 devkit | 1 | Controller (USB CDC serial) |
| Tower Pro MG995 servo | 4 | Two per five-bar arm (left / right) |
| 28BYJ-48 stepper + ULN2003 | 2 | Shared Z axis (rack & pinion) |
| MP1584 buck converter | 2 | 24 V -> 5 V (one per arm) |
| 220 uF electrolytic | 2+ | Rail decoupling at the bucks |
| 24 V 2 A DC adapter | 1 | Main power input |
| 1 kOhm resistor | 1 | Measurement reference (Probe A pull-up) |
| 3D-printed frame / arms / fixture | — | The machine itself |

### Pinout (ESP32-C3)

| Function | Pin |
|----------|-----|
| Servo 0 — arm A left | GPIO 0 |
| Servo 1 — arm A right | GPIO 1 |
| Servo 2 — arm B left | GPIO 10 |
| Servo 3 — arm B right | GPIO 20 |
| ULN2003 IN1..IN4 (both boards in parallel) | GPIO 4, 5, 6, 7 |
| Probe A sense (ADC) | GPIO 3 |

Avoid GPIO 2, 8, 9 (strapping/boot), 18, 19 (USB), 21 (boot log).

### Measurement

Two-wire divider: **Probe A -> 1 kOhm -> 3V3**, **Probe B -> GND**. The ADC (11 dB
attenuation, ~2.5 V range) reads the midpoint; resistance is

```
ohm = R_REF * mv / (VCC - mv) - offset
```

Open = `inf`. Default pass thresholds: continuity <= 10 Ohm, isolation >= 1 kOhm.

---

## Build & flash

Firmware is PlatformIO / Arduino. From the repository root:

```bash
cd firmware
pio run -t upload
```

or open the `firmware/` folder in VS Code with the PlatformIO extension and press
**Upload**. The C3's built-in USB CDC is used (`ARDUINO_USB_CDC_ON_BOOT=1`); if the
uploader can't connect, hold the board's **BOOT** button while it connects.

## Run

1. **Power sequence**: plug the ESP32-C3 into USB first (it homes the servos after
   ~2 s), *then* switch on the 24 V rail. Keep all grounds tied (ESP32 <-> bucks <->
   24 V).
2. Open `ui/index.html` in **Chrome or Edge** (Web Serial; Firefox unsupported).
3. Pick **Machine**, press **Connect**, and choose "USB JTAG/serial debug unit".
   Close the PlatformIO serial monitor first — only one program can hold the port.
4. **Calibrate** (Machine tab): Home should put probe A's tip 53.9 mm right and
   19.1 mm above the fence corner. Nudge each servo with the sliders and press
   **Set A/B home**. If a servo turns the wrong way, flip its sign with
   `CAL SERVO n 1500 -10`.
5. Load the **demo board** (or your Gerbers), set rotation/offset/thickness, press
   **Build plan**, then **Start**.

The **Simulation** mode needs no hardware and can inject random open/short faults
so you can watch the plan find them.

---

## Geometry & kinematics

Machine frame (mm, from above): origin midway between arm A's servos, **+y toward
arm B**, Z up. Arm B is arm A rotated 180 deg about (0, 150).

Each arm is a five-bar linkage in its own frame (origin midway between its servos):

- servo spacing `BASE_HALF = 50 mm`
- proximal links `L1 = 100 mm`
- distal links `L2 = 140 mm`
- home proximal angles `142.3657 deg` / `37.6343 deg`
- probe-tip offset from the head pivot ~= 15 mm (turns with the left distal link).
  In the final build the probe pin is **tilted 15 deg** in its holder so the tip
  lands ~14.6 mm ahead of the head; the tip is *not* on the joint axis — add a tool
  offset of ~9 mm beyond the probe joint along the left distal link and ~11.5 mm to
  the side. See `cad/Laser_cuts/README.txt`.

The firmware (`firmware/src/kinematics.h`) and the UI (`ui/js/geometry.js`) share
the same numbers (taken from the CAD) — **change both together**. The head outlines
used for collision checking come from `cad/` via `cad/tools/head_hulls.py`.

### Laser-cut & 3D-printed parts

The frame, arms, and fixture are a budget build: **3 mm acrylic** links and
**3 mm MDF** deck/towers/fixture, plus a handful of 3D-printed parts. Everything is
in [`cad/Laser_cuts/`](cad/Laser_cuts/) — part-per-file DXFs, nested sheet layouts,
a `cut_list.csv` for pricing, the printed `STEP`/`STL` parts, and the Python source
that generates the geometry.

- **Laser**: 52 pieces (~1,870 cm², ~16 m of cut) across two 3 mm sheets — MDF for
  the deck/towers/fixture, acrylic for the arm links.
- **Printed** (two sets, 15–20 % infill): `head_carriage`, `z_slider`,
  `z_pinion_12T_m1`, `probe_holder`.
- **Renders** in [`cad/Laser_cuts/renders/`](cad/Laser_cuts/renders/):
  isometric, rear, exploded, electronics, and the tilted-probe close-up.

> ⚠️ The laser-cut build is documented but **not yet built/tested** — see the
> "Known limits" in `cad/Laser_cuts/README.txt` and the [Limitations](#limitations)
> section.

---

## Firmware serial protocol (115200 baud, one command per line)

Every command gets one reply line: `OK <cmd> ...` or `ERR <cmd> <reason>`.

| Command | Effect |
|---------|--------|
| `PING` | `OK ping flying-probe 1` |
| `STATUS` | state, tip A/B, Z depth, servo us |
| `GO ax ay bx by [mm/s]` | move both tips together in a straight line |
| `HOME` | raise Z, then glide arms to the CAD home pose |
| `Z depth` | lower both probes to `depth` mm (0 = up) |
| `MEAS` | `OK meas mv=... ohm=...` |
| `STOP` | stop any move; servos hold, coils off |
| `RELAX` | detach all servos (arms free); any move re-powers |
| `SERVO n us` | raw servo pulse (calibration) |
| `STEP n` | raw Z half-steps (calibration) |
| `CAL ...` | read/write calibration (SERVO / HOME / Z / METER / SPEED / RESET) |

Calibration is persisted in NVS flash via `Preferences`.

---

## Safety notes

- **Servo voltage 5.0-6.0 V max** (MG995). Above ~6.6 V the servos overheat and
  jitter; a fitted arm swept past its mechanical stop will stall at full torque and
  strip the gear. Bring-up sweeps are clamped to 1000-2000 us for this reason.
- Power the MCU before the servo rail so the signal lines are never floating while
  the servos are live.
- Keep a common ground between the ESP32, both bucks, and the 24 V adapter.

---

## Limitations

- **Two-wire measurement** (a simple divider), not a four-wire Kelvin bridge, so
  low-resistance readings carry more error than a proper milliohm meter. TODO: log
  measured accuracy / repeatability numbers.
- **Reach** is limited by the five-bar arm workspace; tests outside reach are
  skipped rather than attempted.
- **Two probes only** — a single resistance at a time. No voltage/current stimulus
  or boundary-scan.
- **No Z-axis end-stop / limit switch yet** (a known next step); Z relies on open-loop
  stepper steps. TODO: add the physical end-stop.
- **Two-wire threshold limits** are defaults (continuity <= 10 Ohm, isolation >=
  1 kOhm) and may need tuning per board.
- **Laser-cut build is documented but not yet built/tested**: plain M3 pivots on
  threaded screws have play and wear the acrylic holes, so expect ~1 mm class
  accuracy at best, and glued joints are permanent. The tilted probe tip also slides
  ~0.25 mm sideways per 1 mm of spring compression, so Z over-travel must be kept
  small. (From `cad/Laser_cuts/README.txt`.)

---

## Links

- **[`/pcb`](pcb/)** — KiCad project (`pcb/kicad_desig_files/Hardware_Hackathon/`)
  and Gerbers (`pcb/gerbers/Hardware_Hackathon.zip`).
- **[`/cad`](cad/)** — STEP assembly (`cad/flying_probe_5bar_final_assembly.step`),
  `parts.json`, `head_hulls.json`, and the geometry-extraction tools.
- **[`/cad/Laser_cuts`](cad/Laser_cuts/)** — laser-cut DXFs, printed STEP/STL parts,
  `cut_list.csv`, and [renders](cad/Laser_cuts/renders/) (isometric / exploded /
  electronics).
- **[`/photos`](photos/)** — build photos ([`photo-01`](photos/photo-01.jpeg) …
  [`photo-04`](photos/photo-04.jpeg)).
- **Demo video** — [`photos/demo_vid.mp4`](photos/demo_vid.mp4).
- **Report (PDF)** — [`docs/Flying_Probe_Tester_Report.pdf`](docs/Flying_Probe_Tester_Report.pdf).

---

## FirmGen export

The firmware was generated with FirmGen. The export lives in
[`/firmgen`](firmgen/): the submission archive (`flying_probe_submission.zip` — a
layered ESP-IDF project + `docs/overview.md`) and the compiled image
(`flying_probe.bin`). The *generated* ESP-IDF firmware is separate from the
hand-written PlatformIO/Arduino firmware in [`/firmware`](firmware/).

- TODO: add FirmGen session screenshots (and chat transcript, if kept) to
  [`/firmgen`](firmgen/).

---

## Project status & notes

Working prototype built for a hackathon. Both arms move, the Z axis lowers the
probes, and the full load -> plan -> run -> measure loop works in simulation and on
the machine.

Current power scheme: 24 V 2 A adapter feeds two MP1584 buck converters (one per
arm), each decoupled with 220 uF. The ESP32-C3 is powered over USB from the laptop.

Hardware lessons learned (apply before powering servos again):
- One servo's gear stripped during bring-up: the test sweep drove the fitted arm
  past its mechanical stop, stalling the servo at full torque. Sweeps are now
  clamped to a safe pulse range and the firmware limits servo swing.
- Keep a solid common ground between the ESP32 and the servo supply; a floating
  ground makes servos twitch randomly.

Known next steps: per-arm angle calibration, better power decoupling, a physical
end-stop / limit switch on Z, and building the laser-cut frame.
