# /firmgen — FirmGen export

The firmware-generation artifacts from FirmGen.

## Contents

- `flying_probe_submission.zip` — the FirmGen submission archive (50 files):
  a **layered ESP-IDF 5.5.7 / ESP32-C3** firmware project (`app/`, `services/`,
  `modules/`, `drivers/`, `interfaces/`, `platforms/esp32/`, `bsp/`, `osal/`,
  `main/`), `sdkconfig`, and `docs/overview.md` (the FirmGen summary).
- `flying_probe.bin` — the compiled firmware image (243,536 bytes).

> Note: this is a *separate, FirmGen-generated* ESP-IDF implementation. The
> working firmware actually flashed to the machine is the hand-written
> PlatformIO/Arduino project in [`/firmware`](../firmware/). See
> `docs/overview.md` in the zip for the generated firmware's command set
> (`DRYRUN`, `SERVO`, `CAL`, `ANGLE`, `MOVE`, `TEST`, `SENSE`, …).

## Status

- [x] FirmGen submission archive + compiled binary — present
- [ ] Screenshots of the FirmGen session — **TODO: missing**

> TODO: add the FirmGen session screenshots (and chat transcript if you kept one)
> here.
