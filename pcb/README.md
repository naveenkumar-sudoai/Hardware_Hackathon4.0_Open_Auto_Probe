# /pcb — PCB design

The tester's control board (ESP32-C3 + servo drivers + buck converters +
measurement divider) and its manufacturing **Gerber / drill** outputs.

## Contents

- `kicad_desig_files/Hardware_Hackathon/` — the **KiCad project**
  (`.kicad_pro`, `.kicad_sch`, `.kicad_pcb`, `.kicad_prl`) plus
  `production/` (BOM, positions, netlist, and a gerber export).
- `gerbers/Hardware_Hackathon.zip` — fab-ready Gerber + Excellon drill set
  (13 files: F/B copper, mask, paste, silkscreen, edge cuts, PTH + NPTH drills).

## Status

- [x] KiCad project — `kicad_desig_files/Hardware_Hackathon/`
- [x] Gerbers + Excellon drill — `gerbers/Hardware_Hackathon.zip`

> Note: two gerber exports exist — `gerbers/Hardware_Hackathon.zip` and the one
> inside `kicad_desig_files/Hardware_Hackathon/production/`. They are near-identical
> 13-file sets; `gerbers/` is the canonical fab output.
