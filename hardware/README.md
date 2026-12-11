# StoveDetector Hardware (Revision R5)

Everything needed to fabricate the R5 carrier board and 3D-print the snap-fit enclosure with magnetic/adhesive ball-socket mount.

## Bill of Materials (Core Electronics)

| Part | Notes |
|---|---|
| **Seeed XIAO ESP32-S3** (or Plus) | 8 MB flash, 8 MB octal PSRAM, u.FL WiFi antenna |
| **MLX90640ESF-BAA** | 32×24 thermal IR array, 110°×75° FOV (wide angle) |
| **Murata PKLCS1212E4001-R1** | 3 kHz passive piezo sounder |
| **PAM8904EGPR** | 2× charge-pump piezo driver (with supporting passives on R5 PCB) |

## Folders

- [**pcb/**](pcb/README.md) — KiCad 9 schematic, layout, symbols/footprints, top/bottom renders, and ready-to-upload JLCPCB manufacturing pack (`manufacturing/ORDER.md`, Gerbers, BOM, CPL).
- [**enclosure/**](enclosure/README.md) — Ready-to-print STLs & STEPs (`case-base.stl`, `case-lid.stl`, `socket-base.stl`, `ball-pad.stl`) and assembly previews.
