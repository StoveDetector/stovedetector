# Ordering the R5 Carrier PCB at JLCPCB

Ready-to-upload manufacturing package (KiCad 9 verified: ERC 0, DRC 0).

| Step | Setting or file |
|---|---|
| Gerbers | `xiao-carrier-r5-gerbers.zip` |
| Board | 2 layers, 1.6 mm, FR-4, lead-free HASL, 23.2 × 57.7 mm |
| Depanelling | Routed tabs recommended for clean case edges (V-cut also acceptable) |
| Assembly | Standard SMT, top side, **with XIAO, without thermal sensor** |
| BOM | `bom-jlcpcb-with-xiao-without-sensor.csv` |
| Placement (CPL) | `cpl-jlcpcb-with-xiao-without-sensor.csv` |
| Not placed | `U2` (MLX90640ESF-BAA) — hand-soldered flat on board with leads trimmed ≤ 1.0 mm |

## Step-by-Step

1. **Upload Gerbers:** Upload `xiao-carrier-r5-gerbers.zip` and verify **23.2 × 57.7 mm, 2 layers, 1.6 mm FR-4, lead-free HASL**.
2. **Enable PCB Assembly:** Top side, **Standard assembly**, confirm parts placement enabled.
3. **Upload BOM & CPL:** Use `bom-jlcpcb-with-xiao-without-sensor.csv` and `cpl-jlcpcb-with-xiao-without-sensor.csv` (14 rows, all resolved to LCSC part numbers; `U2` omitted for hand soldering). Alternative BOM/CPL pairs with or without the XIAO/sensor are also included in this folder.
4. **Verify Placement Preview:**
   - `U1` (XIAO ESP32-S3 Plus): USB-C connector pointing toward the rounded-corner south edge. Underside pads showing as unmatched is expected (castellation-only footprint over a board cutout).
   - `BZ1` (Murata piezo): 90°, long axis across the board (non-polarized).
   - `F1` and `FB1`: east-west on the west edge (both non-polarized).
5. **Assembly Remark (copy/paste into JLCPCB remark box):**

```text
U1 (C47997983 XIAO ESP32S3 Plus): footprint uses only the 14 castellated edge pads; underside pads sit over a cutout and will show unmatched (expected). Center U1 on its pads with USB-C pointing south. Press the included U.FL antenna onto U1 (no solder/adhesive, leave loose); discard pin headers. BZ1 (piezo): non-polarized, terminals on west and east pads.
```

## Final Assembly

1. Solder `U2` (MLX90640ESF-BAA) flat on the board and trim leads to ≤ 1.0 mm below the PCB.
2. Flash the firmware from `firmware/` (`pio run -t upload`).
3. Snap into the 3D-printed enclosure (`hardware/enclosure/`).
