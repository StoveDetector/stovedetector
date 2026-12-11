# XIAO Carrier R5 PCB

Single-board carrier for the **Seeed XIAO ESP32-S3 Plus**, **MLX90640ESF-BAA** thermal sensor, and **Murata PKLCS1212E4001-R1** piezo sounder driven by a **PAM8904EGPR** 2× charge-pump driver.

- **Board size:** 23.2 × 57.7 mm, 2-layer FR-4 (1.6 mm)
- **KiCad 10 verified:** ERC 0, DRC 0, schematic parity 0 (top solder mask closed over U2 TO-39 pads so the sensor seats flat without a spacer)
- **Enclosure:** Fits `../enclosure/` (`case-base.stl` + `case-lid.stl`)

![R5 carrier PCB top render](renders/render-top.png)

## Bill of Materials (15 Parts)

| Ref | Part | LCSC / JLCPCB | Role |
|---|---|---|---|
| U1 | Seeed XIAO ESP32S3 Plus (102010671) | C47997983 | ESP32-S3 MCU + certified WiFi module (FCC ID Z4T-XIAOESP32S3P) |
| U2 | MLX90640ESF-BAA | C17380659 | 32×24 thermal IR array (110°×75° FOV); hand-soldered, leads ≤ 1.0 mm |
| BZ1 | Murata PKLCS1212E4001-R1 | C113159 | 3 kHz passive piezo sounder |
| U3 | PAM8904EGPR | C510550 | 2× charge-pump piezo driver |
| C1 | 10 µF 25 V 0805 | C15850 | Bulk decoupling on sensor 3V3 |
| C2 | 100 nF 50 V 0603 | C14663 | Local decoupling on sensor 3V3 |
| C3 | 10 µF 25 V 0603 | C96446 | Driver input capacitor / filter shunt |
| C4 | 4.7 µF 16 V 0603 | C19666 | Driver boost reservoir |
| C5, C6 | 1 µF 50 V 0603 | C15849 | Charge-pump flying capacitors |
| R1 | 100 kΩ 0603 | C25803 | Pulls piezo `DIN` low during boot |
| R2, R3 | 4.7 kΩ 0603 | C23162 | I2C pull-ups (400 kHz) |
| F1 | Littelfuse 0805L020YR | C126816 | 0.2 A hold PTC fuse on 5 V piezo driver feed |
| FB1 | Vishay CRCW12061R00FKEAHP (1 Ω, 0.75 W) | C844653 | Series input filter / fault-limiting resistor |

## Files

- `kicad/` — KiCad 10 project, schematic, PCB layout, symbol library, and footprints
- `manufacturing/` — JLCPCB Gerbers (`xiao-carrier-r5-gerbers.zip`), BOMs, CPLs, and [ORDER.md](manufacturing/ORDER.md)
- `renders/` — Top and bottom board renders

## Safety Note

This is an open-source DIY hardware design. If you modify the board or power stage, rerun KiCad DRC and perform physical fault and thermal testing before deploying in a kitchen.
