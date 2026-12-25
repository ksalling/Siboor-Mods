# BOM — Siboor Voron Trident 350 AWD Lineux-Hotswap DockSlide v3 (300 mm Hat)

Complete Bill of Materials, extrusion cut list, enclosure panel sizes, printed parts table, and Klipper coordinate cheat sheet for adapting **`3dfiyMyLife/Lineux-Hotswap` Belt-Driven DockSlide v3** + **Voron Docks v14 (Standard Hotend)** to a **Siboor Voron Trident June 350 AWD** with a **300 mm hat**.

- **Main Frame & Door:** 100% stock Siboor Trident 350 AWD (`510 × 510 × 500 mm`, door frame at `Y = -23..-3 mm`) — **zero cutting or drilling required.**
- **AWD & Idler Clearance:** Front-left & front-right AWD CNC brackets (`X = ±189.66..±255.0 mm`, `Z = -160..-120 mm`) and NEMA 17 motors (`Z = -165..-72 mm`) are cleared by **+7.0 mm vertically** (rail posts/idlers end at `Z = -65.0 mm`) and **+7.16 mm / +9.20 mm laterally** (monolithic 10×20 mm drop-arms stay at `|X| ≤ 182.5 mm`, giving **+2.50 mm** clearance to the idlers at `±185.0 mm` and **+3.02 mm** to the 9 mm GT2 belts).
- **Max Tool Count:** **8 toolheads** @ **39.0 mm pitch** on the **345 mm** narrowed crossbar (`3.0 mm` dock-to-dock gap, `7.5 mm` shroud-to-shroud gap, `5.0 mm` end clearance to clamp flanges).
- **DockSlide Stroke:** **221.0 mm** (`Z_crossbar = -150..-130 mm` docked → `+71..+91 mm` stowed, clearing `5015_adapter` by `+57.1 mm` and `pug_top` by `+8.1 mm`, with `+75.0 mm` headroom under the 300 mm hat top frame).

> **Note:** Check exact panel tolerances against your chosen corner brackets/blind joints and foam tape thickness before cutting acrylic/ACM panels.

---

## 1. 300 mm Hat Frame, Internal Rail Posts, Crossbar & Panels

| Item | Qty | Specification / Cut Length | Notes |
|---|---:|---|---|
| 2020 T-slot extrusion | 4 | **300 mm** (**2× Ø5.5–6.0 mm** access holes `10 mm` from TOP end) | Vertical corner posts for 300 mm hat (`Z = 0..+300 mm`); drill the two outer walls at top for 4 mm hex key blind-joint access |
| 2020 T-slot extrusion | 4 | **470 mm** (both ends **M6-tapped**) | Top horizontal perimeter of 300 mm hat (`Z = +280..+300 mm`); Ø5.0 mm center bore tapped M6 |
| 2020 T-slot extrusion | 2 | **365 mm** | Internal DockSlide vertical rail posts (`X = ±235..±215, Y = 22..42, Z = -65..+300 mm`) |
| 2020 T-slot extrusion | 1 | **345 mm** (both ends **M6-tapped**) | Narrowed DockSlide dock crossbar (`X = -172.5..+172.5 mm`); Ø5.0 mm center bore tapped M6 |
| Blind-joint corner screw | 8 | **M6×16 low-profile BHCS or DIN 7984 low-profile SHCS** | Joins the 4 top `470 mm` M6-tapped extrusions to the 4 `300 mm` vertical posts (test-fit head width in your 2020 T-slot: DIN 7984 M6 is Ø10.0×4.0 mm, ISO 7380 M6 BHCS is Ø10.5×3.3 mm) |
| 2020 internal straight-line bar connector | 4–8 | Flush slide-in slot bar with set screws | Splices 300 mm hat verticals to stock Trident corner posts at `Z = 0` flush inside outer T-slots so panels sit flat without cutouts (4 min, 8 for 2 per corner) |
| Enclosure side panel (transparent) | 2 | **504 × 294 mm**, 3 mm acrylic/PC | Left & right 300 mm hat sides (verify inset with clips & foam tape) |
| Enclosure rear panel (opaque) | 1 | **484 × 294 mm**, 3 mm ACM/ABS | Rear 300 mm hat panel |
| Enclosure top panel (transparent) | 1 | **484 × 504 mm**, 3 mm acrylic/PC | Hat lid |
| Foam tape | ~4 m | 1 mm or 3 mm × 6 mm EPDM | Panel sealing around 300 mm hat perimeter |
| Front door extension (optional) | 1 | Custom tall door / removable hat front panel (**480 × 294 mm**) | Stock Siboor front ClickyClack door covers `Z = -485..-15 mm` |

---

## 2. DockSlide AWD Belt-Drive Motion & Fasteners

| Item | Qty | Specification | Where Used |
|---|---:|---|---|
| Linear rail + block | 2 | **MGN9C + 250 mm rail** | Mounted on inner faces (`X = ±215 mm`, `Z = -15..+235 mm`) — standard off-the-shelf length! |
| Stepper motor | 2 | **NEMA 17 42-40** (e.g. `LDO-42STH40-1684AC`) | Top stationary DockSlide drive motors (`Y = 47..87 mm`, `Z = 237.9..280.2 mm`) |
| GT2 drive pulley | 2 | **20T, 9 mm belt width, 5 mm bore (ID5)** | Motor shafts (`10 mm` belt pulley also works) |
| GT2 toothed idler | 2 | **20T, 9 mm belt width, 5 mm bore (ID5)** | Bottom idler forks (`dockslide_idler_awd_left/right`) |
| Timing belt | 1 | **Gates 2GT, 9 mm width, 2.0 m** (cut into 2× ~0.75 m lengths) | Left & right closed-loop vertical DockSlide runs (plenty of spare) |
| Endstop microswitch | 2 | KW11 / Omron D2F-style leverless or short-lever | Mounted on `dockslide_idler_awd_left/right` upper caps (`Z ≈ -21 mm`) |
| M3×5×4 brass heat-set insert | 2 | OD 5.0 mm × L 4.0 mm (Voron standard) | Upper belt clamp screw anchor in `dockslide_mount_awd_left/right` |
| M3×8 BHCS | 8 | Socket button head | NEMA 17 motor mounting (4 per motor) |
| M3×8 SHCS | 22–26 | Socket head cap | MGN9 rail-to-2020 mounting (~11 per 250 mm rail + spares) |
| M3×20 BHCS | 2 | Socket button head | Fixed belt clamp bolts in `dockslide_mount_awd_left/right` |
| M3×25 SHCS | 8 | Socket head cap | `dockslide_mount_awd_left/right` → MGN9C blocks (4 per side) |
| M3×40 SHCS | 2 | Socket head cap | Belt tensioner jack bolts (`[a]_belt_tensioner_x2`) |
| M2 or M2.5×10 SHCS | 4 | Self-tapping or matching switch holes | Endstop microswitches (2 per switch) |
| M3 hammerhead / spring T-nut | 22–26 | For 2020 T-slot | MGN9 rails on 365 mm posts |
| M5×10 BHCS | 28 | Socket button head | Idlers (6) + motor mounts (8) + crossbar sockets (4) + post frame clamps (10) |
| M5×20 BHCS | 2 | Socket button head | Idler pulley axles (2) |
| M5 spring/roll-in T-nut | 28 | For 2020 T-slot | Matches all 28× M5×10 BHCS mounting points above |
| M6×16 or M6×20 BHCS / DIN 7984 low-profile SHCS | 2 | Low-profile button/socket head | Crossbar M6-tapped end-bolts into `dockslide_mount_awd_left/right` (a single pack of **10× M6×16** covers both the 8× hat blind joints and 2× crossbar ends) |

---

## 3. Lineux Hotswap Voron Docks (Standard Hotend)

Per-dock quantities from `Lineux Hotswap BOM Beta r2.xlsx` (`Voron` sheet). The plated `.3mf` includes all **8 docks** arranged in 8 columns so you can delete unused columns in OrcaSlicer if building fewer.

| Item | Per Dock | **4 Tools** | **5 Tools** | **6 Tools** | **8 Tools (Max)** | Notes |
|---|---:|---:|---:|---:|---:|---|
| M3×5×4 brass heat-set insert | 3 | 12 | 15 | 18 | 24 | Voron standard OD 5 mm |
| M3 hex nut | 1 | 4 | 5 | 6 | 8 | DIN 934 |
| M3 flat washer | 2 | 8 | 10 | 12 | 16 | DIN 125 |
| M3×6 SHCS | 2 | 8 | 10 | 12 | 16 | |
| M3×8 SHCS | 3 | 12 | 15 | 18 | 24 | |
| M3×10 SHCS | 4 | 16 | 20 | 24 | 32 | |
| M3 roll-in / hammerhead T-nut | 4 | 16 | 20 | 24 | 32 | Mounts `dock_mount` & `nozzle_blocker_mount` to 345 mm crossbar |
| M3 OD5 × 35 mm threaded dowel pin | 1 | 4 | 5 | 6 | 8 | Spec: `5×35×M3` |
| 6 × 3 mm N52 neodymium magnet | 2 | 8 | 10 | 12 | 16 | Press-fit polarity matched |
| Silicone brush strip | 1 | 4 | 5 | 6 | 8 | Creality K1 silicone brush strip (1 strip cuts into 2–3 docks) |
| AA battery spring/contact terminal | 1 | 4 | 5 | 6 | 8 | Verify exact plate dimensions against CAD |

---

## 4. Reference: Toolheads & Required External Items (Not in DockSlide `.3mf`)

Per-toolhead quantities from `Lineux Hotswap BOM Beta r2.xlsx` (`Tool` sheet, based on V6 CHP / standard hotend):

| Item | Per Tool | **4 Tools** | **5 Tools** | **6 Tools** | **8 Tools** | Notes |
|---|---:|---:|---:|---:|---:|---|
| M3×5×4 brass heat-set insert | 9 | 36 | 45 | 54 | 72 | |
| M3×6 FHCS | 1 | 4 | 5 | 6 | 8 | |
| M3×8 set screw | 1 | 4 | 5 | 6 | 8 | |
| M3×8 SHCS | 2 | 8 | 10 | 12 | 16 | |
| M3×10 BHCS | 2 | 8 | 10 | 12 | 16 | |
| M3×12 BHCS | 2 | 8 | 10 | 12 | 16 | |
| M3×15/16 BHCS | 2 | 8 | 10 | 12 | 16 | |
| M3 cap nut (DIN 1587) | 1 | 4 | 5 | 6 | 8 | |
| M5 OD7 × 3 mm SS bushing | 3 | 12 | 15 | 18 | 24 | Kinematic coupling bushings |
| 6 × 3 mm N52 magnet | 3 | 12 | 15 | 18 | 24 | |
| 8 × 5 mm N52 magnet | 3 | 12 | 15 | 18 | 24 | |
| 5 mm steel/magnet ball | 1 | 4 | 5 | 6 | 8 | |
| M3 × 6 mm dowel pin | 1 | 4 | 5 | 6 | 8 | |
| 3010 axial fan (24 V) | 1 | 4 | 5 | 6 | 8 | Hotend heatsink fan |
| Connector set (JST-XH 4p M/F + Molex 1×2p M/F) | 1 | 4 | 5 | 6 | 8 | Or Molex 2×3p alternative |
| PTFE tube ID2 / OD4 mm | 1 | 4 | 5 | 6 | 8 | ~35–47 mm depending on hotend |
| Hotend (Rapido HF / V6 CHP / CHC Pro / Revo Voron / TZ V6 3.0) | 1 | 4 | 5 | 6 | 8 | Standard length matches `nozzle_blocker_mount.stl` |

**Additional Required System Items (not in BOM above):**
- **Power Supply (PSU):** Size total 24 V current for bed + simultaneous toolhead preheats (e.g., 8× 60–70 W hotends → ~480–560 W peak if heating all simultaneously; stagger preheats in BTC macros or add dedicated 24 V PSU).
- **MCU / Expansion PDB:** Each toolhead requires its own heater, thermistor, and hotend fan channel (plus 2× stepper drivers for the 2× DockSlide NEMA 17s!).
- **1× Bed Probe:** Stock Cartographer / BTT Eddy / Klicky mounted on the single shared carriage.
- **Nozzle Offset Calibrator:** `Tubby` or `Intai` (BOMs located in `inputs/Lineux-Hotswap/BOM/`).
- **Stock Lineux Hotswap Carriage:** Verify you have printed & sourced the stock `Lineux Hotswap Voron v37` carriage parts (`Lineux Hotswap BOM Beta r2.xlsx`, `Voron` sheet).

---

## 5. Printed Parts List (Included in `Siboor_Trident_350_AWD_DockSlide_300mmHat_ABS.3mf`)

**Voron / Lineux Recommended ABS/ASA Print Settings:** `0.20 mm` layer height, `0.40 mm` extrusion width, **4 walls**, **5 top / 5 bottom layers**, **40% gyroid infill**, **no supports**.

| Plate | Part File | Source | Qty | Color | Orientation |
|---:|---|---|---:|---|---|
| 1 | `dockslide_mount_awd_left.stl` | **AWD Remix** | 1 | Primary | Flat on front face (`Y=22`) |
| 1 | `dockslide_mount_awd_right.stl` | **AWD Remix** | 1 | Primary | Flat on front face (`Y=22`) |
| 1 | `dockslide_idler_awd_left.stl` | **AWD Remix** | 1 | Primary | Flat on front face (`Y=22`) |
| 1 | `dockslide_idler_awd_right.stl` | **AWD Remix** | 1 | Primary | Flat on front face (`Y=22`) |
| 1 | `dockslide_motor_mount_awd_left.stl` | **AWD Remix** | 1 | Primary | Flat on motor face (`Y=47`) |
| 1 | `dockslide_motor_mount_awd_right.stl` | **AWD Remix** | 1 | Primary | Flat on motor face (`Y=47`) |
| 1 | `rail_post_frame_clamp_left.stl` | **AWD Remix** | 1 | Primary | Flat on rear face |
| 1 | `rail_post_frame_clamp_right.stl` | **AWD Remix** | 1 | Primary | Flat on rear face |
| 1 | `rail_guard_x2.stl` | Stock `Lineux-Hotswap` | 2 | Primary | Flat on base |

> **44 parts total** (Plate 1: 10 parts, Plate 2: 24 parts, Plate 3: 10 parts). The 4× `hat_corner_joiner.stl` brackets were removed from Plate 1 in favor of flush internal 2020 straight-line bar connectors at `Z = 0`; `hat_corner_joiner` remains archived in `CAD/` and `STL/` if ever needed.
| 2 | `dock.stl` | Stock `Lineux-Hotswap` (`Voron`) | 8 | Primary | Flat on rear/bottom |
| 2 | `dock_mount.stl` | Stock `Lineux-Hotswap` (`Voron`) | 8 | Primary | Flat on base |
| 2 | `nozzle_blocker_mount.stl` | Stock `Lineux-Hotswap` (`Voron`) | 8 | Primary | Flat on side/base |
| 3 | `[a]_belt_tensioner_x2.stl` | Stock `Lineux-Hotswap` | 2 | Accent | Flat on side |
| 3 | `[a]_nozzle_blocker.stl` | Stock `Lineux-Hotswap` (`Voron`) | 8 | Accent | Flat on top |

---

## 6. Klipper / BTC Coordinate Cheat Sheet (8 Tools @ 39.0 mm Pitch)

- **DockSlide Deploy Position (Docked):** `Z_crossbar = -150..-130 mm` (`position_min = 0`)
- **DockSlide Park Position (Stowed):** `Z_crossbar = +71..+91 mm` (**`221.0 mm` stroke**; set `position_max = 221` after verifying `pug` clearance)
- **Dock Nozzle X Positions (relative to bed/frame X-centerline `X = 175.0 mm` on 350 mm bed):**

| Tool | Canonical X (mm) | Printer Bed X (mm, center=175) |
|---|---:|---:|
| T0 | `-138.80` | `36.20` |
| T1 | `-99.80` | `75.20` |
| T2 | `-60.80` | `114.20` |
| T3 | `-21.80` | `153.20` |
| T4 | `+17.20` | `192.20` |
| T5 | `+56.20` | `231.20` |
| T6 | `+95.20` | `270.20` |
| T7 | `+134.20` | `309.20` |

> Fine-tune exact `dock_x`, `dock_y`, and `dockslide` deploy Z on the machine using `inputs/Lineux-Hotswap/Helper Script/dock_locate_calibrate.py` and `Lineux Hotswap Tool Moves Generator Auto.html`.
