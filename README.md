# Burrowing Robot (`v6.1`) — CAD & Manufacturing Files

Purely mechanical, hand-cranked granular burrowing robot built for UCL COMP0205 (*Mechatronics and Making*, Group 17). Driven by a single hand-crank input through a custom 3-gear (`3 × 13T`, `m = 2.0 mm`, `1:1:1`) spur drivetrain and two vertically stacked, mirrored Hoeken's four-bar linkages (`a = 9 mm`, `L = 18 mm`, `2.5a = 22.5 mm`) with passive folding paddles, a removable tail skeg, and flush external eccentric steering coin-dials.

- **Interactive 3D CAD (Browser Viewer):** https://a360.co/4acrTyc
- **MuJoCo Granular RFT Simulator:** https://github.com/HMAmmaar/mujoco_sand_sim

| Physical Prototype (`v6.1`) | Fusion 360 CAD (`v6.1`) |
|---|---|
| ![Assembled v6.1 Physical Prototype](photos/asm_final_assembly.jpg) | ![Assembled v6.1 CAD Hero View](renders/view_hero_iso.png) |

## Physical Testing & Design Evolution

### Bench-Test Stroke Sequence (Passive Folding Paddles)
![Four-frame bench-test stroke sequence](photos/v6_1_stroke_sequence.png)

### Internal Cutaway & Sand-Box Testing
| Internal Stacked Linkages & Gear Train | Sand-Box Testing (`v5.1` Prototype) |
|---|---|
| ![Internal Cutaway View](renders/view_internal_cutaway.png) | ![Sand-Box Testing](photos/iter_v51_sand.jpg) |

### Design Progression (`v1.0` → `v6.1`)
![Design Evolution v1.0 to v6.1](photos/iter_evolution_grid.png)

## Repository Contents

| Folder | Contents |
|---|---|
| `stl/` | All 25 `v6.1` 3D-printable STL parts (GitHub renders `.stl` interactively in 3D). |
| `print_plates/` | Ready-to-slice Bambu Lab `.3mf` plates (`Plate1_Mechanics.3mf`, `Plate2_Fairings.3mf`, and strengthened upgrade parts). |
| `laser_cut_dxf/` | Laser-cut DXF profiles for the `3 mm` clear acrylic base viewing window and inner window/channel covers. |
| `docs/` | Step-by-step `Burrowing_Robot_v6.1_Assembly_Manual.pdf` and A4/A3 engineering drawing packs. |
| `renders/` | High-resolution Fusion 360 isometric, cutaway, underside, and exploded views. |
| `photos/` | Real physical prototype, bench-test stroke sequence, and sand-box testing photos. |
| `fusion360_scripts/` | Parametric Autodesk Fusion 360 Python scripts (`v6_0_params.py`, `v6_0_fusion360_parts.py`, `v6_1_fusion360_parts.py`) and plate/DXF build scripts. |

## Key Specifications (`v6.1`)

- **Hull envelope:** `174.0 × 80.0 × 42.8 mm` (faceted arrowhead nose, split top/base fairing)
- **Assembled mass:** `~0.5 kg` (PLA prototype)
- **Linkage geometry:** Stacked mirrored Hoeken's four-bar (`1 : 2 : 2.5 : 2.5`, `a = 9 mm`, `L = 18 mm` straight / `21.9 mm` turning)
- **Drivetrain:** Custom `3 × 13T` (`m = 2.0 mm`, `1:1:1`) counter-rotating phased spur gears, single hand-crank input with stationary outer grip sleeve
- **Printing & clearances:** Bambu Lab FDM (`0.4 mm` nozzle, `0.16 mm` layer height, PLA — `100%` infill on gears/pinion/shaft/crank/grip sleeve, `15%` on fairings; `0.20 mm` radial pin clearance, `0.30 mm` axial gear clearance)
