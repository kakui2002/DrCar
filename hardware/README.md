# Dr.Car hardware — board V3.0

Open **[kicad/DrCar.kicad_pro](kicad/DrCar.kicad_pro)** with KiCad 9.

| Path | Contents |
|---|---|
| `kicad/` | Editable KiCad project, hierarchical schematic, PCB, project footprint library and two project-local 3D models |
| `schematic/` | Schematic PDF, 7 sheets |
| `assembly/` | JLCPCB BOM and placement (CPL), orientation and origin-offset records |
| `gerbers/` | Gerber and separate plated/non-plated drill files; upload the ZIP for PCB fabrication |
| `mechanical/` | Board STEP model and outline DXF, for designing a 3D-printed enclosure |
| `renders/` | Top, bottom, silkscreen and test-point renders |

The main KiCad project files were renamed to `DrCar`, and the corresponding
schematic instance references and project metadata were updated.
Schematic subsheets (`power.kicad_sch`, `mcu.kicad_sch`, etc.) and the
`OpenDIAG.pretty` footprint library retain their names to preserve existing
references. Manufacturing files retain their original internal filenames and
bytes so that they match the reviewed production package.

Compared with that production package, the staged PCB corrects two LCSC
metadata fields to match the schematic and BOM:
**R75: C25744 → C25741** and **R42: C25792 → C8329**.
Copper, placement and all other PCB data are unchanged.

The project library contains the custom test-point footprint.
Other symbols and footprints are embedded in the schematic and PCB.
Standard 3D models are provided by KiCad itself.

See [LICENSE](LICENSE) and [NOTICE.md](NOTICE.md).
