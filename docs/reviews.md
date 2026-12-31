# Design review summary

These are design reviews and automated checks. **Neither the board nor the firmware has been tested on manufactured hardware or in a vehicle.**

| Board | Result of independent review |
|---|---|
| V2.2 | Changes required: incorrect reverse-protection Zener diode, overlapping vias, vias in solder pads and insufficient 24 V input protection. Fixed in V2.3. |
| V2.3 | Changes required: further voltage-rating upgrades for 24 V operation. Addressed in V2.4. |
| V2.4 | Changes required: K-Line transmit timeout, CAN ESD capacitance, K-Line resistor power and high-side diode ratings. Addressed in V2.5. |
| V2.5 | Changes required: vias too close to pads and high capacitance on CAN0 diodes. Addressed in V2.6. |
| V2.6 | Passed at the time, including verification of the D22–D25 correction. **This approval was incomplete:** a later comparison with JLCPCB library data found 39 incorrect placement rotations. |
| V2.7 | Confirmed the 39 rotation corrections and U16 protection; found placement offsets for U3 and J8. Fixed in V2.8. |
| V2.8 | Passed two reviews. Non-blocking suggestions concerning 24 V off current, U16 decoupling and RF chip-select pull-up were implemented in V2.9. |
| V2.9 | Passed, including calculations for low-voltage cranking, reverse polarity, surges and off-state current. |
| V3.0 | Initially required changes: TP14 overlapped an R9 pad, and TP13 was too close to SW1. Both test pads were moved and resized. The corrected board passed an independent recheck and a separate firmware/hardware consistency review. |

## Final corrected V3.0

- ERC: 0 errors, 248 warnings.
- DRC: 0 errors, 0 unconnected items, 21 warnings.
- Schematic-to-PCB checks: 0 errors, with remaining warnings, mainly library naming differences.
- KiCad logs an annotation notice because some custom reference designators, such as `C_EN` and `R_DM`, are not purely numeric. References are unique.
- All 219 footprints are on the top layer. All 196 assembled components are listed for top-side assembly.
- TP13 and TP14 have separate solder-mask openings and are excluded from paste, BOM and CPL.
- Manufacturing files were re-exported from the source and compared with the delivered files.
- Firmware v0.8 built successfully and passed host unit tests, including sanitizer builds, according to the firmware development records.

## Non-blocking notes

- At the recorded review, a few strokes of the decorative silkscreen were slightly thinner than 0.15 mm, and the text crossed three tented vias. The rendered text remained legible.
- Some silkscreen DRC rules are disabled in the project; the final review measured the exported silkscreen directly.
- Eleven vias use a 0.20 mm drill. JLCPCB may charge extra for these.
- Keep the board clean: R22 is part of a high-resistance 2.2 MΩ circuit.

## Public release packaging change

The public KiCad PCB synchronizes R75 and R42 LCSC metadata with the schematic and BOM.
No copper, placement or electrical connections were changed for packaging.
The manufacturing BOM and CPL remain unchanged.
