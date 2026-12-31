# Hardware history

The public **Dr.Car v1.0** release uses board **V3.0** and firmware **v0.8**.
Earlier boards were developed under the upstream name OpenDIAG.
Use only the hardware in this repository for manufacturing.

| Board | Main changes |
|---|---|
| V2.0 | Redesigned as an 82 × 74 mm, four-layer, single-sided board for JLCPCB. Retained J1850 and VARIO, replaced MCP23017 with two 74HC595 shift registers, and added power monitoring and USB-C protection. |
| V2.1 | Improved routing, the USB differential pair, power traces, ground planes and fiducial placement. |
| V2.2 | Added the independent MCP2518FD controller for concurrent CAN1 with CAN FD, widened the battery power path and matched CAN differential-pair lengths. |
| V2.3 | Fixed the reverse-protection gate circuit, overlapping drills and vias in pads; adapted input protection for 24 V vehicles; moved the power button to GPIO14 for deep-sleep wake and CC1101 chip select to GPIO41. Separated plated and non-plated drill files. |
| V2.4 | Raised voltage ratings throughout the vehicle-connected circuitry for 24 V transients; changed the battery divider to ×16 and reversed J1850 mode polarity. |
| V2.5 | Added a discrete K-Line transmitter to support 5-baud initialization; changed CAN ESD protection to low-capacitance bidirectional devices; increased K-Line pull-up power rating and VARIO diode ratings; added thermal vias and removed dangling copper. |
| V2.6 | Moved seven vias away from solder pads, fitted low-capacitance BAV19W diodes at CAN0 positions D19/D26, and corrected assembly rotations for D22–D25. |
| V2.7 | Corrected 39 component rotations in the JLCPCB placement file and added supply regulation and bus clamping to protect the K-Line receiver U16. |
| V2.8 | Corrected placement-origin offsets for ESP32 module U3 and antenna socket J8; changed both U16 protection clamps to 36 V. |
| V2.9 | Changed R22 from 10 kΩ to 2.2 MΩ, reducing 24 V off-state current from approximately 1.4 mA to about 18 µA (calculated); added U16 decoupling capacitor C39 and RF chip-select pull-up R78. |
| V3.0 | Changed D8/D9 to the same part under LCSC number C85381, which has a verifiable assembly footprint; added TP13 (BOOT) and TP14 (EN), then moved both after review; added the Dr.Car name and designer silkscreen. |
| Public v1.0 | Repackaged V3.0 as Dr.Car. Renamed the main KiCad project files and corrected PCB metadata for R75 and R42. No electrical changes. |

The firmware pin mapping has remained unchanged since V2.6.
