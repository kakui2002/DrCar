# JLCPCB production package

[OpenDIAG_V3.0_cable_JLCPCB.zip](OpenDIAG_V3.0_cable_JLCPCB.zip)
is the unchanged V3.0 manufacturing bundle.
Its SHA-256 is listed in [../SHA256SUMS](../SHA256SUMS).

This outer bundle contains design sources, documentation and manufacturing files.
Extract it and upload the **inner** `OpenDIAG_V3.0_gerber_JLCPCB.zip` for PCB
fabrication. Alternatively, use the identical copy in
[../hardware/gerbers/](../hardware/gerbers/).

For assembly, upload `BOM_JLCPCB.csv` and `CPL_JLCPCB.csv` from
[../hardware/assembly/](../hardware/assembly/).
Use the CPL as supplied: some rotations and positions are corrected for JLCPCB.
Do not replace it with raw KiCad placement data.

Board: 4 layers, 1.6 mm, JLC04161H-7628, top-side assembly only.

If the archived KiCad copy inside this original bundle still contains stale
LCSC metadata for R75 or R42, use [../hardware/kicad/](../hardware/kicad/)
for editing. The BOM in both locations is correct.

License: [CERN-OHL-S-2.0](LICENSE). Attribution: [hardware notice](../hardware/NOTICE.md).
