# Licensing

This repository contains hardware and software under separate licenses, following the upstream OpenDIAG project.

| Content | License |
|---|---|
| Hardware design, KiCad files, schematics, BOMs, placement files, Gerbers, mechanical files and hardware renders: [hardware/](hardware/), [production/](production/) | **CERN-OHL-S-2.0** — [full text](hardware/LICENSE) |
| Firmware, libopendiag, firmware scripts, tests and prebuilt firmware: [firmware/](firmware/) | **GPL-3.0** — [full text](firmware/LICENSE) |
| Documentation | Root documentation and hardware documentation are available under CERN-OHL-S-2.0 and GPL-3.0, at your choice. Firmware-specific documentation follows GPL-3.0. |

The combined firmware is distributed under **GPL-3.0**, because it includes files marked GPL-3.0-only that originate from maximus64/opendiag-arduino.
Individual files retain their own notices, including GPL-3.0-or-later.
See [firmware/src/THIRD_PARTY.md](firmware/src/THIRD_PARTY.md) for upstream projects and per-file provenance.

Prebuilt firmware also contains ESP-IDF (Apache-2.0) and other third-party components, which remain under their respective licenses.
[firmware/LICENSES/](firmware/LICENSES/) contains additional license information.

## Upstream credits

- **OpenDIAG hardware:** [maximus64/opendiag-hardware](https://github.com/maximus64/opendiag-hardware), commit cbda164b290d27ed5aae2cbf50932c8d63feed39, CERN-OHL-S-2.0. See [hardware/NOTICE.md](hardware/NOTICE.md).
- **OpenDIAG Arduino:** [maximus64/opendiag-arduino](https://github.com/maximus64/opendiag-arduino), GPL-3.0-only.
- **OBD2 K-Line Reader:** [muki01/OBD2_K-line_Reader](https://github.com/muki01/OBD2_K-line_Reader), Copyright © 2023–2026 Muksin Muksin, GPL-3.0.
- **WiCAN:** [meatpiHQ/wican-fw](https://github.com/meatpiHQ/wican-fw), © MeatPi Electronics, GPL-3.0.
- **AndrOBD:** [fr3ts0n/AndrOBD](https://github.com/fr3ts0n/AndrOBD), © 2015–2026 fr3ts0n, GPL-3.0.

Designed by GUO ZHIQIU (郭知秋) & Grok Bot.

All content is provided without warranty, as described in the applicable licenses.
