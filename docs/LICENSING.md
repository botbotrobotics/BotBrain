<!-- LOGO -->
<p align="center">
  <a href="https://botbot.bot" target="_blank">
    <img src="images/brand/botbrain_logo.png" alt="BotBot" width="250">
  </a>
</p>

<h1 align="center">Licensing</h1>

<p align="center"><b>AGPL-3.0 for the software and documentation, CERN-OHL-S-2.0 for the hardware</b></p>

<p align="center">
  <img src="https://img.shields.io/badge/Software-AGPL--3.0-blue" alt="AGPL-3.0">
  <img src="https://img.shields.io/badge/Hardware-CERN--OHL--S--2.0-orange" alt="CERN-OHL-S-2.0">
</p>

This repository is released under **two licenses**, one for the software and
documentation and one for the hardware designs. Which license applies depends
on where a file lives in the tree.

| Part | Scope | License | Full text |
|------|-------|---------|-----------|
| **Software & documentation** | Everything **except** the hardware material below — e.g. `botbrain_ws/`, `frontend/`, `supabase/`, `docs/` and the README files outside `hardware/` | **AGPL-3.0-only** (GNU Affero General Public License v3.0) | [`LICENSE`](../LICENSE) |
| **Hardware** | Everything under [`hardware/`](../hardware/) — the BotBrain, G1, Go2 and Tita designs and their assembly documentation (guide, photos, diagrams) — plus the guide's translations in [`docs/i18n/hardware/`](i18n/hardware/) | **CERN-OHL-S-2.0** (CERN Open Hardware Licence v2 – Strongly Reciprocal) | [`hardware/LICENSE`](../hardware/LICENSE) |

`SPDX-License-Identifier: AGPL-3.0-only` for the software/documentation and
`SPDX-License-Identifier: CERN-OHL-S-2.0` for the hardware.

## Notes

- **Default license.** Unless a file is part of the hardware material above, it is covered by
  the AGPL-3.0-only license in [`LICENSE`](../LICENSE). GitHub detects this
  license at the repository root, so the repository is labeled **AGPL-3.0**;
  the hardware license is declared here and in `hardware/LICENSE`.
- **Code samples in documentation.** Source-code snippets embedded in the
  documentation follow the software license (AGPL-3.0-only), not a separate
  documentation license.
- **AGPL and the network clause.** If you modify the software and let users
  interact with your version over a network, the AGPL requires you to offer
  those users its complete corresponding source code.
  This is consistent with the project's dependency on
  [Ultralytics YOLO](https://github.com/ultralytics/ultralytics), which is also
  AGPL-3.0.
- **Hardware documentation.** CERN-OHL-S-2.0 counts the documentation needed to
  make a product as part of its "Source", so the assembly guide, photos and
  diagrams follow the hardware license together with the designs.
- **Third-party hardware material.** [`hardware/Tita/third_party/`](../hardware/Tita/third_party/)
  holds a schematic that is not BotBot's work. It keeps its own license
  (LGPL-3.0); see its `NOTICE.md`.
- **Strong reciprocity on hardware.** CERN-OHL-S-2.0 is *strongly* reciprocal:
  hardware that incorporates these designs must itself be made available under
  CERN-OHL-S-2.0, together with the complete source (design files) needed to
  build it.
- **Third-party components.** Code copied from other projects keeps its
  original license and notice — e.g.
  `botbrain_ws/src/bot_jetson_stats/bot_jetson_stats/utils.py`, from
  jetson-stats, under BSD-3-Clause. External dependencies (e.g. the Unitree SDK
  and other ROS 2 packages) also keep their own licenses. The licenses above
  apply to this project's own files.

© 2026 BotBot Robotics

---

<p align="center">Made with 💜 in Brazil</p>

<p align="right">
  <img src="images/brand/icon.png" width="110">
</p>
