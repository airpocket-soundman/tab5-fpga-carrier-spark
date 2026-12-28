# Carrier board r5m

A 4-layer board, 125 × 78 mm, that connects the M5Stack Tab5 and the Tang Primer 20K Core.

| File | Contents |
|---|---|
| `tab5-fpga-carrier-r5m.epro2` | EasyEDA Pro project: schematic, board and libraries |
| `gerbers.zip` | Gerber and drill files |
| `jlc-bom.csv`, `jlc-cpl.csv` | Parts list and placement file for assembly. J3, the connector to the Tab5, is not included and is soldered by hand |

- Revision r5m has not been manufactured yet. The working unit is the previous revision, with the wiring of switch SW4 corrected by hand. Revision r5m includes a fix for the same switch.
- Before you power a new board, check the contacts of SW4 with a meter in each position.
- Do not run "update board from schematic" in EasyEDA Pro. The footprints of J2, J4, J5 and U3 would go back to older ones.
