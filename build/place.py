# nextpnr-ecp5 --pre-place script: puts every block RAM and multiplier on a fixed site.
#
# The design uses 187 of 208 block RAMs and 105 of 156 multipliers. When the placer chooses their sites, routing does
# not finish. pins.tsv holds one line per block: cell name, tab, site.
import os

HARD = ("DP16KD", "MULT18X18D")

cells = {str(name): cell for name, cell in ctx.cells}
table = {}
for line in open(os.environ["PINS"], encoding="utf-8"):
    line = line.rstrip("\r\n")
    if line and not line.startswith("#"):
        cell_name, site = line.split("\t")
        table[cell_name] = site

unknown = sorted(n for n in table if n not in cells)
missing = sorted(n for n, c in cells.items() if str(c.type) in HARD and n not in table)
if unknown or missing:
    for n in unknown[:20]:
        print("place.py: in the table, not in the design: " + n)
    for n in missing[:20]:
        print("place.py: in the design, not in the table: " + n)
    raise SystemExit("ERROR: pins.tsv does not fit this netlist (%d unknown, %d missing names). Yosys names the "
                     "cells; after a change, correct the names in pins.tsv." % (len(unknown), len(missing)))

for cell_name, site in table.items():
    cells[cell_name].setAttr("BEL", site)
print("place.py: %d block RAMs and multipliers placed" % len(table))
