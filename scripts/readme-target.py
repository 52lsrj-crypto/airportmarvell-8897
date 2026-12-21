#!/usr/bin/env python3
"""Write the per-target package README from scripts/README.in.

usage: mw-readme-template.py <README.in> <out> <version> <marker> <target> <os name> <darwin range>
"""
import sys

src, out, version, marker, target, osname, darwin = sys.argv[1:8]
text = open(src, encoding="utf-8").read()
text = text.replace("Marvell 88W8897 AirportMarvell V@VERSION@ · macOS Monterey 12 · x86_64",
                    "Marvell 88W8897 AirportMarvell V@VERSION@ · %s · x86_64" % osname)
text = text.replace("Build marker: @BUILD@",
                    "Build marker: @BUILD@\nTarget: %s\nUse only on Darwin %s" % (target, darwin))
text = text.replace("@VERSION@", version).replace("@BUILD@", marker)
note = {
    "AirportMarvell-Monterey": "Legacy IO80211Family front end, IO80211FamilyLegacy 600.0.",
    "AirportMarvell-Ventura": "Legacy IO80211Family front end, IO80211FamilyLegacy 600.0.",
    "AirportMarvell-Sonoma14.0": "IO80211Family 1.5.0 with IOSkywalkFamily, V2 front end.",
    "AirportMarvell-Sonoma14.4": "IO80211Family 1.5.0 with IOSkywalkFamily, V2 front end.",
    "AirportMarvell-Sequoia": "IO80211Family 1.5.0 with IOSkywalkFamily, WCL front end and "
                              "the ItlDma arena; the driver refuses to start below Darwin 24.2.",
    "AirportMarvell-Tahoe": "IO80211Family 1.5.0 with IOSkywalkFamily, WCL front end and "
                            "the ItlDma arena, against the macOS 26 ABI headers.",
}[target]
text = text.replace("Protocol and changes\n",
                    "Protocol and changes\n%s\n" % note, 1)
open(out, "w", encoding="utf-8").write(text)
print(out)
