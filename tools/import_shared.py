"""Import only the Monterey ABI, OS shims, HAL contract and net80211."""
from pathlib import Path
import sys

source, dest = map(Path, sys.argv[1:])
names = (("ItlHalService", "MarvellHalService"), ("CTimeout", "AM8897Timeout"),
         ("pci_intr_handle", "AM8897PciInterrupt"), ("AirportItlwm", "AirportMarvell"))
for folder in ("include/Airport", "include/HAL", "itl80211"):
    for path in (source / folder).rglob("*"):
        if path.suffix not in (".hpp", ".h", ".c", ".cpp") or path.name.startswith("zutil"):
            continue
        if folder == "include/HAL" and path.name not in (
                "ItlDriverInfo.hpp", "ItlDriverController.hpp", "ItlHalService.cpp", "ItlHalService.hpp"):
            continue
        name = str(path.relative_to(source))
        data = path.read_bytes()
        for old, new in names:
            name = name.replace(old, new)
            data = data.replace(old.encode(), new.encode())
        out = dest / name
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_bytes(data)
