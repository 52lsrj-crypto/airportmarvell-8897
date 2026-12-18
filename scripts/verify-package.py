"""Verify the Monterey distribution against the fresh Release output."""
import plistlib
import re
import sys
from pathlib import Path
from zipfile import ZipFile

def check(ok, item):
    if not ok:
        raise SystemExit("Invalid package: " + item)

archive, version, marker = sys.argv[1:]
base = Path("build/Release/Monterey")
bundle = "AirportMarvell.kext/Contents/"
binary = bundle + "MacOS/AirportMarvell"
info = bundle + "Info.plist"
files = {binary, info, "README.txt", "LICENSE", "THIRD_PARTY_NOTICES.md"}
check(re.fullmatch(r"_\d{8}-[0-9a-f]{9,40}", marker), "build marker")
check(Path(archive).name == f"AirportMarvell-88W8897-macOS12-Monterey-{marker[1:9]}-V{version}-Release.zip", "filename")
with ZipFile(archive) as z:
    names = [x.filename for x in z.infolist() if not x.is_dir()]
    check(len(names) == len(files) and set(names) == files, "contents")
    for name in files:
        check(z.read(name) == (base / name).read_bytes(), name)
    data = z.read(binary)
    check(data[:8] == bytes.fromhex("cffaedfe07000001"), "x86_64")
    check(z.getinfo(binary).external_attr >> 16 & 0o111, "permissions")
    check(marker.encode() in data and marker.encode() in z.read("README.txt"), "identity")
    check(b"/Users/" not in data, "local paths")
    props = plistlib.loads(z.read(info))
    check(props["CFBundleVersion"] == props["CFBundleShortVersionString"] == version, "version")
    check(props["AirportMarvellBuild"] == marker, "plist marker")
    ident = "com.xiufeng-dev.AirportMarvell"
    check(props["CFBundleIdentifier"] == ident and props["CFBundleExecutable"] == "AirportMarvell", "bundle")
    check(list(props["IOKitPersonalities"]) == ["Marvell88W8897"], "personalities")
    card = props["IOKitPersonalities"]["Marvell88W8897"]
    check(card["IOPCIMatch"].split() == ["0x2b3811ab"] and card["IOClass"] == "AirportMarvell"
          and card["CFBundleIdentifier"] == ident, "PCI match and identity")
    for symbol in (b"ItlIwn", b"ItlIwx", b"ItlIwm", b"AirportItlwm", b"com.zxystd.", b"ItlHalService", b"CTimeout", b"pci_intr_handle"):
        check(symbol not in data, "legacy symbol " + symbol.decode())
    check(data.count((Path(__file__).resolve().parents[1]/"firmware/pcie8897_uapsta.bin").read_bytes()) == 1, "firmware")
    check("com.apple.iokit.IOPCIFamily" in props["OSBundleLibraries"], "PCI dependency")
print("Verified", archive)
