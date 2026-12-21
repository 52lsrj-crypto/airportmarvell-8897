"""Verify the distribution archive against the fresh Release output."""
import plistlib
import re
import sys
from pathlib import Path
from zipfile import ZipFile

def check(ok, item):
    if not ok:
        raise SystemExit("Invalid package: " + item)

archive, version, marker = sys.argv[1:4]
osdir = sys.argv[4] if len(sys.argv) > 4 else "Monterey"
tag = sys.argv[5] if len(sys.argv) > 5 else "macOS12-Monterey"
profile = sys.argv[6] if len(sys.argv) > 6 else "legacy"
base = Path("build/Release") / osdir
bundle = "AirportMarvell.kext/Contents/"
binary = bundle + "MacOS/AirportMarvell"
info = bundle + "Info.plist"
files = {binary, info, "README.txt", "LICENSE", "THIRD_PARTY_NOTICES.md"}
check(re.fullmatch(r"_\d{8}-[0-9a-f]{9,40}", marker), "build marker")
check(Path(archive).name == f"AirportMarvell-88W8897-{tag}-{marker[1:9]}-V{version}-Release.zip", "filename")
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
    personalities = props["IOKitPersonalities"]
    card = personalities["Marvell88W8897"]
    check(card["IOPCIMatch"].split() == ["0x2b3811ab"] and card["CFBundleIdentifier"] == ident,
          "PCI match and identity")
    libs = props["OSBundleLibraries"]
    if profile == "skywalk":
        # macOS 14+: the controller is published through IOPCIEDeviceWrapper and
        # the Wi-Fi stack is IO80211Family + IOSkywalkFamily, not the Legacy one.
        check(sorted(personalities) == ["Marvell88W8897", "NetworkController"], "personalities")
        check(card["IOClass"] == "IOPCIEDeviceWrapper" and card["IOProviderClass"] == "IOPCIDevice",
              "wrapper personality")
        root = personalities["NetworkController"]
        check(root["IOClass"] == "AirportMarvell" and root["IOProviderClass"] == "IOPCIEDeviceWrapper"
              and root["IOResourceMatch"] == "IOBSD", "network controller personality")
        check("com.apple.iokit.IO80211Family" in libs and "com.apple.iokit.IOSkywalkFamily" in libs
              and "com.apple.iokit.IO80211FamilyLegacy" not in libs, "Skywalk dependencies")
    else:
        check(list(personalities) == ["Marvell88W8897"], "personalities")
        check(card["IOClass"] == "AirportMarvell", "controller personality")
        check("com.apple.iokit.IO80211FamilyLegacy" in libs
              and "com.apple.iokit.IO80211Family" not in libs, "Legacy dependencies")
    for symbol in (b"ItlIwn", b"ItlIwx", b"ItlIwm", b"AirportItlwm", b"com.zxystd.", b"ItlHalService", b"CTimeout", b"pci_intr_handle"):
        check(symbol not in data, "legacy symbol " + symbol.decode())
    check(data.count((Path(__file__).resolve().parents[1]/"firmware/pcie8897_uapsta.bin").read_bytes()) == 1, "firmware")
    check("com.apple.iokit.IOPCIFamily" in libs, "PCI dependency")
print("Verified", archive)
