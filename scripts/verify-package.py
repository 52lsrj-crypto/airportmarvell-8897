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
bundle = "AirportItlwm.kext/Contents/"
binary = bundle + "MacOS/AirportItlwm"
info = bundle + "Info.plist"
files = {binary, info, "README.txt", "LICENSE", "THIRD_PARTY_NOTICES.md"}
check(re.fullmatch(r"_\d{8}-[0-9a-f]{9,40}", marker), "build marker")
check(Path(archive).name == f"AirportItlwm-88W8897-macOS12-Monterey-{marker[1:9]}-V{version}-Release.zip", "filename")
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
    check(props["AirportItlwmBuild"] == marker, "plist marker")
    check("0x2b3811ab" in props["IOKitPersonalities"]["itlwm"]["IOPCIMatch"].split(), "PCI ID")
    check("com.apple.iokit.IOPCIFamily" in props["OSBundleLibraries"], "PCI dependency")
print("Verified", archive)
