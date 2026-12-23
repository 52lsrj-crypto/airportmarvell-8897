#!/usr/bin/env python3
"""Validate the exact CI kext bundle, not upstream's differently shaped release."""
import hashlib
import plistlib
import struct
import sys
import zipfile
from pathlib import Path


def require(ok, message):
    if not ok:
        raise ValueError(message)


def verify(archive, marker):
    with zipfile.ZipFile(archive) as z:
        require(z.testzip() is None, 'ZIP CRC failure')
        binary = 'AirportMarvell.kext/Contents/MacOS/AirportMarvell'
        info = 'AirportMarvell.kext/Contents/Info.plist'
        require({x.filename for x in z.infolist() if not x.is_dir()} == {binary, info}, 'unexpected ZIP contents')
        data = z.read(binary)
        props = plistlib.loads(z.read(info))
        require(len(data) >= 32, 'truncated Mach-O')
        magic, cpu, sub, kind, count, command_bytes, flags, reserved = struct.unpack_from('<8I', data)
        require(magic == 0xfeedfacf and cpu == 0x1000007 and kind == 11, 'not x86_64 MH_KEXT_BUNDLE')
        require(32 + command_bytes <= len(data), 'load commands out of bounds')
        pos = 32
        symbols = None
        for _ in range(count):
            require(pos + 8 <= 32 + command_bytes, 'truncated load command')
            cmd, size = struct.unpack_from('<II', data, pos)
            require(size >= 8 and pos + size <= 32 + command_bytes, 'invalid load command size')
            if cmd == 2:
                require(size >= 24, 'invalid LC_SYMTAB')
                symbols = struct.unpack_from('<4I', data, pos + 8)
            pos += size
        require(pos == 32 + command_bytes, 'load command count mismatch')
        if symbols is None:
            raise ValueError('no LC_SYMTAB')
        so, ns, st, ss = symbols
        require(so + ns * 16 <= len(data) and st + ss <= len(data), 'symbol table out of bounds')
        table = data[st:st + ss]
        names = set()
        for i in range(ns):
            index, typ, section, desc, value = struct.unpack_from('<IBBHQ', data, so + i * 16)
            require(index < ss, 'symbol name out of bounds')
            end = table.find(b'\0', index)
            require(end >= 0, 'unterminated symbol')
            if not typ & 0xe0 and typ & 0xe == 0xe:
                names.add(table[index:end])
        require(b'_kmod_info' in names, 'missing real _kmod_info')
        require(props['CFBundleExecutable'] == 'AirportMarvell', 'wrong executable')
        require(props['AirportMarvellBuild'] == marker and marker.encode() in data, 'build identity mismatch')
        require(props['OSBundleLibraries'].get('com.apple.driver.AppleACPIPlatform') == '6.1', 'missing ACPI dependency')
        require('com.apple.iokit.IOSkywalkFamily' in props['OSBundleLibraries'], 'missing Skywalk dependency')
        require(z.getinfo(binary).external_attr >> 16 & 0o111, 'binary not executable')
        require(b'serving scan with desired essid' not in data, 'per-tick log regression')
        print('PASS bundle/Mach-O/symbols/identity/dependencies/permissions')
        print('binary_md5=' + hashlib.md5(data).hexdigest())
        print('binary_sha256=' + hashlib.sha256(data).hexdigest())
        print('binary_bytes=' + str(len(data)))
    print('archive_sha256=' + hashlib.sha256(Path(archive).read_bytes()).hexdigest())


if __name__ == '__main__':
    try:
        verify(sys.argv[1], sys.argv[2])
    except (IndexError, OSError, ValueError, KeyError, struct.error, zipfile.BadZipFile) as exc:
        print('FAIL: ' + str(exc), file=sys.stderr)
        sys.exit(1)
