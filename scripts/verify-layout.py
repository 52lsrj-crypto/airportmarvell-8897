#!/usr/bin/env python3
"""105-verify-hal-layout.py — post-build gate for the 2026-10-29 10:15 panic.

Checks, on the freshly built kext, that the object allocated for the HAL is at
least as large as the layout its own code walks:

  1. sizeof(Marvell8897) from DWARF,
  2. the immediate passed to operator new inside Marvell8897::create(),
  3. the displacement of the fSoftc.attached read in Marvell8897::attach().

(2) must equal (1), and (3) must be inside the object. On the panicking build
(2) was 6984 while (1)/(3) implied 9768 - a stale AirportMarvell.o.

Exit 0 = PASS, 1 = FAIL.
"""
import re
import subprocess
import sys

OSDIR = sys.argv[1] if len(sys.argv) > 1 else "Monterey"
BIN = ("build/Release/%s/"
       "AirportMarvell.kext/Contents/MacOS/AirportMarvell" % OSDIR)
DW = ("build/Release/%s/"
      "AirportMarvell.kext.dSYM/Contents/Resources/DWARF/AirportMarvell" % OSDIR)

CREATE = "__ZN11Marvell88976createEv"
ATTACH = "__ZN11Marvell88976attachEP11IOPCIDevice"


def run(*args):
    return subprocess.run(args, capture_output=True, text=True).stdout


def symbols():
    out = run("nm", "-n", DW)
    syms = {}
    for line in out.splitlines():
        p = line.split()
        if len(p) == 3 and p[1] in ("T", "t", "S", "s"):
            try:
                syms[p[2]] = int(p[0], 16)
            except ValueError:
                pass
    return syms


def disasm(start, stop):
    return run("objdump", "--arch-name=x86-64", "--disassemble",
               "--start-address=0x%x" % start,
               "--stop-address=0x%x" % stop, BIN)


def main():
    syms = symbols()
    if CREATE not in syms:
        print("FAIL: %s not in the binary - probe() was not switched to the factory"
              % CREATE)
        return 1

    dw = run("dwarfdump", "--name", "Marvell8897", DW)
    sizes = sorted({int(m, 16)
                    for m in re.findall(r"DW_AT_byte_size\t\(0x([0-9a-f]+)\)", dw)})
    if not sizes:
        print("FAIL: no DW_AT_byte_size for Marvell8897 in the dSYM")
        return 1
    print("sizeof(Marvell8897) in dSYM: %s" % ["0x%x" % s for s in sizes])
    if len(sizes) != 1:
        print("FAIL: more than one class size in the dSYM - ODR violation between "
              "translation units")
        return 1
    size = sizes[0]

    create_asm = disasm(syms[CREATE], syms[CREATE] + 0x120)
    # llvm-objdump prints immediates in hex, the Xcode 14 toolchain in decimal.
    imms = re.findall(r"movl\t\$(0x[0-9a-f]+|\d+), %edi", create_asm)
    if not imms:
        print("FAIL: no argument load before operator new in create()")
        print(create_asm)
        return 1
    alloc = int(imms[0], 0)
    print("operator new argument in create(): %d (0x%x)" % (alloc, alloc))

    attach_asm = disasm(syms[ATTACH], syms[ATTACH] + 0x120)
    # Clang can keep 'this' in different callee-saved registers (MAIN37 uses r12)
    # and can test the guard byte with either 'cmpb $0' or 'testb $1'.
    m = re.search(r"movq\s+%rdi, (%r(?:1[2-5]|bx))\s*\n"
                  r".*?(?:cmpb\s+\$0x?0|testb\s+\$0x1),\s*"
                  r"(0x[0-9a-f]+|\d+)\(\1\)", attach_asm, re.S)
    off = int(m.group(2), 0) if m else -1
    print("fSoftc.attached read in attach(): %s" % (("+%d" % off) if off >= 0 else
                                                    "not found in the first 0x120 bytes"))

    ok = True
    if alloc != size:
        print("FAIL: allocation %d != class size %d (delta %d B) - the allocating "
              "translation unit is stale" % (alloc, size, size - alloc))
        ok = False
    if off < 0:
        print("FAIL: could not locate the guard read; inspect attach() manually")
        ok = False
    elif off + 1 > size:
        print("FAIL: guard read at +%d is outside a %d-byte object" % (off, size))
        ok = False
    else:
        print("OK: guard read at +%d is inside the %d-byte object (%d bytes left)"
              % (off, size, size - off))

    print("PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
