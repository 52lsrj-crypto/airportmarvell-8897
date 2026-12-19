// SPDX-License-Identifier: GPL-2.0-only
// macOS PCI power management copyright (c) 2026 Xiufeng-dev

#include "Internal.hpp"

/*
 * Config-space offsets used by the survey (no dependency on SDK spellings).
 * The names match the ones mwPciPmCap() already uses further down, and there is
 * exactly one definition of each.
 */

static UInt8
mwPciExpCapOffset(IOPCIDevice *dev)
{
    if (dev == NULL)
        return 0;
    /*
     * The casts are not cosmetic: IOPCIDevice declares both a UInt8 (standard
     * config space) and an IOByteCount (extended) overload of every accessor,
     * and an unsigned-int argument would be ambiguous between them.
     */
    if ((dev->configRead16((UInt8)MW_PCI_STATUS_REG) & 0x0010) == 0)
        return 0;
    UInt8 off = (UInt8)(dev->configRead8((UInt8)MW_PCI_CAP_PTR) & 0xFCu);
    for (UInt32 i = 0; i < 48 && off >= 0x40; i++) {
        const UInt8 id = dev->configRead8(off);
        if (id == 0x10)                 /* PCI_CAP_ID_EXP */
            return off;
        off = (UInt8)(dev->configRead8((UInt8)(off + 1u)) & 0xFCu);
    }
    return 0;
}

/*
 * Extended-capability walk. IOPCIDevice only exposes the first 256 bytes
 * through the UInt8 overloads; the IOByteCount overloads forward to
 * extendedConfigRead32() and reach the rest (this is the only way to see the
 * L1SS control word). A platform that cannot serve extended config returns 0
 * or all-ones, which is treated as "capability absent" rather than guessed at.
 */
static UInt32
mwPciExtCapOffset(IOPCIDevice *dev, UInt16 id)
{
    if (dev == NULL)
        return 0;
    /*
     * extendedConfigRead32() is the only accessor that reaches past 0xFF:
     * configRead32(UInt8) is the standard-space accessor. Calling the
     * extended one by name avoids the overload resolution trap between the
     * UInt8 and IOByteCount forms of configRead32().
     */
    UInt32 off = 0x100;
    UInt32 hdr = dev->extendedConfigRead32((IOByteCount)off);
    for (UInt32 i = 0; i < 32; i++) {
        if (hdr == 0 || hdr == 0xFFFFFFFFu)
            return 0;
        if ((hdr & 0xFFFFu) == id)
            return off;
        off = (hdr >> 20) & 0xFFCu;
        if (off < 0x100)
            return 0;
        hdr = dev->extendedConfigRead32((IOByteCount)off);
    }
    return 0;
}

void
Marvell8897::mwAspmSurvey(const char *why)
{
    if (fSoftc.aspmSurveyOff != 0 || fSoftc.dev == NULL)
        return;
    fSoftc.aspmSurveyN++;

    /*
     * The card, then up to two upstream PCI devices. That covers the pair the
     * mwifiex D3cold quirk has to power-cycle together (card + bridge); more
     * levels would only repeat the root port.
     */
    IOPCIDevice *nodes[3];
    UInt32 nodeN = 0;
    nodes[nodeN++] = fSoftc.dev;
    IORegistryEntry *p = fSoftc.dev->getParentEntry(gIOServicePlane);
    while (p != NULL && nodeN < 3) {
        if (OSDynamicCast(IOPCIDevice, p) != NULL)
            nodes[nodeN++] = (IOPCIDevice *)p;
        p = p->getParentEntry(gIOServicePlane);
    }

    UInt32 vLnkCap[3] = {0, 0, 0}, vLnkSta[3] = {0, 0, 0};
    UInt32 vDevCap2[3] = {0, 0, 0}, vL1ssCap[3] = {0, 0, 0};
    UInt32 vL1ssCtl[3] = {0, 0, 0}, vL1ssOn[3] = {0, 0, 0};
    UInt16 vLnkCtl[3] = {0, 0, 0}, vLnkCtl2[3] = {0, 0, 0};

    for (UInt32 n = 0; n < nodeN; n++) {
        IOPCIDevice *d = nodes[n];
        const UInt8 cap = mwPciExpCapOffset(d);
        UInt32 lnkCap = 0, lnkSta = 0, devCap2 = 0;
        UInt16 lnkCtl = 0, lnkCtl2 = 0;
        if (cap != 0 && cap <= 0xE0u) {  /* keep every read inside 0..0xFF */
            lnkCap  = d->configRead32((UInt8)(cap + 0x0Cu));
            lnkCtl  = d->configRead16((UInt8)(cap + 0x10u));
            lnkSta  = d->configRead16((UInt8)(cap + 0x12u));
            lnkCtl2 = d->configRead16((UInt8)(cap + 0x20u));
            devCap2 = d->configRead32((UInt8)(cap + 0x24u));
        }
        const UInt32 l1ssOff = mwPciExtCapOffset(d, 0x001Eu);
        UInt32 l1ssCap = 0xFFFFFFFFu, l1ssCtl = 0xFFFFFFFFu;
        if (l1ssOff != 0) {
            l1ssCap = d->extendedConfigRead32((IOByteCount)(l1ssOff + 0x04u));
            l1ssCtl = d->extendedConfigRead32((IOByteCount)(l1ssOff + 0x08u));
        }
        vLnkCap[n] = lnkCap; vLnkSta[n] = lnkSta; vDevCap2[n] = devCap2;
        vLnkCtl[n] = lnkCtl; vLnkCtl2[n] = lnkCtl2;
        vL1ssCap[n] = l1ssCap; vL1ssCtl[n] = l1ssCtl;
        vL1ssOn[n] = (l1ssOff != 0) ? 1u : 0u;
        if (n == 0) {
            fSoftc.aspmDevLnkCap  = lnkCap;
            fSoftc.aspmDevLnkCtl  = lnkCtl;
            fSoftc.aspmDevLnkSta  = lnkSta;
            fSoftc.aspmDevLnkCtl2 = lnkCtl2;
            fSoftc.aspmDevCap2    = devCap2;
            fSoftc.aspmL1ssCap    = l1ssCap;
            fSoftc.aspmL1ssCtl    = l1ssCtl;
        } else if (n == 1) {
            fSoftc.aspmParentLnkCtl  = lnkCtl;
            fSoftc.aspmParentL1ssCtl = l1ssCtl;
        }
    }
    /*
     * Only the four values that decide the mechanism take part in the hash; the
     * rest (link status, DevCap2) are informational and change on their own.
     */
    const UInt32 hash = vLnkCtl[0]
                      ^ (vL1ssCtl[0] * 31u)
                      ^ (vL1ssOn[0] * 131u)
                      ^ ((UInt32)vLnkCtl[1] << 16)
                      ^ (vL1ssCtl[1] * 7u)
                      ^ (vL1ssOn[1] * 8191u);
    if (hash == fSoftc.aspmLastHash && fSoftc.aspmSurveyN > 1)
        return;                         /* steady state: ioreg already has it */
    fSoftc.aspmLastHash = hash;

    for (UInt32 n = 0; n < nodeN; n++) {
        /*
         * aspm= is Link Control bits 1:0 (0 = disabled, 1 = L0s, 2 = L1,
         * 3 = L0s|L1); l1ss= says whether the L1 substates capability exists at
         * all, ctl is its control word (bit0 PCIPM-L1.2, bit1 ASPM-L1.1,
         * bit2 ASPM-L1.2).
         */
        MWLOG("aspm: %s node%u %s lnkcap=0x%08x lnkctl=0x%04x aspm=%u "
              "lnksta=0x%04x lnkctl2=0x%04x devcap2=0x%08x l1ss=%s "
              "cap=0x%08x ctl=0x%08x",
              (why != NULL) ? why : "?", (unsigned)n,
              (n == 0) ? "wifi" : "parent", vLnkCap[n], (unsigned)vLnkCtl[n],
              (unsigned)(vLnkCtl[n] & 0x3u), (unsigned)vLnkSta[n],
              (unsigned)vLnkCtl2[n], vDevCap2[n], vL1ssOn[n] ? "yes" : "no",
              vL1ssCap[n], vL1ssCtl[n]);
    }
    mwTrace("aspm survey");
}

/*
 * System sleep, upstream order (mwifiex pcie.c mwifiex_pcie_suspend/resume).
 *
 * Upstream masks the host interrupt in _suspend and re-enables it in _resume;
 * that alone is enough there because Linux keeps the device powered in D3hot.
 * On this platform the rail is cut while asleep (hibernatemode=25 works, and
 * the DSDT's PRWF really switches the pins), so resume finds a boot ROM with no
 * firmware: SCRATCH_3 is no longer the ready cookie, the BAR is back to 0 and
 * the RX/TX rings are gone. Resume therefore re-runs the bring-up sequence:
 * restore the BAR if enumeration lost it, re-map, re-download the firmware,
 * re-issue MAC_CONTROL and re-publish the ring pointers. Without this the
 * interface comes back up and then never receives a frame.
 */
void
Marvell8897::hwSuspendPrep()
{

    if (fSoftc.hsOn && fSoftc.hsSuspendOn && !fSoftc.resumeReinit)
        (void)mwHsEnable();

    // Keep the former suspend budget (20 x 10 ms), also cancel queued work.
    if (!mwQuiesceCommands(200))
        MWLOG("pm: HostCmd still retiring at suspend deadline");
    hwWrite(MW8897_HOST_INT_MASK, 0);
    /* Bus mastering off: no firmware DMA may cross the image. The BAR stays
     * programmed; the resume path re-enables both switches. */
    fSoftc.dev->setBusMasterEnable(false);
    fSoftc.dev->setMemoryEnable(false);
    MWLOG("pm: suspend prep (int mask 0, bus master off, inflight=%u rxWr=0x%x txWr=0x%x)",
          (unsigned)fSoftc.cmdInFlight, fSoftc.rxWr, fSoftc.txWr);
}

bool
Marvell8897::hwResumeInit()
{

    fSoftc.resumeAtMs = (UInt32)mwAbsMs();
    fSoftc.resumeTries = 0;
    fSoftc.resumeReinit = 1;
    MWLOG("pm: resume queued for the service thread (grace 5 s)");
    return true;
}

static bool
mwPhysRead32(UInt64 pa, UInt32 *out)
{
    IOMemoryDescriptor *md = IOMemoryDescriptor::withPhysicalAddress(
        (IOPhysicalAddress)(pa & ~0xFFFull), 0x1000, kIODirectionNone);
    if (md == NULL)
        return false;
    bool ok = false;
    IOMemoryMap *m = md->map();
    if (m != NULL) {
        *out = *(volatile UInt32 *)((UInt8 *)m->getVirtualAddress() +
                                    (pa & 0xFFFull));
        ok = true;
        m->release();
    }
    md->release();
    return ok;
}

static bool
mwPhysWrite32(UInt64 pa, UInt32 val)
{
    IOMemoryDescriptor *md = IOMemoryDescriptor::withPhysicalAddress(
        (IOPhysicalAddress)(pa & ~0xFFFull), 0x1000, kIODirectionNone);
    if (md == NULL)
        return false;
    bool ok = false;
    IOMemoryMap *m = md->map();
    if (m != NULL) {
        *(volatile UInt32 *)((UInt8 *)m->getVirtualAddress() + (pa & 0xFFFull)) = val;
        ok = true;
        m->release();
    }
    md->release();
    return ok;
}

/*
 * Read SBRG and the two rail pins, validate pad ownership/mode and only then
 * arm the write path. Read-only: the probe itself never writes.
 */
bool
Marvell8897::mwGpioProbe()
{
    /* SBRG is the 32-bit field at PNVA + 0x74; PNVA begins at 0x8BEC4018. */
    UInt32 sbrg = 0;
    if (!mwPhysRead32(0x8BEC4018ull + 0x74ull, &sbrg)) {
        MWLOG("gpio: PNVA unreadable, rail path disabled");
        return false;
    }
    fSoftc.gpioSbrg = sbrg;
    const bool plausible = (sbrg >= 0xFD000000u && sbrg < 0xFDC00000u &&
                            (sbrg & 0xFFFu) == 0);
    /* GPCL[2] = {0x00AE0000, 0x18, 0x0400, ...}: the page SGOV writes. */
    const UInt32 com  = sbrg + 0x00AE0000u;
    const UInt32 page = sbrg + 0x00AE0400u;
    UInt32 p12 = 0, p15 = 0, p12b = 0, p15b = 0;
    bool r12 = mwPhysRead32((UInt64)page + 0x12u * 8u, &p12);
    if (r12)
        r12 = mwPhysRead32((UInt64)page + 0x12u * 8u, &p12b);
    bool r15 = mwPhysRead32((UInt64)page + 0x15u * 8u, &p15);
    if (r15)
        r15 = mwPhysRead32((UInt64)page + 0x15u * 8u, &p15b);
    fSoftc.gpioP12 = p12;
    fSoftc.gpioP15 = p15;

    UInt32 own = 0, hostsw = 0, lock = 0, locktx = 0;
    const bool ro = mwPhysRead32((UInt64)com + 0x020u + (0x12u / 8u) * 4u, &own);
    const bool rh = mwPhysRead32((UInt64)com + 0x0D0u, &hostsw);
    const bool rl = mwPhysRead32((UInt64)com + 0x0A0u, &lock) &&
                    mwPhysRead32((UInt64)com + 0x0A4u, &locktx);
    UInt32 canary = 0;
    const bool rc = mwPhysRead32((UInt64)sbrg + 0x01000000ull, &canary);

    const UInt32 mode12 = (p12 >> 10) & 0xFu, mode15 = (p15 >> 10) & 0xFu;
    const UInt32 txdis12 = (p12 >> 8) & 1u, txdis15 = (p15 >> 8) & 1u;
    const UInt32 rxdis12 = (p12 >> 9) & 1u, rxdis15 = (p15 >> 9) & 1u;
    const UInt32 own12 = (own >> ((0x12u % 8u) * 4u)) & 0xFu;
    const UInt32 own15 = (own >> ((0x15u % 8u) * 4u)) & 0xFu;
    const UInt32 hs12 = (hostsw >> 0x12u) & 1u;
    const UInt32 hs15 = (hostsw >> 0x15u) & 1u;
    const UInt32 lkt12 = (locktx >> 0x12u) & 1u, lkt15 = (locktx >> 0x15u) & 1u;

    char reason[160];
    reason[0] = '\0';
    if (!plausible) {
        snprintf(reason, sizeof(reason), "SBRG outside the PCH window");
    } else if (!r12 || !r15 || !ro || !rh || !rl || !rc) {
        snprintf(reason, sizeof(reason), "one or more registers unreadable");
    } else if (canary != 0xFFFFFFFFu) {
        snprintf(reason, sizeof(reason), "canary is 0x%08x, not 0xffffffff",
                 canary);
    } else if (p12 != p12b || p15 != p15b) {
        snprintf(reason, sizeof(reason), "pad registers are not stable");
    } else if (mode12 != 0u || mode15 != 0u) {
        snprintf(reason, sizeof(reason), "pad mode %u/%u is not GPIO",
                 (unsigned)mode12, (unsigned)mode15);
    } else if (txdis12 != 0u || txdis15 != 0u) {
        snprintf(reason, sizeof(reason), "TX output disabled (%u/%u)",
                 (unsigned)txdis12, (unsigned)txdis15);
    } else if (own12 != 0u || own15 != 0u) {
        snprintf(reason, sizeof(reason), "PAD_OWN %u/%u is not host GPIO",
                 (unsigned)own12, (unsigned)own15);
    } else if (hs12 != 0u || hs15 != 0u) {
        snprintf(reason, sizeof(reason), "HOSTSW_OWN held by a host driver (%u/%u)",
                 (unsigned)hs12, (unsigned)hs15);
    } else if (lkt12 != 0u || lkt15 != 0u) {
        snprintf(reason, sizeof(reason), "PADCFGLOCKTX set (%u/%u)",
                 (unsigned)lkt12, (unsigned)lkt15);
    }
    fSoftc.gpioOk = (reason[0] == '\0') ? 1u : 0u;

    MWLOG("gpio: sbrg=0x%08x %s page=0x%08x p12=0x%08x p15=0x%08x "
          "mode=%u/%u txdis=%u/%u rxdis=%u/%u",
          sbrg, plausible ? "in-window" : "REJECTED", page, p12, p15,
          (unsigned)mode12, (unsigned)mode15, (unsigned)txdis12,
          (unsigned)txdis15, (unsigned)rxdis12, (unsigned)rxdis15);
    MWLOG("gpio: own=%08x hostsw=%08x lock=%08x/%08x txlock=%u/%u -> %s",
          own, hostsw, lock, locktx, (unsigned)lkt12, (unsigned)lkt15,
          fSoftc.gpioOk ? "armed" : "writes disabled");
    if (!fSoftc.gpioOk)
        MWLOG("gpio: reason: %s", reason);

    /*
     * Read-only page dump, kept for the record: ten dwords spanning the SGOV
     * entry of each pin. The 10-dword window shows the neighbouring pad
     * configs and the per-pin index dword, which is what made the
     * "PADCFG0 is at community+pin*8" assumption visibly wrong.
     */
    for (UInt32 k = 0; k < 2; k++) {
        const UInt32 pin = (k == 0) ? 0x0012u : 0x0015u;
        UInt32 w[10];
        for (UInt32 j = 0; j < 10; j++) {
            w[j] = 0xDEADBEEFu;
            (void)mwPhysRead32((UInt64)page + (UInt64)pin * 8ull - 0x10ull +
                               (UInt64)j * 4ull, &w[j]);
        }
        MWLOG("gpio: pin 0x020000%02x sgov %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x",
              pin, w[0], w[1], w[2], w[3], w[4], w[5], w[6], w[7], w[8], w[9]);

        char buf[160];
        snprintf(buf, sizeof(buf),
                 "%08x %08x %08x %08x %08x %08x %08x %08x %08x %08x",
                 w[0], w[1], w[2], w[3], w[4], w[5], w[6], w[7], w[8], w[9]);
        fSoftc.dev->setProperty((k == 0) ? "mw8897.gpio.sgov12"
                                         : "mw8897.gpio.sgov15", buf);
        UInt32 cfg1 = 0;
        (void)mwPhysRead32((UInt64)page + (UInt64)pin * 8ull + 4ull, &cfg1);
        snprintf(buf, sizeof(buf), "%08x %08x", (k == 0) ? p12 : p15, cfg1);
        fSoftc.dev->setProperty((k == 0) ? "mw8897.gpio.pad12"
                                         : "mw8897.gpio.pad15", buf);
    }
    {
        char buf[160];
        snprintf(buf, sizeof(buf), "%08x", own);
        fSoftc.dev->setProperty("mw8897.gpio.own", buf);
        snprintf(buf, sizeof(buf), "%08x", hostsw);
        fSoftc.dev->setProperty("mw8897.gpio.hostsw", buf);
        snprintf(buf, sizeof(buf), "%08x %08x", lock, locktx);
        fSoftc.dev->setProperty("mw8897.gpio.lock", buf);
        snprintf(buf, sizeof(buf), "%08x", canary);
        fSoftc.dev->setProperty("mw8897.gpio.canary", buf);
        fSoftc.dev->setProperty("mw8897.gpio.reason",
                                fSoftc.gpioOk ? "pads drivable" : reason);
    }
    return fSoftc.gpioOk != 0;
}

/*
 * One rail pin, bit 0 (the TX/RX page SGOV uses: bit0 is the output latch).
 * Refuses to act unless the probe armed the path.
 */
bool
Marvell8897::mwGpioSet(UInt32 pin, UInt32 v)
{
    if (!fSoftc.gpioOk)
        return false;
    const UInt64 addr = (UInt64)fSoftc.gpioSbrg + 0x00AE0400ull +
                        (UInt64)(pin & 0xFFFFu) * 8ull;
    UInt32 cur = 0;
    if (!mwPhysRead32(addr, &cur))
        return false;
    const UInt32 next = (v != 0) ? (cur | 1u) : (cur & ~1u);
    if (next == cur)
        return true;
    return mwPhysWrite32(addr, next);
}

bool
Marvell8897::mwGpioRailCycle()
{
    if (!fSoftc.gpioOk) {
        MWLOG("gpio: rail cycle refused (probe not validated)");
        return false;
    }
    const UInt32 bar2 = fSoftc.dev->configRead32(kIOPCIConfigBaseAddress2);
    const UInt16 cmd  = fSoftc.dev->configRead16(kIOPCIConfigCommand);

    (void)mwGpioSet(0x02000012u, 0); IOSleep(150);
    (void)mwGpioSet(0x02000015u, 0); IOSleep(100);
    MWLOG("gpio: rail DOWN (p15=0x%08x p12=0x%08x bar2=0x%08x cmd=0x%04x)",
          fSoftc.gpioP15, fSoftc.gpioP12, bar2, cmd);
    IOSleep(300);

    (void)mwGpioSet(0x02000012u, 1); IOSleep(150);
    (void)mwGpioSet(0x02000015u, 1); IOSleep(100);

    fSoftc.dev->configWrite32(kIOPCIConfigBaseAddress2, bar2);
    fSoftc.dev->setMemoryEnable(true);
    fSoftc.dev->setBusMasterEnable(true);
    IOSleep(100);

    if (fSoftc.bar2Map != NULL) {
        fSoftc.bar2Map->release();
        fSoftc.bar2Map = NULL;
    }
    fSoftc.bar2Map = fSoftc.dev->mapDeviceMemoryWithRegister(kIOPCIConfigBaseAddress2);
    if (fSoftc.bar2Map == NULL) {
        MWLOG("gpio: rail up but BAR2 re-map FAILED - reboot required");
        fSoftc.regs = NULL;
        return false;
    }
    fSoftc.regs   = (volatile UInt32 *)fSoftc.bar2Map->getVirtualAddress();
    fSoftc.regLen = fSoftc.bar2Map->getLength();

    fSoftc.gpioCycles++;
    const UInt32 sc3 = hwRead(MW8897_SCRATCH_3);
    MWLOG("gpio: rail UP, scratch3=0x%08x (0xfedcba00 = the old firmware survived)",
          sc3);
    return (sc3 != 0xFEDCBA00u);
}

/*
 * Raw rail-pin write for the boot test: unlike mwGpioSet() it does not require
 * gpioOk, because the test reconfigures the pads itself. Bit 0 of the SGOV
 * dword is the TX latch; the read-back is part of the primitive.
 */
bool
Marvell8897::mwGpioBitRaw(UInt32 pin, UInt32 v)
{
    const UInt64 addr = (UInt64)fSoftc.gpioSbrg + 0x00AE0400ull +
                        (UInt64)(pin & 0xFFFFu) * 8ull;
    UInt32 cur = 0, rb = 0;
    if (!mwPhysRead32(addr, &cur))
        return false;
    const UInt32 next = (v != 0) ? (cur | 1u) : (cur & ~1u);
    if (next != cur && !mwPhysWrite32(addr, next))
        return false;
    if (!mwPhysRead32(addr, &rb))
        return false;
    return (rb & 1u) == (v & 1u);
}

bool
Marvell8897::mwGpioRailTest()
{
    if (fSoftc.dev == NULL || fSoftc.regs == NULL || fSoftc.gpioSbrg == 0)
        return false;

    const UInt32 com  = fSoftc.gpioSbrg + 0x00AE0000u;
    const UInt32 page = fSoftc.gpioSbrg + 0x00AE0400u;
    UInt32 sbrg = 0, canary = 0, own = 0, hostsw = 0, lock = 0, locktx = 0;
    UInt32 cfg12 = 0, cfg15 = 0, cfg12b = 0, cfg15b = 0;

    if (!mwPhysRead32(0x8BEC4018ull + 0x74ull, &sbrg) ||
        sbrg != fSoftc.gpioSbrg ||
        sbrg < 0xFD000000u || sbrg >= 0xFDC00000u ||
        (sbrg & 0xFFFu) != 0) {
        MWLOG("rail: refused, SBRG check failed");
        return false;
    }
    if (!mwPhysRead32((UInt64)sbrg + 0x01000000ull, &canary) ||
        canary != 0xFFFFFFFFu ||
        !mwPhysRead32((UInt64)com + 0x028u, &own) ||
        !mwPhysRead32((UInt64)com + 0x0D0u, &hostsw) ||
        !mwPhysRead32((UInt64)com + 0x0A0u, &lock) ||
        !mwPhysRead32((UInt64)com + 0x0A4u, &locktx) ||
        !mwPhysRead32((UInt64)page + 0x12u * 8u, &cfg12) ||
        !mwPhysRead32((UInt64)page + 0x15u * 8u, &cfg15) ||
        !mwPhysRead32((UInt64)page + 0x12u * 8u, &cfg12b) ||
        !mwPhysRead32((UInt64)page + 0x15u * 8u, &cfg15b)) {
        MWLOG("rail: refused, register read failed");
        return false;
    }
    const UInt32 own12 = (own >> ((0x12u % 8u) * 4u)) & 0xFu;
    const UInt32 own15 = (own >> ((0x15u % 8u) * 4u)) & 0xFu;
    const UInt32 lkt12 = (locktx >> 0x12u) & 1u;
    const UInt32 lkt15 = (locktx >> 0x15u) & 1u;
    if (cfg12 != cfg12b || cfg15 != cfg15b ||
        own12 != 0 || own15 != 0 || lkt12 != 0 || lkt15 != 0) {
        MWLOG("rail: refused (stable=%d own=%u/%u txlock=%u/%u)",
              (cfg12 == cfg12b && cfg15 == cfg15b) ? 1 : 0,
              (unsigned)own12, (unsigned)own15,
              (unsigned)lkt12, (unsigned)lkt15);
        return false;
    }
    MWLOG("rail: pre cfg12=0x%08x cfg15=0x%08x own=%08x hostsw=%08x "
          "lock=%08x/%08x", cfg12, cfg15, own, hostsw, lock, locktx);

    const UInt32 sentinel = 0xA5A55A5Au;
    hwWrite(MW8897_SCRATCH_12, sentinel);
    IOSleep(2);
    const UInt32 pre = hwRead(MW8897_SCRATCH_12);
    if (pre != sentinel) {
        MWLOG("rail: refused, SCRATCH_12 readback 0x%08x", pre);
        return false;
    }
    const UInt32 bar2 = fSoftc.bar2Base ? fSoftc.bar2Base
        : fSoftc.dev->configRead32(kIOPCIConfigBaseAddress2);

    /* Quiesce: no host interrupt, no bus master, no memory decode. */
    hwWrite(MW8897_HOST_INT_MASK, 0);
    for (UInt32 i = 0; i < 20 && fSoftc.cmdInFlight != 0; i++)
        IOSleep(10);
    fSoftc.dev->setBusMasterEnable(false);
    fSoftc.dev->setMemoryEnable(false);
    IOSleep(20);

    bool padsChanged = false;
    bool ok = true;
    UInt32 n12 = cfg12, n15 = cfg15;
    n12 &= ~(0xFu << 10);          /* PMODE = GPIO */
    n12 &= ~(1u << 8);             /* GPIOTXDIS = 0 */
    n12 &= ~(1u << 9);             /* GPIORXDIS = 0 */
    n15 &= ~(0xFu << 10);
    n15 &= ~(1u << 8);
    const bool w12 = mwPhysWrite32((UInt64)page + 0x12u * 8u, n12);
    const bool w15 = mwPhysWrite32((UInt64)page + 0x15u * 8u, n15);
    padsChanged = w12 || w15;
    if (!w12 || !w15) {
        ok = false;
    } else if (!mwPhysRead32((UInt64)page + 0x12u * 8u, &cfg12b) ||
               !mwPhysRead32((UInt64)page + 0x15u * 8u, &cfg15b)) {
        ok = false;
    } else if ((cfg12b & (0xFu << 10)) != 0 || (cfg12b & (1u << 8)) != 0 ||
               (cfg15b & (0xFu << 10)) != 0 || (cfg15b & (1u << 8)) != 0) {
        MWLOG("rail: pad reconfig readback 0x%08x/0x%08x - abort",
              cfg12b, cfg15b);
        ok = false;
    }

    if (ok) {
        MWLOG("rail: pads as GPIO (0x%08x/0x%08x), pulsing", cfg12b, cfg15b);
        if (!mwGpioBitRaw(0x12u, 0)) ok = false;
        IOSleep(150);
        if (ok && !mwGpioBitRaw(0x15u, 0)) ok = false;
        IOSleep(100);
        IOSleep(300);
        if (ok && !mwGpioBitRaw(0x12u, 1)) ok = false;
        IOSleep(150);
        if (ok && !mwGpioBitRaw(0x15u, 1)) ok = false;
        IOSleep(100);
        if (!ok) {
            /* Best effort: leave both latches high before restoring. */
            (void)mwGpioBitRaw(0x12u, 1);
            (void)mwGpioBitRaw(0x15u, 1);
            MWLOG("rail: PULSE FAILED - power state unknown, reboot required");
        }
    }

    if (padsChanged) {
        (void)mwPhysWrite32((UInt64)page + 0x12u * 8u, cfg12);
        (void)mwPhysWrite32((UInt64)page + 0x15u * 8u, cfg15);
        UInt32 r12 = 0, r15 = 0;
        (void)mwPhysRead32((UInt64)page + 0x12u * 8u, &r12);
        (void)mwPhysRead32((UInt64)page + 0x15u * 8u, &r15);
        if (r12 != cfg12 || r15 != cfg15) {
            MWLOG("rail: PADCFG0 restore mismatch 0x%08x/0x%08x "
                  "(want 0x%08x/0x%08x) - reboot required",
                  r12, r15, cfg12, cfg15);
            ok = false;
        }
    }

    /* Restore the endpoint: BAR, command, memory/bus master, mapping. */
    fSoftc.dev->configWrite32(kIOPCIConfigBaseAddress2, bar2);
    fSoftc.dev->setMemoryEnable(true);
    fSoftc.dev->setBusMasterEnable(true);
    IOSleep(20);
    if (fSoftc.bar2Map != NULL) {
        fSoftc.bar2Map->release();
        fSoftc.bar2Map = NULL;
    }
    fSoftc.regs = NULL;
    fSoftc.bar2Map = fSoftc.dev->mapDeviceMemoryWithRegister(
        kIOPCIConfigBaseAddress2);
    if (fSoftc.bar2Map == NULL) {
        MWLOG("rail: BAR2 re-map FAILED - reboot required");
        return false;
    }
    fSoftc.regs = (volatile UInt32 *)fSoftc.bar2Map->getVirtualAddress();
    fSoftc.regLen = fSoftc.bar2Map->getLength();
    IOSleep(20);

    const UInt32 after = hwRead(MW8897_SCRATCH_12);
    const UInt32 sc3 = hwRead(MW8897_SCRATCH_3);
    const bool responded = (after != 0xFFFFFFFFu);
    const bool cut = responded && (after != sentinel) && ok;
    MWLOG("rail: result pre=0x%08x after=0x%08x sc3=0x%08x ok=%d cut=%s",
          pre, after, sc3, ok ? 1 : 0, cut ? "YES" : "NO");
    if (!responded)
        MWLOG("rail: chip did not answer after the pulse - reboot required");
    return cut;
}

/*
 * ACPI D3cold request, the macOS analogue of mwifiex's
 * pci_set_power_state(PCI_D3cold) (pcie_quirks.c:94-147).
 *
 * mwifiex asks the PCI core; macOS has no pci_set_power_state and no public
 * IOPCIDevice D3cold API.  The only path that actually evaluates _PR3 is the
 * ACPI namespace, and AppleACPIPlatform exports the ACPICA entry points, so
 * this test calls the PowerResource methods directly:
 *
 *   \_SB.PCI0.RP09.PXSX.PRWF._OFF   (_PR3 of the endpoint: the rail)
 *   \_SB.PCI0.RP09.PXP._OFF         (root port link resource)
 *
 * then _ON in the reverse order.  This is exactly what _PR3/PRWF._OFF would
 * do; it bypasses the OS power-resource reference counting, so it is
 * test-only and default-off.  Success is judged by a SCRATCH_12 sentinel,
 * as in the GPIO rail test: if the chip lost power the sentinel is gone.
 * Runs before the firmware download, on the boot ROM, bus mastering off.
 */
extern "C" {
typedef void *      ACPI_HANDLE;
typedef UInt32      ACPI_STATUS;
extern ACPI_STATUS  AcpiGetHandle(ACPI_HANDLE parent, const char *path,
                                  ACPI_HANDLE *ret);
extern ACPI_STATUS  AcpiEvaluateObject(ACPI_HANDLE obj, const char *path,
                                       void *params, void *ret);
}

bool
Marvell8897::mwAcpiD3coldTest()
{
    if (fSoftc.dev == NULL || fSoftc.regs == NULL)
        return false;

    ACPI_HANDLE prwf = NULL, pxp = NULL;
    const ACPI_STATUS r1 = AcpiGetHandle(NULL, "\\_SB.PCI0.RP09.PXSX.PRWF", &prwf);
    const ACPI_STATUS r2 = AcpiGetHandle(NULL, "\\_SB.PCI0.RP09.PXP", &pxp);
    MWLOG("d3cold: AcpiGetHandle prwf=0x%x (%p) pxp=0x%x (%p)",
          (unsigned)r1, (void *)prwf, (unsigned)r2, (void *)pxp);
    if (prwf == NULL) {
        MWLOG("d3cold: PRWF not found, no ACPI request");
        return false;
    }

    const UInt32 sentinel = 0xA5A55A5Au;
    hwWrite(MW8897_SCRATCH_12, sentinel);
    IOSleep(2);
    const UInt32 pre = hwRead(MW8897_SCRATCH_12);
    if (pre != sentinel) {
        MWLOG("d3cold: SCRATCH_12 readback 0x%08x, refused", pre);
        return false;
    }
    const UInt32 bar2 = fSoftc.bar2Base ? fSoftc.bar2Base
        : fSoftc.dev->configRead32(kIOPCIConfigBaseAddress2);

    hwWrite(MW8897_HOST_INT_MASK, 0);
    fSoftc.dev->setBusMasterEnable(false);
    fSoftc.dev->setMemoryEnable(false);
    IOSleep(20);

    /* mwifiex order: device D3cold, then parent; _ON in reverse. */
    const ACPI_STATUS offR = AcpiEvaluateObject(prwf, "_OFF", NULL, NULL);
    const ACPI_STATUS offP = (pxp != NULL)
        ? AcpiEvaluateObject(pxp, "_OFF", NULL, NULL) : 0xFFFFFFFFu;
    MWLOG("d3cold: _OFF prwf=0x%x pxp=0x%x", (unsigned)offR, (unsigned)offP);
    IOSleep(300);
    const ACPI_STATUS onP = (pxp != NULL)
        ? AcpiEvaluateObject(pxp, "_ON", NULL, NULL) : 0xFFFFFFFFu;
    const ACPI_STATUS onR = AcpiEvaluateObject(prwf, "_ON", NULL, NULL);
    MWLOG("d3cold: _ON prwf=0x%x pxp=0x%x", (unsigned)onR, (unsigned)onP);
    IOSleep(100);

    fSoftc.dev->configWrite32(kIOPCIConfigBaseAddress2, bar2);
    fSoftc.dev->setMemoryEnable(true);
    fSoftc.dev->setBusMasterEnable(true);
    IOSleep(20);
    if (fSoftc.bar2Map != NULL) {
        fSoftc.bar2Map->release();
        fSoftc.bar2Map = NULL;
    }
    fSoftc.regs = NULL;
    fSoftc.bar2Map = fSoftc.dev->mapDeviceMemoryWithRegister(
        kIOPCIConfigBaseAddress2);
    if (fSoftc.bar2Map == NULL) {
        MWLOG("d3cold: BAR2 re-map FAILED - reboot required");
        return false;
    }
    fSoftc.regs = (volatile UInt32 *)fSoftc.bar2Map->getVirtualAddress();
    fSoftc.regLen = fSoftc.bar2Map->getLength();
    IOSleep(20);

    const UInt32 after = hwRead(MW8897_SCRATCH_12);
    const UInt32 sc3 = hwRead(MW8897_SCRATCH_3);
    const bool responded = (after != 0xFFFFFFFFu);
    const bool cut = responded && (after != sentinel) &&
                     offR == 0 && onR == 0;
    MWLOG("d3cold: result pre=0x%08x after=0x%08x sc3=0x%08x cut=%s",
          pre, after, sc3, cut ? "YES" : "NO");
    if (!responded)
        MWLOG("d3cold: chip did not answer after _ON - reboot required");
    if (fSoftc.dev != NULL)
        fSoftc.dev->setProperty("mw8897.d3cold", cut ? "cut" : "no-cut");
    return cut;
}

bool
Marvell8897::mwFlrReset()
{
    if (fSoftc.dev == NULL || fSoftc.regs == NULL)
        return false;

    const UInt8 cap = mwPciExpCapOffset(fSoftc.dev);
    if (cap == 0) {
        MWLOG("flr: no PCIe capability");
        return false;
    }
    const UInt32 devcap = fSoftc.dev->configRead32((UInt8)(cap + 0x04u));
    if ((devcap & 0x10000000u) == 0) {
        MWLOG("flr: device reports no FLR capability (devcap=0x%08x)", devcap);
        return false;
    }

    hwWrite(MW8897_HOST_INT_MASK, 0);
    for (UInt32 i = 0; i < 20 && fSoftc.cmdInFlight != 0; i++)
        IOSleep(10);
    fSoftc.dev->setBusMasterEnable(false);
    fSoftc.dev->setMemoryEnable(false);
    IOSleep(20);

    const UInt16 ctl = fSoftc.dev->configRead16((UInt8)(cap + 0x08u));
    fSoftc.dev->configWrite16((UInt8)(cap + 0x08u), (UInt16)(ctl | 0x8000u));
    bool cleared = false;
    for (UInt32 i = 0; i < 100; i++) {       /* 100 ms */
        if ((fSoftc.dev->configRead16((UInt8)(cap + 0x08u)) & 0x8000u) == 0) {
            cleared = true;
            break;
        }
        IODelay(1000);
    }
    IOSleep(100);

    UInt16 vid = 0xFFFFu;
    for (UInt32 i = 0; i < 20; i++) {        /* 200 ms */
        vid = fSoftc.dev->configRead16(kIOPCIConfigVendorID);
        if (vid != 0xFFFFu)
            break;
        IOSleep(10);
    }
    MWLOG("flr: cap=0x%02x devcap=0x%08x ctl=0x%04x cleared=%d vendor=0x%04x",
          cap, devcap, ctl, cleared ? 1 : 0, vid);
    return cleared && vid != 0xFFFFu;
}

void
Marvell8897::mwAspmQuiesce(const char *why)
{
    if ((!fSoftc.aspmFix && !fSoftc.aspmParentOnly) || fSoftc.dev == NULL)
        return;

    IOPCIDevice *nodes[3];
    UInt32 nodeN = 0;
    nodes[nodeN++] = fSoftc.dev;
    IORegistryEntry *p = fSoftc.dev->getParentEntry(gIOServicePlane);
    while (p != NULL && nodeN < 3) {
        if (OSDynamicCast(IOPCIDevice, p) != NULL)
            nodes[nodeN++] = (IOPCIDevice *)p;
        p = p->getParentEntry(gIOServicePlane);
    }

    const UInt32 first = fSoftc.aspmParentOnly ? 1u : 0u;
    const UInt32 last  = fSoftc.aspmParentOnly
                         ? ((nodeN > 1u) ? 2u : 1u) : nodeN;
    const UInt32 clearMask = fSoftc.aspmParentOnly ? 0x0006u : 0x0004u;
    if (fSoftc.aspmParentOnly)
        fSoftc.aspmParentFixed++;
    else
        fSoftc.aspmFixed++;

    for (UInt32 n = first; n < last; n++) {
        IOPCIDevice *d = nodes[n];
        bool l1ss = false;

        const UInt32 l1ssOff = mwPciExtCapOffset(d, 0x001Eu);
        if (l1ssOff != 0) {
            const IOByteCount c1 = (IOByteCount)(l1ssOff + 0x08u);
            const UInt32 ctl = d->extendedConfigRead32(c1);
            if ((ctl & clearMask) != 0) {
                d->extendedConfigWrite32(c1, ctl & ~clearMask);
                l1ss = true;
            }
        }
        MWLOG("aspm: %s node%u %s %s=%s",
              (why != NULL) ? why : "?", (unsigned)n,
              (n == 0) ? "wifi" : "parent",
              fSoftc.aspmParentOnly ? "l1.1|l1.2" : "l1.2",
              l1ss ? "cleared" : "off");
    }

    if (nodeN >= 2) {
        IOPCIDevice *up = nodes[1];
        const UInt8 cap = mwPciExpCapOffset(up);
        if (cap != 0 && cap <= 0xE0u) {
            const UInt16 ctl = up->configRead16((UInt8)(cap + 0x10u));
            up->configWrite16((UInt8)(cap + 0x10u), (UInt16)(ctl | 0x0020u));
            for (int i = 0; i < 20; i++) {          /* Link Training, 20 ms cap */
                if ((up->configRead16((UInt8)(cap + 0x12u)) & 0x0800u) == 0)
                    break;
                IODelay(1000);
            }
            MWLOG("aspm: %s retrained (lnksta=0x%04x)",
                  (why != NULL) ? why : "?",
                  (unsigned)up->configRead16((UInt8)(cap + 0x12u)));
        }
    }
    mwAspmSurvey("aspm-fix");
    mwTrace(fSoftc.aspmParentOnly ? "aspm parent l1.1/l1.2 disabled"
                                  : "aspm l1ss disabled");
}
