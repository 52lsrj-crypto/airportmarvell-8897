/*
 * Marvell8897.cpp - P4 backend for the Marvell 88W8897 (11ab:2b38) on macOS 12.7.6.
 *
 * What is proven on hardware:
 *   - BAR2 register window, 843,828-byte firmware download, READY handshake;
 *   - HostCmd channel (shared PCIe dispatch): GET_HW_SPEC, FUNC_INIT,
 *     MAC_ADDRESS, RECONF_TX_BUFF, MAC_CONTROL, scan;
 *   - scan results parsed from the firmware BSS descriptors and fed into
 *     net80211 as synthesized beacons, so they land in ic->ic_tree.
 *
 * Architecture (both boot hangs are why it looks like this):
 *   attach()/enable() do ZERO device I/O. All hardware work runs on the
 *   one-shot hwScanTask() kernel thread, so the kext-loading thread can never
 *   block on a PCIe read and hold up boot.
 *
 * The scan path, end to end (each step verified by reading the sources):
 *   airportd -> AirportMarvell::setSCAN_REQ (AirportSTAIOCTL.cpp:1339) refuses
 *   while ic_state <= IEEE80211_S_INIT, otherwise arms a 100 ms fakeScanDone
 *   timer that posts APPLE80211_M_SCAN_DONE; airportd then reads the BSS list
 *   from ic->ic_tree through getSCAN_RESULT. So the state must be left at
 *   S_SCAN after a scan, which hwScan() does. ieee80211_new_state() is only a
 *   macro over ic_newstate (proto.h:130), hence mwNewState() below is the only
 *   place that can move that state.
 *
 * Still missing, in order: C2 association + WPA2 keys, C3 TX/RX data path.
 * Everything the radio needs already exists in the verified P3 kext
 * (kext/Marvell8897/); this file ports it rather than reinventing it.
 */

#include "Marvell8897.hpp"

#include <sys/errno.h>          /* EOPNOTSUPP for the pre-attach ioctl guard */
#include <net/kpi_interface.h>  /* ifnet_set_lladdr: update the macOS ifnet MAC */
#include <libkern/OSAtomic.h>   /* OSCompareAndSwap: the chip-access gate */
#include <kern/clock.h>         /* clock_get_uptime: the gate watchdog's clock */
#include <mach/mach_time.h>     /* absolutetime_to_nanoseconds */
#include <net80211/ieee80211_node.h>   /* ieee80211_find_rxnode/release_node */
#include <net80211/ieee80211_proto.h>  /* ieee80211_inputm */
#include <net/if_llc.h>                /* LLC_SNAPFRAMELEN/LLC_SNAP_LSAP/LLC_UI */
#include <pexpert/pexpert.h>    /* PE_parse_boot_argn: mw8897.re_* knobs */
#include <IOKit/IODMACommand.h>  /* IOVA mapping: the device DMA goes through VT-d */
#include <IOKit/pwr_mgt/IOPM.h>  /* kIOPMPowerOff/On for the D3cold reset */
#include <sys/vnode.h>           /* vnode_open/vn_rdwr: the tune file below */
#include <sys/fcntl.h>           /* FREAD */

/* Defined further down (near the scan path); declared early because the freeze
 * snapshot and the ADDBA path both take timestamps. */
static inline UInt64 mwAbsMs(void);

#define MWLOG(fmt, ...) IOLog("Marvell8897Native: " fmt "\n", ##__VA_ARGS__)

/* Defined in overlay/AirportMarvell/AirportMarvell.cpp: APPLE80211_M_SSID_CHANGED
 * after an association, so configd re-runs DHCP on a network switch. */
extern "C" void itlwm_post_ssid_changed(void);
extern "C" void itlwm_set_link_state(int up);
extern "C" bool itlwm_attach_ready(IOEthernetController *controller);
extern "C" void itlwm_post_assoc_done(void);
extern "C" void itlwm_post_rsn_done(void);

OSDefineMetaClassAndStructors(Marvell8897, MarvellHalService)

/* ------------------------------------------------------------------ */
/* net80211 ifnet shims                                               */
/* ------------------------------------------------------------------ */

/*
 * ioctl must reach net80211, otherwise airportd sees an interface that
 * answers nothing (this is what the P4-C prototype effectively was). iwn
 * does the same thing in iwn_ioctl().
 */
static int
mw8897_ioctl(struct _ifnet *ifp, u_long cmd, caddr_t data)
{
    /*
     * Panic guard: net80211's node/crypto/media structures only exist after
     * ieee80211_ifattach(). An ioctl that arrives earlier (IONF is allowed to
     * touch the interface while configureInterface() runs) would walk zeroed
     * pointers inside ieee80211_ioctl(), so refuse instead of forwarding.
     */
    struct mw8897_softc *sc = (struct mw8897_softc *)ifp->if_softc;
    if (sc == NULL || !sc->attached)
        return EOPNOTSUPP;
    /*
     * Bounded diagnostic: proves whether airportd's scan/power requests reach
     * the driver at all. Without it, "no results in the UI" cannot be told apart
     * from "the request never arrived". Capped at 20 distinct commands.
     */
    {
        static u_long seen[20];
        static int nSeen;
        int i, known = 0;
        for (i = 0; i < nSeen; i++)
            if (seen[i] == cmd) { known = 1; break; }
        if (!known && nSeen < 20) {
            seen[nSeen++] = cmd;
            MWLOG("ioctl: first-seen cmd 0x%lx", (unsigned long)cmd);
        }
    }
    return ieee80211_ioctl(ifp, cmd, data);
}

/*
 * Single live instance, used to reach the driver from the C callbacks net80211
 * installs (if_start, ic_newstate). Declared up here because mw8897_start() is
 * one of those callbacks and cannot touch private members: it is a free function,
 * exactly like the ieee80211com hooks.
 */
static Marvell8897 *sMwInstance = NULL;

// net80211 can hold its own locks here. Wake the worker, which takes
// the output gate without sleeping and owns both queue selection and DMA.
static void
mw8897_start(struct _ifnet *ifp)
{
    struct mw8897_softc *sc = (struct mw8897_softc *)ifp->if_softc;

    if (sc == NULL || !sc->attached || sMwInstance == NULL)
        return;
    sMwInstance->mwStart(ifp);
}

static void
mw8897_watchdog(struct _ifnet *ifp)
{
    (void)ifp;
}

/* ------------------------------------------------------------------ */
/* identity                                                          */
/* ------------------------------------------------------------------ */

bool
Marvell8897::mw8897_match(IOPCIDevice *device)
{
    if (!device)
        return false;
    return device->configRead16(kIOPCIConfigVendorID) == MW8897_VENDOR_ID &&
           device->configRead16(kIOPCIConfigDeviceID) == MW8897_DEVICE_ID;
}

/*
 * See the note on create() in Marvell8897.hpp: the allocation size and every
 * fSoftc access must come from one translation unit. The log line is the
 * runtime half of the check - the build script compares it with the immediate
 * at the operator-new call site.
 */
MarvellHalService *
Marvell8897::create()
{
    MWLOG("hal: create sizeof=%u (0x%x)",
          (unsigned)sizeof(Marvell8897), (unsigned)sizeof(Marvell8897));
    /*
     * Value-initialise, i.e. keep the parentheses.
     *
     * mw8897_softc is a plain POD with no in-class initialisers and
     * Marvell8897 has no user-provided constructor, so `new Marvell8897` (no
     * parentheses) leaves every scalar member - attached, radioUp, assocAid,
     * radioDegraded, the ring pointers - with indeterminate values. That only
     * ever worked because fresh kernel pages happen to be zero. `new Marvell8897()`
     * zero-initialises the whole object before running the implicit constructor,
     * which is exactly the state every one of those fields is documented to
     * start in (fSoftc.attached is the single readiness gate).
     *
     * This matters for correctness, not just tidiness: any code path that
     * branches on assocAid before the first association - including the
     * post-association probes - is only meaningful if that read is definitively
     * zero at bring-up.
     *
     * The allocation size is unchanged, so the layout gate still applies.
     */
    return new Marvell8897();
}

/* ------------------------------------------------------------------ */
/* hardware access (ported from P3)                                   */
/* ------------------------------------------------------------------ */

UInt32
Marvell8897::hwRead(UInt32 offset)
{
    /*
     * Hard stop after a wedged command: a chip that has stopped answering can
     * make a PCIe config/BAR read block forever, and a blocked read inside the
     * kext-loading thread hangs the boot (observed 2026-10-28 23:43 on the
     * first scan attempt). Once degraded, no register is touched again.
     */
    if (fSoftc.radioDegraded)
        return 0xffffffffu;
    if (fSoftc.regs == NULL || offset + 4 > (UInt32)fSoftc.regLen)
        return 0xffffffffu;
    return fSoftc.regs[offset / 4];
}

/*
 * Byte read of the BAR (2026-11-10). The firmware dump hands its memory out
 * through the byte window 0xCF8..0xCFF, and mwifiex reads it with readb();
 * hwRead() is a 32-bit array access, so it cannot express "byte at 0xCFB".
 * Returning false rather than a made-up value matters here: 0xFF is the dump's
 * "ready" token, so a stale or degraded read that returned 0xFF would look like
 * a healthy handshake.
 */
bool
Marvell8897::hwReadByte(UInt32 offset, UInt8 *out)
{
    if (out == NULL)
        return false;
    if (fSoftc.radioDegraded)
        return false;
    if (fSoftc.regs == NULL || offset >= (UInt32)fSoftc.regLen)
        return false;
    *out = ((volatile UInt8 *)fSoftc.regs)[offset];
    return true;
}

void
Marvell8897::hwWrite(UInt32 offset, UInt32 value)
{
    if (fSoftc.radioDegraded)
        return;
    if (fSoftc.regs == NULL || offset + 4 > (UInt32)fSoftc.regLen)
        return;
    fSoftc.regs[offset / 4] = value;
    /* Non-posted: read-back then barrier. Required by the 88W8897 firmware for
     * TX ring write pointers (see P3 Marvell8897.cpp:3970-3980; upstream
     * mwifiex "Use non-posted PCI register writes", 2021-08-30). */
    (void)fSoftc.regs[offset / 4];
    __sync_synchronize();
}

/*
 * Map BAR2, enable memory decoding + bus mastering, and read the PCIe scratch
 * window. Sequence and offsets are P3's (Marvell8897.cpp:1623-1644, 81-117);
 * nothing here is written to the chip.
 */
bool
Marvell8897::hwBringUp(IOPCIDevice *device)
{
    /* A failed (re-)map must not leave the stale "enabled" flag behind. */
    fSoftc.hwEnabled = false;

    /*
     * Config space first, MMIO second.
     *
     * start() runs during the S4 image restore too, and IOKit waits for it
     * before the boot can continue. A device that did not come back after a
     * power transition answers 0xFFFF in config space; mapping BAR2 and then
     * touching MMIO in that state blocks the boot with no way out (measured
     * 2026-11-22: every hibernation resume hung on the progress bar, and the
     * same machine resumes normally with this driver removed). Refuse instead,
     * so the boot completes without the NIC.
     */
    for (UInt32 i = 0; i < 40; i++) {              /* 2 s, 50 ms steps */
        if (device->configRead16(kIOPCIConfigVendorID) != 0xFFFFu)
            break;
        IOSleep(50);
    }
    if (device->configRead16(kIOPCIConfigVendorID) == 0xFFFFu) {
        MWLOG("hw: device absent in config space - refusing to map BAR2");
        return false;
    }
    fSoftc.bar2Base = device->configRead32(kIOPCIConfigBaseAddress2);
    fSoftc.bar2Map = device->mapDeviceMemoryWithRegister(kIOPCIConfigBaseAddress2);
    if (fSoftc.bar2Map == NULL) {
        MWLOG("hw: BAR2 map FAILED (vendor 0x%04x device 0x%04x)",
              device->configRead16(kIOPCIConfigVendorID),
              device->configRead16(kIOPCIConfigDeviceID));
        return false;
    }
    fSoftc.regs   = (volatile UInt32 *)fSoftc.bar2Map->getVirtualAddress();
    fSoftc.regLen = fSoftc.bar2Map->getLength();
    if (fSoftc.regs == NULL || fSoftc.regLen < MW8897_SCRATCH_15 + 4) {
        MWLOG("hw: BAR2 unusable (virt=%p len=0x%llx)",
              (void *)fSoftc.regs, (unsigned long long)fSoftc.regLen);
        fSoftc.bar2Map->release();
        fSoftc.bar2Map = NULL;
        fSoftc.regs = NULL;
        return false;
    }

    device->setMemoryEnable(true);
    device->setBusMasterEnable(true);
    fSoftc.hwEnabled = true;

    /*
     * ASPM.
     *
     * The 88W8897 firmware is documented to crash or lose transfers when PCIe
     * L1/L1.1 latency is high (linux-wireless series "Work around firmware bugs
     * on 88W8897 chip", bugzilla.kernel.org #109681). HostCmds are DMA-read by
     * the firmware from host memory, so a link that enters L1 between the
     * doorbell and that read loses the command. Measured shape matches: every
     * bring-up command (link continuously busy) answers, while every
     * post-association command (link idle between bursts) times out with the
     * doorbell consumed and an empty response buffer.
     *
     * macOS exposes no ASPM boot-arg, so clear the ASPM enable bits in the PCIe
     * Link Control register here and log the transition.
     */
    {
        UInt8 cap = (UInt8)(device->configRead8(kIOPCIConfigCapabilitiesPtr) & 0xfc);
        for (UInt32 guard = 0; cap != 0 && guard < 16; guard++) {
            const UInt8 id   = device->configRead8(cap);
            const UInt8 next = (UInt8)(device->configRead8(cap + 1) & 0xfc);
            if (id == 0x10) {              /* PCI Express capability */
                const UInt16 lc  = device->configRead16(cap + 0x10);
                const UInt16 lc2 = device->configRead16(cap + 0x30);
                device->configWrite16(cap + 0x10, (UInt16)(lc & ~0x3u));
                device->configWrite16(cap + 0x30, (UInt16)(lc2 & ~0x7u));
                MWLOG("hw: pcie cap=0x%02x linkctrl=0x%04x->0x%04x "
                      "linkctrl2=0x%04x->0x%04x (ASPM off)",
                      cap, lc, device->configRead16(cap + 0x10),
                      lc2, device->configRead16(cap + 0x30));
                break;
            }
            cap = next;
        }
    }

    /*
     * C3b: serialises the read-modify-write of 0xC05C between the TX path (on
     * the command gate) and the RX service thread. Allocated here so its
     * lifetime covers every path that can touch the register.
     */
    if (!fSoftc.rxSleepLock)
        fSoftc.rxSleepLock = IOLockAlloc();
    if (fSoftc.chPtrLock == NULL) {
        fSoftc.chPtrLock = IOLockAlloc();
        if (fSoftc.chPtrLock == NULL)
            MWLOG("hw: chPtrLock alloc failed, 0xC05C publish cannot be atomic");
    }
    /*
     * One command at a time across all threads. Without it the ITCM scan and
     * the association probes demonstrably consume each other's responses
     * (measured 2026-11-21 23:36: 0x0086 got 0x80a4's completion and vice
     * versa, then every read timed out).
     */
    if (fSoftc.cmdLock == NULL) {
        fSoftc.cmdLock = IOLockAlloc();
        if (fSoftc.cmdLock == NULL)
            MWLOG("hw: cmdLock alloc failed, command channel disabled");
    }
    /* P7: short critical sections around the firmware power state. Never held
     * while a HostCmd is in flight (see the design's lock order). */
    if (fSoftc.psLock == NULL) {
        fSoftc.psLock = IOLockAlloc();
        if (fSoftc.psLock == NULL)
            MWLOG("hw: psLock alloc failed, power state is advisory only");
    }

    MWLOG("hw: BAR2 mapped len=0x%llx, memory+busmaster ON", (unsigned long long)fSoftc.regLen);
    MWLOG("hw: scratch0=0x%08x scratch2=0x%08x scratch3=0x%08x scratch15=0x%08x",
          hwRead(MW8897_SCRATCH_0), hwRead(MW8897_SCRATCH_2),
          hwRead(MW8897_SCRATCH_3), hwRead(MW8897_SCRATCH_15));
    /* Read-only: what the PCIe link's power management looks like before the
     * firmware is up, so a later survey has something to be compared with. */
    mwAspmSurvey("bring-up");
    /*
     * Take the link out of ASPM L1 and its substates before the firmware
     * runs. This is the one upstream-documented prevention for the 8897 data
     * engine dying under traffic (see mwAspmQuiesce).
     */
    mwAspmQuiesce("bring-up");
    /* Read-only: arms the resetmode=5 rail path only if SBRG checks out. */
    (void)mwGpioProbe();
    return true;
}

/* ------------------------------------------------------------------ */
/* stage C0b: radio bring-up, ported from P3                          */
/* ------------------------------------------------------------------ */

IOBufferMemoryDescriptor *
Marvell8897::hwAllocDma(UInt32 size)
{
    /* Identical to P3's allocDma (Marvell8897.cpp:673-679): physically
     * contiguous, double-mapped, and below 4 GiB because the firmware only ever
     * sees the low 32 bits of a descriptor address. */
    return IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
        kernel_task,
        kIOMemoryPhysicallyContiguous | kIODirectionOutIn | kIOMemoryUnshared,
        size, 0xFFFFFFFFULL);
}

// 8897 on this Surface uses the physically contiguous pool. Mapping these
// buffers as IOVAs prevented association (2026-10-31). Keep the address
// interface explicit and the dormant translation path out of the driver.
bool
Marvell8897::hwMapDma(IOBufferMemoryDescriptor *md, IODMACommand **cmd,
                    UInt32 *addr)
{
    if (!md || !cmd || !addr) return false;
    ++fSoftc.dmaFallback;
    return false;
}

void
Marvell8897::hwUnmapAllDma()
{
    IODMACommand **maps[] = {
        &fSoftc.fwMap, &fSoftc.cmdMap, &fSoftc.rspMap,
        &fSoftc.txRingMap, &fSoftc.rxRingMap, &fSoftc.evtRingMap,
        &fSoftc.evtBufsMap, &fSoftc.rxBufsMap, &fSoftc.sleepCookieMap,
    };
    for (UInt32 i = 0; i < sizeof(maps) / sizeof(maps[0]); i++) {
        if (*maps[i] != NULL) {
            (*maps[i])->clearMemoryDescriptor();
            (*maps[i])->release();
            *maps[i] = NULL;
        }
    }
}

// mwifiex_interrupt_status (MSI case): the workloop action is a wakeup,
// never a second reader of BAR2. A delayed action cannot consume an IRQ
// belonging to the next transaction or dereference a suspended device.
void
Marvell8897::mwInterrupt(OSObject *owner, IOInterruptEventSource *, int count)
{
    Marvell8897 *self = static_cast<Marvell8897 *>(owner);
    self->mwSignalWork(count > 0 ? (UInt32)count : 1);
}

void
Marvell8897::mwSignalWork(UInt32 messages)
{
    auto &sc = fSoftc;
    if (!sc.rxSleepLock) return;
    IOLockLock(sc.rxSleepLock);
    sc.irq.messages += messages;
    if (!sc.irq.signalled) {
        sc.irq.signalled = true;
        IOLockWakeup(sc.rxSleepLock, &sc.irq.signalled, false);
    }
    IOLockUnlock(sc.rxSleepLock);
}

void
Marvell8897::mwAttachInterrupt(IOPCIDevice *dev)
{
    IOWorkLoop *wl = getMainWorkLoop();
    if (!wl || !dev || fSoftc.msi) return;
    if (!fSoftc.rxSleepLock) fSoftc.rxSleepLock = IOLockAlloc();
    if (!fSoftc.rxSleepLock) return;
    // 8897 has one MSI, no MSI-X. Never bind an unfiltered shared INTx.
    for (int index = 0; index < 32; ++index) {
        int type = 0;
        if (dev->getInterruptType(index, &type) != kIOReturnSuccess) break;
        if (!(type & kIOInterruptTypePCIMessaged)) continue;
        IOInterruptEventSource *src = IOInterruptEventSource::interruptEventSource(
            this, &Marvell8897::mwInterrupt, dev, index);
        if (!src) break;
        if (wl->addEventSource(src) != kIOReturnSuccess) {
            src->release();
            break;
        }
        fSoftc.msi = src;
        src->enable();
        return;
    }
    MWLOG("pcie: no MSI source, bounded polling active");
}

void
Marvell8897::mwDetachInterrupt()
{
    if (!fSoftc.msi) return;
    fSoftc.msi->disable();
    getMainWorkLoop()->removeEventSource(fSoftc.msi);
    fSoftc.msi->release();
    fSoftc.msi = NULL;
}

void
Marvell8897::mwWaitWork(UInt32 us)
{
    IOLock *lock = fSoftc.rxSleepLock;
    if (!lock) { IOSleep(1); return; }
    uint64_t deadline;
    clock_interval_to_deadline(us, kMicrosecondScale, &deadline);
    IOLockLock(lock);
    // Always give the scheduler a turn under sustained interrupts.
    if (fSoftc.irq.signalled || !us) clock_get_uptime(&deadline);
    if (!fSoftc.serviceStop)
        IOLockSleepDeadline(lock, &fSoftc.irq.signalled, deadline, THREAD_UNINT);
    if (fSoftc.irq.signalled) ++fSoftc.irq.wakes;
    fSoftc.irq.signalled = false;
    IOLockUnlock(lock);
}

// pcie.c:2498-2573. The command scheduler under cmdLock consumes each
// snapshot once, in TX/RX/event/response order.
// The last bit is returned directly to that owner, never latched across
// commands. Ring probes also cover merged notifications and missed MSI.
UInt32
Marvell8897::mwDispatchPcie(bool probe)
{
    MwPcie &irq = fSoftc.irq;
    const UInt32 st = hwRead(MW8897_HOST_INT_STATUS);
    if (st == 0xffffffffu) { ++irq.invalid; return st; }
    if (st) {
        hwWrite(MW8897_HOST_INT_STATUS, ~st);
        ++irq.snapshots;
    }
    if (st & MW8897_HOST_INTR_DNLD_DONE) ++irq.tx;
    if (st & MW8897_HOST_INTR_UPLD_RDY) ++irq.rx;
    if (st & MW8897_HOST_INTR_EVENT_RDY) ++irq.events;
    if (st & MW8897_HOST_INTR_CMD_DONE) ++irq.cmd;
    if (fSoftc.radioUp && !fSoftc.resumeReinit) {
        if ((st & MW8897_HOST_INTR_DNLD_DONE) ||
            (probe && fSoftc.txWr != fSoftc.txRd)) mwTxReclaim();
        if (probe || (st & MW8897_HOST_INTR_UPLD_RDY)) mwCollectRx();
    }
    if (probe || (st & MW8897_HOST_INTR_EVENT_RDY)) {
        const UInt32 events = hwPollEventsOwned((st & MW8897_HOST_INTR_EVENT_RDY) != 0);
        if (fSoftc.sta.scan && (events || fSoftc.sta.abortScan || fSoftc.linkLostPending ||
            fSoftc.joinPending || fSoftc.assocPending))
            IOLockWakeup(fSoftc.cmdLock, &fSoftc.sta.scan, false);
    }
    return st;
}

static_assert(MwCmdUpload == MW8897_UPLD_SIZE && MwCmdBusBytes == MW8897_INTF_HDR &&
              MwCmdHeaderBytes == sizeof(MwHostCmdHdr) && MwCmdType == MW8897_TYPE_CMD,
              "HostCmd wire format");

// The releasing caller signals only the next submitter. A waiter never
// submits another thread's command or borrows its data after cancellation.
void
Marvell8897::mwCancelPendingLocked()
{
    MwCmdQueue &q = fSoftc.commands;
    for (UInt32 i = 0; q.count && i < MwCmdCapacity; ++i) {
        MwCmdNode *n = q.pending[q.count - 1];
        q.cancel(*n);
        IOLockWakeup(fSoftc.cmdLock, n, true);
    }
}

bool
Marvell8897::mwQuiesceCommands(UInt32 waitMs)
{
    IOLock *lock = fSoftc.cmdLock;
    if (!lock) return true;
    MwCmdQueue &q = fSoftc.commands;
    IOLockLock(lock);
    fSoftc.sta.abortScan = 1;
    q.stopped = true;
    mwAbortLocked();
    mwCancelPendingLocked();
    IOLockWakeup(lock, &fSoftc.sta.scan, false);
    uint64_t deadline;
    clock_interval_to_deadline(waitMs, kMillisecondScale, &deadline);
    if (q.activeUsers)
        IOLockSleepDeadline(lock, &q.activeUsers, deadline, THREAD_UNINT);
    const bool idle = !q.activeUsers && !q.current;
    IOLockUnlock(lock);
    return idle;
}

void
Marvell8897::mwResumeCommands(bool coldBoot)
{
    if (!fSoftc.cmdLock) return;
    IOLockLock(fSoftc.cmdLock);
    if (coldBoot) {
        fSoftc.commands.firmwareReady();
        fSoftc.cmdTimeouts = 0;
    }
    fSoftc.commands.stopped = false;
    IOLockUnlock(fSoftc.cmdLock);
}

bool
Marvell8897::hwSendCommand(UInt16 cmd, UInt16 action, UInt16 bodyLen,
                         const void *body, UInt32 timeoutMs,
                         MwCmdReply &reply, UInt16 *respSize, UInt16 *result)
{
    *respSize = 0;
    *result = 0xffffu;
    IOLock *lock = fSoftc.cmdLock;
    if (!reply.prepare() || !lock || !timeoutMs ||
        (cmd & ~MwCmdIdMask) || bodyLen > MW8897_DMA_BUF - MwCmdPrefix)
        return false;

    const UInt32 epoch = fSoftc.sta.session();
    MwCmdNode node = {};
    node.reply = &reply;
    node.epoch = epoch;
    node.tag.id = cmd;
    node.action = action;
    node.bodyLen = bodyLen;
    node.body = body;  // synchronous borrowed input, copied before publishing
    node.timeoutMs = timeoutMs;
    // cmdevt.c mwifiex_insert_cmd_to_pending_q uses the wire action.
    enum { DisPs = 2, DisAutoPs = 0xfe, HsActivate = 2 }; // fw.h
    const UInt16 op = body && bodyLen >= 2 ? mwCmdWord((const UInt8 *)body) : 0;
    node.urgent = (cmd == HOSTCMD_PS_MODE_ENH && fSoftc.psState != MW_PS_AWAKE &&
                   (op == DisPs || op == DisAutoPs)) ||
                  (cmd == HOSTCMD_HS_CFG_ENH && op == HsActivate);
    node.scan = cmd == HOSTCMD_802_11_SCAN || cmd == HOSTCMD_802_11_SCAN_EXT;
    MwCmdQueue &q = fSoftc.commands;
    IOLockLock(lock);
    if ((fSoftc.serviceStop && fSoftc.serviceThread) ||
        (cmd == HOSTCMD_PS_MODE_ENH && action == MwSleepConfirm && q.busy()) ||
        !q.enqueue(node)) {
        IOLockUnlock(lock);
        return false;
    }
    // main.c:382, cmdevt.c. Live callers only enqueue. Early boot,
    // teardown and the worker itself drive the same state machine inline.
    const bool delegated = fSoftc.radioUp && !fSoftc.resumeReinit && fSoftc.serviceThread && !fSoftc.serviceExited &&
        !fSoftc.serviceStop && current_thread() != fSoftc.serviceThread;
    uint64_t deadline;
    clock_interval_to_deadline(MwCmdWaitMs, kMillisecondScale, &deadline);
    if (delegated) {
        ++q.delegated;
        mwSignalWork();
    } else ++q.inlineRuns;
    for (UInt32 turn = 0; turn <= MwCmdWaitMs + MwCmdCapacity; ++turn) {
        if (node.state == MwCmdFinished || node.state == MwCmdCancelled) break;
        uint64_t now;
        clock_get_uptime(&now);
        if (now >= deadline || q.stopped) break;
        if (delegated) {
            IOLockSleepDeadline(lock, &node, deadline, THREAD_UNINT);
            continue;
        }
        mwCommandPassLocked(false);
        if (node.state == MwCmdFinished || node.state == MwCmdCancelled) break;
        if (q.current) {
            IOLockUnlock(lock);
            // Boot has no MSI. Live inline requests can wake on any MSI.
            if (fSoftc.serviceThread && !fSoftc.serviceStop) mwWaitWork(kMillisecondScale / kMicrosecondScale);
            else IOSleep(1);
            IOLockLock(lock);
        }
    }
    if (q.current == &node) mwAbortLocked();
    else if (q.cancel(node)) ++q.queueTimeouts;
    const bool ok = node.ok && node.state == MwCmdFinished && epoch == fSoftc.sta.session();
    if (ok) {
        *respSize = reply.length();
        *result = reply.result();
    }
    if (--q.activeUsers == 0) IOLockWakeup(lock, &q.activeUsers, false);
    IOLockUnlock(lock);
    return ok;
}

// pcie.c: cmdrsp_addr_lo/hi are invalidated as ownership returns to the
// host. Nothing in the parser points at this storage after completion.
void
Marvell8897::mwReleaseReplyDma()
{
    hwWrite(MW8897_SCRATCH_4, 0);
    hwWrite(MW8897_SCRATCH_5, 0);
    bzero(fSoftc.rspDma->getBytesNoCopy(), MwCmdUpload);
    __sync_synchronize();
}

// pcie.c:616-642, 1830-1847. The firmware owns the first word
// during this exchange. No stale DIS_AUTO_PS reply may initiate it.
void
Marvell8897::mwCompleteSleepConfirm()
{
    hwWrite(MW8897_CPU_INT_EVENT, MW8897_CPU_INTR_SLEEP_CFM_DONE);
    volatile UInt32 *cookie = (volatile UInt32 *)fSoftc.rspDma->getBytesNoCopy();
    for (int i = 0; i < 100; ++i) { // MWIFIEX_MAX_DELAY_COUNT
        if (*cookie == MW8897_SLEEP_COOKIE) break;
        IODelay(20);
    }
    ++fSoftc.psSleepCfm;
    hwWrite(MW8897_HOST_INT_MASK, MW8897_HOST_INTR_MASK);
    mwPsSetState(MW_PS_SLEEP, "sleep confirm completed");
}

bool
Marvell8897::mwPostCommand(MwCmdNode &n)
{
    MwCmdQueue &q = fSoftc.commands;
    if (q.stopped || (fSoftc.resumeReinit && !fSoftc.resumeInitActive) ||
        fSoftc.radioDegraded || !fSoftc.hwEnabled || !fSoftc.cmdDma || !fSoftc.rspDma)
        return false;
    UInt8 *buf = (UInt8 *)fSoftc.cmdDma->getBytesNoCopy();
    UInt8 *rsp = (UInt8 *)fSoftc.rspDma->getBytesNoCopy();
    const UInt64 cpa = fSoftc.cmdAddr ? fSoftc.cmdAddr : fSoftc.cmdDma->getPhysicalAddress();
    const UInt64 rpa = fSoftc.rspAddr ? fSoftc.rspAddr : fSoftc.rspDma->getPhysicalAddress();
    const UInt32 len = MwCmdPrefix + n.bodyLen;
    if (!buf || !rsp || !cpa || !rpa || len > fSoftc.cmdDma->getLength() ||
        MwCmdUpload > fSoftc.rspDma->getLength()) return false;

    if (mwFwAsleep()) {
        if (!mwWakeCard()) {
            if (fSoftc.wakeFails < 0xffffu) ++fSoftc.wakeFails;
            if (fSoftc.wakeFails >= MW8897_WAKE_FAIL_RESET &&
                (fSoftc.hsOn || fSoftc.autoDsOn || fSoftc.psModeOn))
                mwPsSetState(MW_PS_RECOVERY_REQUIRED, "command wake failed");
            return false;
        }
        fSoftc.wakeFails = 0;
        if (fSoftc.hsOn || fSoftc.autoDsOn || fSoftc.psModeOn)
            mwPsSetState(MW_PS_AWAKE, "command wake");
    }
    if (q.stopped || (fSoftc.resumeReinit && !fSoftc.resumeInitActive)) return false;
    if (n.epoch != fSoftc.sta.session()) return false;
    // cmdevt.c:1120. The last IRQ snapshot may have supplied RX or
    // woken the card between PS admission and posting the confirmation.
    if (n.tag.id == HOSTCMD_PS_MODE_ENH && n.action == MwSleepConfirm &&
        (q.count || fSoftc.psState != MW_PS_SLEEP_CONFIRM ||
         !fSoftc.sta.sleepAllowed(false, fSoftc.irq.pending() != 0,
                                 fSoftc.txPending != 0, fSoftc.refreshPending != 0)))
        return false;
    memset(buf, 0, len);
    *(UInt16 *)buf = (UInt16)len;
    *(UInt16 *)(buf + 2) = MW8897_TYPE_CMD;
    MwHostCmdHdr *h = (MwHostCmdHdr *)(buf + MW8897_INTF_HDR);
    h->command = n.tag.id;
    h->size = (UInt16)(MwCmdHeaderBytes + n.bodyLen);
    h->seq = n.tag.seq;
    if (n.body && n.bodyLen) memcpy(buf + MwCmdPrefix, n.body, n.bodyLen);
    memset(rsp, 0, MwCmdUpload);
    __sync_synchronize();
    n.started = mwAbsMs();
    n.expires = n.started + (n.timeoutMs < MwCmdTimeoutMs ? n.timeoutMs : MwCmdTimeoutMs);
    n.posted = true;
    hwWrite(MW8897_SCRATCH_4, (UInt32)rpa);
    hwWrite(MW8897_SCRATCH_5, (UInt32)(rpa >> 32));
    hwWrite(MW8897_SCRATCH_0, (UInt32)cpa);
    hwWrite(MW8897_SCRATCH_1, (UInt32)(cpa >> 32));
    hwWrite(MW8897_SCRATCH_2, len);
    ++q.issued;
    hwWrite(MW8897_CPU_INT_EVENT, MW8897_CPU_INTR_DOOR_BELL);

    return true;
}

// No command waiter may return while this object still refers to its
// stack node. Timeout leaves only the wire tag quarantined for late DMA.
void
Marvell8897::mwFinishLocked(bool success)
{
    MwCmdQueue &q = fSoftc.commands;
    MwCmdNode *n = q.current;
    if (!n) return;
    if (n->epoch != fSoftc.sta.session()) {
        ++fSoftc.sta.staleCmd;
        success = false;
    }
    n->ok = success;
    q.finish(*n);
    fSoftc.cmdInFlight = 0;
    IOLockWakeup(fSoftc.cmdLock, n, false);
    if (q.fenced || q.stopped) mwCancelPendingLocked();
    else if (q.count) mwSignalWork();
}

void
Marvell8897::mwAbortLocked()
{
    MwCmdQueue &q = fSoftc.commands;
    if (!q.current) return;
    MwCmdNode &n = *q.current;
    if (n.posted) {
        q.retire(n, n.started);
        ++fSoftc.cmdTimeouts;
    }
    ++q.aborted;
    mwFinishLocked(false);
}

bool
Marvell8897::mwCommandBusy()
{
    IOLock *lock = fSoftc.cmdLock;
    if (!lock || !IOLockTryLock(lock)) return true;
    const bool busy = fSoftc.commands.busy();
    IOLockUnlock(lock);
    return busy;
}

// One bounded pass consumes one PCIe snapshot, resolves the previous
// transaction and posts at most one successor. No waiter polls registers.
void
Marvell8897::mwCommandPassLocked(bool probe)
{
    MwCmdQueue &q = fSoftc.commands;
    if (q.stopped || (fSoftc.resumeReinit && !fSoftc.resumeInitActive) ||
        !fSoftc.hwEnabled || fSoftc.radioDegraded || !fSoftc.rspDma) {
        mwAbortLocked();
        mwCancelPendingLocked();
        return;
    }
    const bool poll = probe && (!fSoftc.msi || fSoftc.irq.paused ||
        mwAbsMs() >= fSoftc.irq.nextProbeMs);
    if (poll) fSoftc.irq.nextProbeMs = mwAbsMs() + MW8897_RX_TICK_MS;
    const UInt32 st = mwDispatchPcie(poll);
    if (st == 0xffffffffu) {
        mwAbortLocked();
        mwCancelPendingLocked();
        return;
    }
    if (st & MW8897_HOST_INTR_CMD_DONE) {
        __sync_synchronize();
        const UInt8 *rsp = (const UInt8 *)fSoftc.rspDma->getBytesNoCopy();
        if (q.current) {
            MwCmdNode &n = *q.current;
            MwCmdReply &reply = *n.reply;
            const MwCmdMatch match = reply.capture(rsp, MwCmdUpload, n.tag);
            if (match == MwCmdValid) {
                if (n.tag.id == HOSTCMD_PS_MODE_ENH && n.action == MwSleepConfirm &&
                    fSoftc.psState == MW_PS_SLEEP_CONFIRM && !reply.result())
                    mwCompleteSleepConfirm();
                mwReleaseReplyDma();
                ++q.completed;
                const UInt32 elapsed = (UInt32)(mwAbsMs() - n.started);
                if (elapsed > q.maxLatencyMs) q.maxLatencyMs = elapsed;
                fSoftc.cmdTimeouts = 0;
                if (reply.result()) ++q.fwErrors;
                mwFinishLocked(true);
            } else {
                if (match == MwCmdWrongId) ++q.wrongId;
                else if (match == MwCmdWrongSeq) ++q.wrongSeq;
                else ++q.badLength;
                ++fSoftc.cmdMismatch;
            }
        } else if (q.fenced && q.acceptLate(rsp, MwCmdUpload)) {
            mwReleaseReplyDma();
            fSoftc.cmdTimeouts = 0;
        } else {
            ++q.unsolicited;
            if (!q.fenced) ++fSoftc.psSpurious;
        }
    }
    if (q.current && mwAbsMs() >= q.current->expires) mwAbortLocked();
    if (!q.current && q.count && !q.fenced && !q.stopped) {
        MwCmdNode &next = *q.pending[0];
        if (q.claim(next)) {
            fSoftc.cmdInFlight = 1;
            if (probe) ++q.dispatched;
            if (!mwPostCommand(next)) mwFinishLocked(false);
        }
    }
}

void
Marvell8897::mwServicePcie()
{
    IOLock *lock = fSoftc.cmdLock;
    if (!lock || !IOLockTryLock(lock)) return;
    MwCmdQueue &q = fSoftc.commands;
    bool diagnose = false;
    if (!q.stopped && !fSoftc.resumeReinit && fSoftc.rspDma) {
        mwCommandPassLocked(true);
        if (q.fenced && !q.recoveryPending && mwAbsMs() >= q.recoveryAt) {
            ++q.hardTimeouts;
            q.recoveryPending = true;
            diagnose = true;
        }
    }
    IOLockUnlock(lock);
    if (diagnose) {
        mwTrace("HostCmd timed out");
        mwFreezeCapture("HostCmd timeout");
    }
}



/*
 * Firmware download. Port of P3 downloadFirmware (Marvell8897.cpp:3883-3938).
 * The block length is dictated by SCRATCH_2 (the chip asks for a size), the
 * payload is padded to FW_BLOCK, and the doorbell write is followed by polling
 * CPU_INT_STATUS for the ACK. All bounds are P3's, including the retry cap.
 */
bool
Marvell8897::hwDownloadFirmware()
{
    if (fSoftc.fwDma == NULL)
        return false;
    UInt8 *buf = (UInt8 *)fSoftc.fwDma->getBytesNoCopy();
    const UInt64 pa = fSoftc.fwAddr ? fSoftc.fwAddr
                                    : fSoftc.fwDma->getPhysicalAddress();
    if (buf == NULL || (pa + MW8897_DMA_BUF) > 0xFFFFFFFFULL) {
        MWLOG("fw: DMA buffer unusable");
        return false;
    }

    hwWrite(MW8897_HOST_INT_MASK, 0);
    UInt32 offset = 0;
    int block = 0, retries = 0;
    const UInt32 dlStart = (UInt32)mwAbsMs();

    while (offset < kMw8897FwLen) {
        /* Hard wall-clock cap: the per-block waits add up to minutes on a
         * chip that is not there, and this path can run during boot. */
        if ((UInt32)mwAbsMs() - dlStart > 15000u) {
            MWLOG("fw: download aborted after 15 s at %u", offset);
            return false;
        }
        UInt32 len = 0;
        for (int t = 0; t < 100; t++) {
            len = hwRead(MW8897_SCRATCH_2);
            if (len) break;
            IODelay(20);
        }
        if (!len) { MWLOG("fw: no block length at %u", offset); return false; }
        if (len > MW8897_UPLD_SIZE) { MWLOG("fw: bad block length 0x%x", len); return false; }
        if (len & 1) {
            if (++retries > 2) { MWLOG("fw: CRC retry limit at %u", offset); return false; }
            continue;
        }
        retries = 0;

        UInt32 txlen = len;
        if (kMw8897FwLen - offset < txlen) txlen = (UInt32)(kMw8897FwLen - offset);
        UInt32 padded = ((txlen + MW8897_FW_BLOCK - 1) / MW8897_FW_BLOCK) * MW8897_FW_BLOCK;
        if (padded > MW8897_DMA_BUF) { MWLOG("fw: padded too large"); return false; }

        memcpy(buf, kMw8897Fw + offset, txlen);
        if (padded > txlen) memset(buf + txlen, 0, padded - txlen);
        __sync_synchronize();

        hwWrite(MW8897_SCRATCH_0, (UInt32)pa);
        hwWrite(MW8897_SCRATCH_1, (UInt32)(pa >> 32));
        hwWrite(MW8897_SCRATCH_2, padded);
        hwWrite(MW8897_CPU_INT_EVENT, MW8897_CPU_INTR_DOOR_BELL);

        UInt32 st = MW8897_CPU_INTR_DOOR_BELL;
        for (int t = 0; t < 100; t++) {
            st = hwRead(MW8897_CPU_INT_STATUS);
            if (!(st & MW8897_CPU_INTR_DOOR_BELL)) break;
            IODelay(20);
        }
        if (st & MW8897_CPU_INTR_DOOR_BELL) { MWLOG("fw: block %d not ACKed", block); return false; }

        offset += txlen;
        if (++block > 5000) { MWLOG("fw: too many blocks"); return false; }
    }
    MWLOG("fw: download complete %u bytes in %d blocks", offset, block);
    return true;
}

/* Port of P3 checkFirmwareReady (Marvell8897.cpp:3940-3954): mark the ready
 * cookie in SCRATCH_12, then wait for the chip to echo it in SCRATCH_3. */
bool
Marvell8897::hwWaitFirmwareReady()
{
    hwWrite(MW8897_HOST_INT_STATUS_MASK, MW8897_HOST_INTR_MASK);
    hwWrite(MW8897_SCRATCH_12, MW8897_FW_READY);
    UInt32 st = 0;
    int tries = 0;
    for (; tries < 300; tries++) {
        st = hwRead(MW8897_SCRATCH_3);
        if (st == MW8897_FW_READY) break;
        IOSleep(10);
    }
    MWLOG("fw: status 0x%08x after %d tries -> %s", st, tries,
          (st == MW8897_FW_READY) ? "READY" : "NOT READY");

    /*
     * Re-enable host interrupts. hwDownloadFirmware() writes 0xC34 = 0 before
     * the download and this HAL never restored it, so HOST_INT_MASK stayed 0
     * for the whole boot; 0xC3C written above is the status mask, a different
     * register. mwifiex_pcie_enable_host_int() writes HOST_INTR_MASK to 0xC34
     * once the firmware is ready and again after every command/event
     * completion (pcie.c). Without it the card's completion interrupts can be
     * gated, which is one candidate for "commands work during bring-up, then
     * stop once the interface reaches S_RUN".
     */
    if (st == MW8897_FW_READY)
        hwWrite(MW8897_HOST_INT_MASK, MW8897_HOST_INTR_MASK);

    return st == MW8897_FW_READY;
}

/*
 * Rings + DESC_DETAILS. Port of P3 setupRings (Marvell8897.cpp:1807-1888).
 * RX descriptors are filled before the firmware is told the ring base, because
 * the firmware may start DMA as soon as DESC_DETAILS is answered.
 */
bool
Marvell8897::hwSetupRings()
{
    /*
     * Allocate once. mwRadioRestart() calls this again after re-downloading
     * the firmware and must not leak a set of rings each time.
     */
    if (fSoftc.txRing == NULL)
        fSoftc.txRing  = hwAllocDma(MW8897_MAX_TXRX_BD * MW8897_TXRX_BD_SIZE);
    if (fSoftc.rxRing == NULL)
        fSoftc.rxRing  = hwAllocDma(MW8897_MAX_TXRX_BD * MW8897_TXRX_BD_SIZE);
    if (fSoftc.evtRing == NULL)
        fSoftc.evtRing = hwAllocDma(MW8897_MAX_EVT_BD_HW * MW8897_EVT_BD_SIZE);
    if (fSoftc.evtBufs == NULL)
        fSoftc.evtBufs = hwAllocDma(MW8897_MAX_EVT_BD_HW * MW8897_EVT_BUF_SIZE);
    if (fSoftc.rxBufs == NULL)
        fSoftc.rxBufs = hwAllocDma(MW8897_MAX_TXRX_BD * MW8897_RX_BUF_SIZE);
    /*
     * One 4 KiB buffer per TX slot, allocated once (mwifiex tx_buf_list[],
     * pcie.h:200). This is what replaces the per-frame IOBufferMemoryDescriptor
     * + IODMACommand of the P3-shaped path.
     */
    if (!fSoftc.txWork)
        fSoftc.txWork = (MwTxBatch *)IOMalloc(sizeof(MwTxBatch));
    if (!fSoftc.txWork) return false;
    fSoftc.txWork->reset(fSoftc.sta.session());
    fSoftc.sta.clearRing();
    if (!fSoftc.rxStage)
        fSoftc.rxStage = (UInt8 *)IOMalloc(MwRxSlots * MW8897_RX_BUF_SIZE);
    if (!fSoftc.rxStage || !fSoftc.chPtrLock) return false;
    fSoftc.irq.rxHead = fSoftc.irq.rxTail = 0;
    fSoftc.irq.paused = false;
    fSoftc.sta.bgArmed = 0;
    if (fSoftc.txBufs == NULL)
        fSoftc.txBufs = hwAllocDma(MW8897_MAX_TXRX_BD * MW8897_TX_DMA);
    if (!fSoftc.txRing || !fSoftc.rxRing || !fSoftc.evtRing ||
        !fSoftc.evtBufs || !fSoftc.rxBufs || !fSoftc.txBufs) {
        MWLOG("rings: allocation failed");
        return false;
    }

    UInt8 *tx = (UInt8 *)fSoftc.txRing->getBytesNoCopy();
    UInt8 *rx = (UInt8 *)fSoftc.rxRing->getBytesNoCopy();
    UInt8 *ev = (UInt8 *)fSoftc.evtRing->getBytesNoCopy();
    UInt8 *eb = (UInt8 *)fSoftc.evtBufs->getBytesNoCopy();
    UInt8 *rb = (UInt8 *)fSoftc.rxBufs->getBytesNoCopy();
    UInt8 *tb = (UInt8 *)fSoftc.txBufs->getBytesNoCopy();
    /*
     * STAGE 1 (2026-10-31 21:2x): only the RX ring and the RX buffers are
     * mapped, because those are the ones that can be verified on their own
     * (`rx.fed` plus the VT-d fault counter). Everything else stays on physical
     * addresses for now; the rest of the DMA sites follow once this works.
     */
    hwMapDma(fSoftc.rxRing, &fSoftc.rxRingMap, &fSoftc.rxRingAddr);
    hwMapDma(fSoftc.rxBufs, &fSoftc.rxBufsMap, &fSoftc.rxBufsAddr);
    MWLOG("dma: rx mapped=%u fallback=%u", fSoftc.dmaMapped, fSoftc.dmaFallback);

    const IOPhysicalAddress txp = fSoftc.txRingAddr ? fSoftc.txRingAddr
        : fSoftc.txRing->getPhysicalAddress();
    const IOPhysicalAddress rxp = fSoftc.rxRingAddr ? fSoftc.rxRingAddr
        : fSoftc.rxRing->getPhysicalAddress();
    const IOPhysicalAddress evp = fSoftc.evtRingAddr ? fSoftc.evtRingAddr
        : fSoftc.evtRing->getPhysicalAddress();
    const IOPhysicalAddress ebp = fSoftc.evtBufsAddr ? fSoftc.evtBufsAddr
        : fSoftc.evtBufs->getPhysicalAddress();
    const IOPhysicalAddress rbp = fSoftc.rxBufsAddr ? fSoftc.rxBufsAddr
        : fSoftc.rxBufs->getPhysicalAddress();
    const IOPhysicalAddress tbp = fSoftc.txBufsAddr ? fSoftc.txBufsAddr
        : fSoftc.txBufs->getPhysicalAddress();

    if (!tx || !rx || !ev || !eb || !rb || !tb) {
        MWLOG("rings: getBytesNoCopy failed");
        return false;
    }

    memset(tx, 0, MW8897_MAX_TXRX_BD * MW8897_TXRX_BD_SIZE);
    memset(rx, 0, MW8897_MAX_TXRX_BD * MW8897_TXRX_BD_SIZE);
    memset(ev, 0, MW8897_MAX_EVT_BD_HW * MW8897_EVT_BD_SIZE);
    for (UInt32 i = 0; i < fSoftc.evtBdCount; i++) {
        MwEvtDesc *d = (MwEvtDesc *)(ev + i * MW8897_EVT_BD_SIZE);
        d->paddr = ebp + i * MW8897_EVT_BUF_SIZE;
        d->len   = MW8897_EVT_BUF_SIZE;
        d->flags = 0;
    }
    memset(rb, 0, MW8897_MAX_TXRX_BD * MW8897_RX_BUF_SIZE);
    memset(tb, 0, MW8897_MAX_TXRX_BD * MW8897_TX_DMA);
    MWLOG("rings: tx pool %u x %u B at 0x%llx", (unsigned)MW8897_MAX_TXRX_BD,
          (unsigned)MW8897_TX_DMA, (unsigned long long)tbp);
    for (UInt32 i = 0; i < MW8897_MAX_TXRX_BD; i++) {
        MwPfuDesc *d = (MwPfuDesc *)(rx + i * MW8897_TXRX_BD_SIZE);
        d->paddr    = rbp + i * MW8897_RX_BUF_SIZE;
        d->len      = MW8897_RX_BUF_SIZE;
        d->frag_len = MW8897_RX_BUF_SIZE;
        d->offset   = 0;
        d->flags    = MW8897_RX_BD_FLAGS;
    }
    __sync_synchronize();

    /*
     * Hand the descriptor image to the mapper: with an IOVA the device may be
     * reading a bounce copy, so the host's writes have to be pushed through the
     * command (IODMACommand contract) or it sees stale descriptors.
     */
    if (fSoftc.rxRingMap != NULL)
        fSoftc.rxRingMap->writeBytes(0, rx,
            MW8897_MAX_TXRX_BD * MW8897_TXRX_BD_SIZE);

    MwPcieDetails det;
    memset(&det, 0, sizeof(det));
    det.txbd_addr_lo  = (UInt32)txp;
    det.txbd_addr_hi  = (UInt32)(txp >> 32);
    det.txbd_count    = MW8897_MAX_TXRX_BD;
    det.rxbd_addr_lo  = (UInt32)rxp;
    det.rxbd_addr_hi  = (UInt32)(rxp >> 32);
    det.rxbd_count    = MW8897_MAX_TXRX_BD;
    det.evtbd_addr_lo = (UInt32)evp;
    det.evtbd_addr_hi = (UInt32)(evp >> 32);
    det.evtbd_count   = fSoftc.evtBdCount;

    if (fSoftc.sleepCookie == NULL)
        fSoftc.sleepCookie = hwAllocDma(16);
    if (fSoftc.sleepCookie) {
        /*
         * mwifiex initialises the cookie to FW_AWAKE_COOKIE (pcie.c:1260-1263)
         * and only ever accesses the chip while it still reads back as awake.
         * A zeroed buffer cannot distinguish "asleep" from "never written".
         */
        memset(fSoftc.sleepCookie->getBytesNoCopy(), 0, 16);
        *(volatile UInt32 *)fSoftc.sleepCookie->getBytesNoCopy() =
            MW8897_FW_AWAKE_COOKIE;
        det.sleep_cookie_addr_lo = (UInt32)fSoftc.sleepCookie->getPhysicalAddress();
        det.sleep_cookie_addr_hi = 0;   /* 32-bit device */
    }

    /*
     * Windows sends this body as 36 bytes with no sleep cookie (fn-pciecfg);
     * mainline Linux sends 44 including the cookie. Both are valid requests,
     * so the width is a boot-arg rather than a rebuild.
     */
    const UInt16 detLen = fSoftc.reDesc36 ? 36 : (UInt16)sizeof(det);

    MwCmdReply resp;
    UInt16 size = 0, result = 0;
    if (!hwSendCommand(HOSTCMD_PCIE_DESC_DETAILS, 1, detLen, &det, 500,
                       resp, &size, &result)) {
        MWLOG("rings: desc_details got no response");
        return false;
    }
    MWLOG("rings: desc_details size=%u result=0x%04x evtbd=%u body=%u",
          size, result, fSoftc.evtBdCount, detLen);
    return result == 0;
}

/*
 * Event ring drain. Port of P3 pollEvents (Marvell8897.cpp:3538-3631), including
 * the 0x80 roll bit: the firmware/host event pointers are 4-bit indices plus a
 * phase bit, so comparing them as plain counters would either spin forever or
 * stop early. Bounds on the descriptor's paddr are added here (P3 trusted it;
 * a stale descriptor would be a wild pointer).
 */
/*
 * Freeze snapshot (2026-11-08).
 *
 * The open question is why the firmware's data engine stops producing frames
 * while its command CPU keeps answering. Host-side counters already say *that*
 * it happened; what a firmware person needs is the *state*: the SCRATCH
 * registers (command buffer address/size, firmware status, event ring
 * pointers), the interrupt registers, and the last few events the firmware
 * raised - captured at the instant the driver declares the loss, before any
 * rebuild touches the chip.
 *
 * Everything lives in one static buffer (single instance, see sMwInstance) and
 * is published as OSData, because a kext cannot write to disk. Bounded by
 * construction: 24 registers, 64 pointer samples, 8 events, no allocation on
 * the sampling path, one capture per freeze episode.
 */
static struct {
    volatile UInt32 seq;                 /* bumped per capture */
    UInt64          ms;                  /* absolute time of the capture */
    char            reason[48];
    UInt32          regN;
    UInt32          regAddr[MW_FRZ_REGS];
    UInt32          regVal[MW_FRZ_REGS];
    UInt32          histN;               /* samples written (<= MW_FRZ_HIST) */
    UInt32          histIdx;             /* next slot */
    UInt32          hist[MW_FRZ_HIST][8];/* ms, rxWr, rxRd, txWr, txRd, txSent, rxFrames, flags */
    UInt32          evtN;
    UInt32          evtIdx;
    UInt32          evtMs[MW_FRZ_EVT];
    UInt32          evtId[MW_FRZ_EVT];
    UInt32          evtLen[MW_FRZ_EVT];
    UInt32          evtBody[MW_FRZ_EVT][4];   /* first 16 bytes */
} gFrz;

/* Published-once bookkeeping, so the 2 s status publish does not reallocate. */
static UInt32 gFrzPublishedSeq;

/*
 * Firmware dump buffer (2026-11-10). Static on purpose: the capture runs from
 * the watchdog, so it must not allocate, and 64 KB of BSS in a 16 MB kext is
 * cheaper than any allocation on a path that is already dealing with a wedged
 * chip. Capacity is the byte budget's hard ceiling.
 */
static UInt8  gFwDump[MW8897_FW_DUMP_CAP];
static UInt32 gFwDumpPublishedSeq;

/*
 * Pointer history, sampled by the service loop. Cheap on purpose: everything it
 * needs is already in the softc except the two chip pointers, which the loop has
 * just read.
 */
void
Marvell8897::mwFreezeSample()
{
    const UInt32 i = gFrz.histIdx & (MW_FRZ_HIST - 1);
    UInt32 flags = 0;
    if (fSoftc.cmdInFlight)      flags |= 1u;
    if (fSoftc.radioDegraded)    flags |= 2u;
    if (fSoftc.assocAid != 0)    flags |= 4u;
    if (fSoftc.linkLostPending)  flags |= 8u;

    gFrz.hist[i][0] = (UInt32)(mwAbsMs() & 0xFFFFFFFFu);
    gFrz.hist[i][1] = fSoftc.rxWr;
    gFrz.hist[i][2] = fSoftc.rxRd;
    gFrz.hist[i][3] = fSoftc.txWr;
    gFrz.hist[i][4] = fSoftc.txRd;
    gFrz.hist[i][5] = fSoftc.txSent;
    gFrz.hist[i][6] = fSoftc.rxFrames;
    gFrz.hist[i][7] = flags;
    gFrz.histIdx = (i + 1);
    if (gFrz.histN < MW_FRZ_HIST)
        gFrz.histN++;
}

void
Marvell8897::mwFreezeCapture(const char *reason)
{
    static const UInt32 kRegs[] = {
        MW8897_SCRATCH_0, MW8897_SCRATCH_1, MW8897_SCRATCH_2, MW8897_SCRATCH_3,
        MW8897_CPU_INT_EVENT, MW8897_CPU_INT_STATUS,
        MW8897_HOST_INT_STATUS, MW8897_HOST_INT_MASK,
        MW8897_HOST_INT_STATUS_MASK,
        MW8897_RX_WR_PTR, MW8897_TX_RX_PTR,
        MW8897_SCRATCH_4,         /* 0xCD0 cmd/rsp address lo              */
        MW8897_SCRATCH_4 + 0x04,  /* 0xCD4                                 */
        MW8897_SCRATCH_4 + 0x08,  /* 0xCD8                                 */
        MW8897_SCRATCH_4 + 0x0C,  /* 0xCDC                                 */
        MW8897_SCRATCH_4 + 0x10,  /* 0xCE0                                 */
        MW8897_SCRATCH_4 + 0x14,  /* 0xCE4                                 */
        MW8897_SCRATCH_10,        /* 0xCE8 host event read pointer         */
        MW8897_SCRATCH_11,        /* 0xCEC firmware event write pointer    */
        MW8897_SCRATCH_12,        /* 0xCF0 driver-ready                    */
        MW8897_SCRATCH_12 + 0x08, /* 0xCF8                                 */
        MW8897_SCRATCH_15,        /* 0xCFC                                 */
        MW8897_SCRATCH_3          /* repeated on purpose: last in the dump */
    };

    if (gFrz.seq >= 8)      /* bounded per boot: 8 freezes is already a lot */
        return;

    gFrz.ms = mwAbsMs();
    gFrz.regN = 0;
    for (unsigned i = 0; i < sizeof(kRegs) / sizeof(kRegs[0]) && i < MW_FRZ_REGS; i++) {
        gFrz.regAddr[i] = kRegs[i];
        gFrz.regVal[i]  = hwRead(kRegs[i]);
        gFrz.regN++;
    }
    /*
     * Reason string, copied by hand: this path runs from the watchdog and must
     * not depend on printf formatting or allocate.
     */
    unsigned n = 0;
    if (reason != NULL) {
        while (reason[n] != '\0' && n + 1 < sizeof(gFrz.reason)) {
            gFrz.reason[n] = reason[n];
            n++;
        }
    }
    gFrz.reason[n] = '\0';
    gFrz.evtN = (gFrz.evtN > MW_FRZ_EVT) ? MW_FRZ_EVT : gFrz.evtN;
    __sync_synchronize();
    gFrz.seq = gFrz.seq + 1;
    MWLOG("freeze: snapshot #%u captured (%s, rxWr=0x%x txWr=0x%x rxFrames=%u txSent=%u)",
          (unsigned)gFrz.seq, gFrz.reason, fSoftc.rxWr, fSoftc.txWr,
          (unsigned)fSoftc.rxFrames, (unsigned)fSoftc.txSent);
    mwTrace("freeze snapshot");

    /*
     * The 16 fixed words first: the cheapest cross-check, and it must run
     * before the scan below occupies the command channel. It used to be called
     * only from the data-loss ladder, which meant the frzstall capture (the
     * one that actually fires first) carried no memory read at all - measured
     * 2026-11-21 13:18, the first real stall produced two captures with no
     * probe because of that.
     */
    mwMemProbe(reason != NULL ? reason : "freeze");

    /*
     * Link power state at the moment of the capture: read-only config space,
     * and the one measurement that says whether ASPM L1/L1.x was in play.
     */
    mwAspmSurvey(reason != NULL ? reason : "freeze");

    /*
     * Chunked ITCM scan first (memscan=1): it asks the command CPU which words
     * changed, which is the one question the 0xCF4 dump cannot answer once the
     * firmware stops serving it. Read-only, bounded by memscan_capture ms.
     */
    mwMemScanCapture(reason != NULL ? reason : "freeze");

    /*
     * Firmware memory dump, last in the capture and before any rebuild: this is
     * the only moment when the chip still holds the state that killed it. Off
     * unless the tune file set fwdump=<bytes>, and bounded inside.
     */
    mwFwDumpCapture(reason != NULL ? reason : "freeze");
}

/*
 * Firmware memory dump, a bounded port of mwifiex_pcie_rdwr_firmware() and
 * mwifiex_pcie_fw_dump() (pcie.c:2650-2790).
 *
 * Why this exists: every register the driver can read is identical on a healthy
 * and a wedged link (measured 2026-11-10, artifacts/freeze/freeze-probe-1-200107.txt
 * vs the freeze snapshots), and the wedge follows wall-clock time rather than
 * frame count. The only remaining host-side source of truth is the firmware's
 * own memory, which this firmware offers through the scratch window.
 *
 * Return: 0 = failed, 1 = ready (0xFF seen), 2 = this region is complete
 * (its 0xF0+idx done flag seen).
 */
UInt32
Marvell8897::mwFwDumpRdwr(UInt8 doneFlag)
{
    if (hwRead(MW8897_SCRATCH_3) != MW8897_FW_READY)
        return 0;
    hwWrite(MW8897_FW_DUMP_CTRL, MW8897_FW_DUMP_HOST_READY);

    for (UInt32 tries = 0; tries < MW8897_FW_DUMP_POLL; tries++) {
        UInt8 ctrl = 0;
        if (!hwReadByte(MW8897_FW_DUMP_CTRL, &ctrl))
            return 0;
        if (ctrl == MW8897_FW_DUMP_DONE)
            return 1;
        if (doneFlag != 0 && ctrl == doneFlag)
            return 2;
        /*
         * mwifiex re-writes 0xEE whenever the firmware replaced the value with
         * something else (it consumed the previous handshake).
         */
        if (ctrl != MW8897_FW_DUMP_HOST_READY)
            hwWrite(MW8897_FW_DUMP_CTRL, MW8897_FW_DUMP_HOST_READY);
        IODelay(150);           /* mwifiex usleep_range(100, 200) */
    }
    return 0;
}

/*
 * Pull firmware memory into gFwDump. Called once per declared data-path loss
 * (before any rebuild touches the chip) and by the fwdumptest trigger.
 *
 * Bounded three ways - bytes (fwDumpBudget), rounds (MW8897_FW_DUMP_ROUNDS) and
 * wall clock (MW8897_FW_DUMP_MS) - because a wedged firmware can make every
 * handshake cost its full 100-try poll, and AGENTS.md rule 11 does not allow an
 * unbounded or minutes-long loop on the service path. A truncated dump is still
 * useful: the regions are emitted in the firmware's own order, ITCM first.
 */
void
Marvell8897::mwFwDumpCapture(const char *why)
{
    fSoftc.fwDumpBytes = 0;
    fSoftc.fwDumpRegions = 0;
    fSoftc.fwDumpStatus = 0;
    fSoftc.fwdDumpCount = 0;
    for (UInt32 i = 0; i < 16; i++)
        fSoftc.fwdDumpSize[i] = 0;

    if (fSoftc.fwDumpBudget == 0 || fSoftc.fwDumpBudget > MW8897_FW_DUMP_CAP)
        return;

    const UInt64 t0 = mwAbsMs();
    UInt32 st = mwFwDumpRdwr(0);
    if (st != 1) {
        fSoftc.fwDumpStatus = 2;
        MWLOG("fwdump: firmware did not enter dump mode (%s)", why);
        mwTrace("fwdump fail");
        fSoftc.fwDumpSeq++;
        return;
    }

    UInt8 nreg = 0;
    if (!hwReadByte(MW8897_FW_DUMP_START, &nreg)) {
        fSoftc.fwDumpStatus = 2;
        fSoftc.fwDumpSeq++;
        return;
    }
    /* mwifiex: a count of 0 means one W8997-style single region. */
    const UInt32 regions = (nreg == 0) ? 1u : (UInt32)nreg;
    fSoftc.fwDumpRegions = regions;
    fSoftc.fwdDumpCount = nreg;      /* as returned, before the 0-means-1 rule */

    bool stopped = false;
    for (UInt32 idx = 0; idx < regions && !stopped; idx++) {
        UInt32 size = MW8897_FW_DUMP_MAX_MEMSIZE;
        if (nreg != 0) {
            if (mwFwDumpRdwr(0) != 1) {
                stopped = true;
                break;
            }
            size = 0;
            for (UInt32 i = 0; i < 4; i++) {
                UInt8 b = 0;
                if (!hwReadByte(MW8897_FW_DUMP_START + i, &b)) {
                    size = 0;
                    break;
                }
                size |= (UInt32)b << (i * 8);
            }
        }
        if (idx < 16)
            fSoftc.fwdDumpSize[idx] = size;
        if (size == 0) {
            /* "Firmware dump Finished!" - the documented end marker. */
            hwWrite(MW8897_FW_DUMP_CTRL, MW8897_FW_DUMP_READ_DONE);
            break;
        }

        const UInt8 done = (UInt8)(MW8897_FW_DUMP_DONE_BASE + idx);
        for (UInt32 round = 0; round < MW8897_FW_DUMP_ROUNDS; round++) {
            st = mwFwDumpRdwr(done);
            if (st == 0) {
                stopped = true;
                break;
            }
            for (UInt32 off = MW8897_FW_DUMP_START;
                 off <= MW8897_FW_DUMP_END; off++) {
                UInt8 b = 0;
                if (!hwReadByte(off, &b)) {
                    stopped = true;
                    break;
                }
                if (fSoftc.fwDumpBytes < fSoftc.fwDumpBudget &&
                    fSoftc.fwDumpBytes < MW8897_FW_DUMP_CAP)
                    gFwDump[fSoftc.fwDumpBytes++] = b;
            }
            if (st == 2)                  /* region complete */
                break;
            if (fSoftc.fwDumpBytes >= fSoftc.fwDumpBudget) {
                stopped = true;           /* byte budget reached */
                break;
            }
            if ((mwAbsMs() - t0) >= MW8897_FW_DUMP_MS) {
                stopped = true;           /* wall-clock budget reached */
                break;
            }
        }
        if (stopped)
            break;
    }

    fSoftc.fwDumpStatus = (fSoftc.fwDumpBytes > 0) ? 1 : 2;
    fSoftc.fwDumpSeq++;
    MWLOG("fwdump: %u bytes from %u region(s), status=%u%s (%s)",
          (unsigned)fSoftc.fwDumpBytes, (unsigned)regions,
          (unsigned)fSoftc.fwDumpStatus, stopped ? ", truncated" : "", why);
    mwTrace("fwdump captured");
}

// Marvell fw.h: packed LE fields, starting after the event cause.
// This observer never touches a reorder table from a command wait loop.
static inline UInt16
mwBaLE16(const UInt8 *p)
{
    return (UInt16)(p[0] | ((UInt16)p[1] << 8));
}

static inline void
mwCopyEthernet(UInt8 *dst, const UInt8 *frame, UInt32 len, bool snap)
{
    if (snap) {
        memcpy(dst, frame, 12);
        memcpy(dst + 12, frame + 20, len - 12);
    } else {
        memcpy(dst, frame, len);
    }
}

// mwifiex 11n.c: never turn an explicit refusal into another ADDBA.
// Preserve a single recovery opportunity for a transport failure as well.
static inline bool
mwBaRetryable(bool sent, bool valid, UInt8 result, bool retried)
{
    return (!sent && !retried) || (valid && result == MW8897_BA_RESULT_TIMEOUT);
}

static UInt32
mwTxBaCandidates(UInt32 seen, UInt32 done, UInt32 needReply)
{
    const UInt32 allowed = (1u << MW8897_BA_FIRST_VOICE_TID) - 1u;
    return seen & ~(done | needReply) & allowed;
}

static inline bool
mwScanBlocked(bool associated, bool portOpen, bool keysReady,
              bool cmdBusy, bool rxBaPending, bool txBaPending)
{
    return associated && (!portOpen || !keysReady || cmdBusy || rxBaPending || txBaPending);
}

static bool
mwBaObserveEvent(MwBaDiag *stats, UInt32 id, const UInt8 *body, UInt32 n)
{
    if (id == 0x034 || id == 0x037) {
        // host_cmd_ds_11n_delba and host_cmd_ds_11n_batimeout differ.
        if (n < (id == 0x034 ? 12u : 8u))
            return false;
        const UInt32 tid = id == 0x034 ? mwBaLE16(body + 7) >> 12 : body[0];
        if (tid >= MW8897_RX_REOR_TIDS)
            return false;
        MwBaDiag &d = stats[tid];
        if (id == 0x034) d.delba++;
        else d.timeout++;
        if (n < 16) d.shortTeardown++; // below existing handler threshold
        return true;
    }
    if (id != 0x059 || n == 0)
        return false;
    // mwifiex_ie_types_rxba_sync: TLV 0x0199, peer[6], tid, reserved,
    // seq_num, bitmap_len, bitmap. Cap diagnostic work even for bad firmware.
    for (unsigned j = 0; j < MW8897_RX_REOR_TIDS && n; ++j) {
        if (n < 16 || mwBaLE16(body) != 0x0199)
            return false;
        const UInt32 size = 4u + mwBaLE16(body + 2);
        const UInt32 tid = body[10], bytes = mwBaLE16(body + 14);
        if (size > n || size < 16 || bytes > size - 16 ||
            bytes > 32 || tid >= MW8897_RX_REOR_TIDS)
            return false;
        MwBaDiag &d = stats[tid];
        d.syncTlvs++;
        for (UInt32 i = 0; i < bytes; ++i) {
            const UInt32 b = body[16 + i];
            const UInt32 pairs = b - ((b >> 1) & 0x55u);
            const UInt32 sums = (pairs & 0x33u) + ((pairs >> 2) & 0x33u);
            d.syncBits += (sums + (sums >> 4)) & 15u;
        }
        body += size;
        n -= size;
    }
    return n == 0;
}

static void
mwBaObserveReply(MwBaDiag &d, UInt16 requested, UInt16 sent,
                 const UInt8 *body, UInt16 size)
{
    d.reqParam = requested;
    d.sentParam = sent;
    if (!body || size < sizeof(MwAddbaRsp) ||
        size > MW8897_UPLD_SIZE - MW8897_INTF_HDR - sizeof(MwHostCmdHdr)) {
        d.shortReply++;
        return;
    }
    d.replies++;
    d.result = body[0];
    d.status = mwBaLE16(body + 8);
    d.replyParam = mwBaLE16(body + 10);
}

UInt32
Marvell8897::hwPollEventsOwned(bool notified)
{
    if (fSoftc.evtRing == NULL || fSoftc.evtBufs == NULL)
        return 0;

    UInt8 *ring = (UInt8 *)fSoftc.evtRing->getBytesNoCopy();
    UInt8 *bufs = (UInt8 *)fSoftc.evtBufs->getBytesNoCopy();
    const IOPhysicalAddress ebp = fSoftc.evtBufsAddr ? fSoftc.evtBufsAddr
        : fSoftc.evtBufs->getPhysicalAddress();
    UInt32 count = fSoftc.evtBdCount;
    if (count < MW8897_MAX_EVT_BD || count > MW8897_MAX_EVT_BD_HW)
        count = MW8897_MAX_EVT_BD;
    if (ring == NULL || bufs == NULL)
        return 0;

    UInt32 wr = hwRead(MW8897_SCRATCH_11);
    UInt32 rd = fSoftc.evtRd;
    UInt32 handled = 0;

    while (handled < count) {
        bool diff = ((wr & MW8897_EVTBD_MASK) != (rd & MW8897_EVTBD_MASK));
        bool roll = ((wr & 0x80) == (rd & 0x80));
        if (!diff && !roll)
            break;
        UInt32 idx = rd & MW8897_EVTBD_MASK;
        if (idx >= count) {
            MWLOG("event: index %u outside %u descriptors", idx, count);
            break;
        }
        MwEvtDesc *d = (MwEvtDesc *)(ring + idx * MW8897_EVT_BD_SIZE);
        IOPhysicalAddress pa = d->paddr;
        if (pa != ebp + idx * MW8897_EVT_BUF_SIZE) {
            MWLOG("event: descriptor %u out-of-range paddr 0x%llx", idx,
                  (unsigned long long)pa);
            break;
        }
        UInt8 *buf   = bufs + idx * MW8897_EVT_BUF_SIZE;
        UInt16 len   = *(UInt16 *)(buf + 0);
        UInt16 type  = *(UInt16 *)(buf + 2);
        UInt32 cause = len >= 8 ? *(UInt32 *)(buf + 4) : 0;
        UInt32 eid   = cause & MW8897_EVENT_ID_MASK;

        if (len >= 8 && len <= MW8897_EVT_BUF_SIZE)
            mwStaEvent(eid, buf + 8, len - 8);
        bool baEventValid = false;
        if (eid == 0x059 || eid == 0x034 || eid == 0x037) {
            if (len < 8 || len > MW8897_EVT_BUF_SIZE ||
                !mwBaObserveEvent(fSoftc.baDiag, eid, buf + 8, len - 8u))
                fSoftc.baInvalidEvent++;
            else
                baEventValid = true;
        }
        if (baEventValid && eid == 0x059) {
            // Validation above covered the entire TLV chain. Defer delivery:
            // hwPollEvents can run inside the firmware command wait loop.
            const UInt8 *tlv = buf + 8;
            for (unsigned j = 0; j < 8 && tlv < buf + len; ++j) {
                const UInt8 tid = tlv[10];
                const MwRxReor &r = fSoftc.rxReor[tid];
                if (r.active && !memcmp(r.peer, tlv + 4, 6)) {
                    if (fSoftc.baSyncCount >= 8) {
                        fSoftc.baInvalidEvent++;
                        break;
                    }
                    MwBaSync &q = fSoftc.baSync[fSoftc.baSyncCount++];
                    q.tid = tid;
                    q.start = mwBaLE16(tlv + 12) & 0xfffu;
                    q.bytes = (UInt8)mwBaLE16(tlv + 14);
                    memcpy(q.bitmap, tlv + 16, q.bytes);
                }
                tlv += 4u + mwBaLE16(tlv + 2);
            }
        }
        fSoftc.evtCount++;
        if (fSoftc.evtCount <= 12)
            MWLOG("event: id=0x%03x len=%u type=%u", eid, len, type);

        /*
         * The firmware owns the 802.11 state machine, so it is also the only
         * one that notices a dead link: the host never sees the AP's beacons
         * (this is a fullmac) and every synthetic beacon we feed net80211 comes
         * from the last scan. Ignoring these events is why the UI showed full
         * bars after the AP was out of range and the interface never
         * disconnected or rescanned.
         *
         * IDs from mwifiex fw.h: EVENT_LINK_LOST 0x003,
         * EVENT_DEAUTHENTICATED 0x008, EVENT_DISASSOCIATED 0x009,
         * EVENT_PRE_BEACON_LOST 0x031.
         *
         * The actual state change runs from the service loop, not from here:
         * this function is also called from hwSendCommand()'s wait loop, where
         * touching net80211 state would be re-entrant.
         */
        /*
         * Keep the last few events for the freeze snapshot. Every event is
         * recorded, not just the interesting ones: after a freeze the question
         * is precisely what the firmware was saying just before it stopped, and
         * an event nobody classified (0x06a, 0x017, ...) is part of the answer.
         */
        {
            const UInt32 ei = gFrz.evtIdx & (MW_FRZ_EVT - 1);
            gFrz.evtMs[ei] = (UInt32)(mwAbsMs() & 0xFFFFFFFFu);
            gFrz.evtId[ei] = eid;
            gFrz.evtLen[ei] = len;
            for (unsigned b = 0; b < 4; b++) {
                const UInt32 off = 8u + b * 4u;
                gFrz.evtBody[ei][b] = (off + 4u <= len)
                    ? (UInt32)(buf[off] | (buf[off+1] << 8) |
                               (buf[off+2] << 16) | ((UInt32)buf[off+3] << 24))
                    : 0;
            }
            gFrz.evtIdx = ei + 1;
            if (gFrz.evtN < MW_FRZ_EVT)
                gFrz.evtN++;
        }

        if (eid == 0x003 || eid == 0x008 || eid == 0x009 || eid == 0x031) {
            if (eid != 0x031 || !fSoftc.linkLostPending) {
                fSoftc.linkLostPending = 1;
                fSoftc.linkLostEid = eid;
            }
            mwTrace(eid == 0x031 ? "beacon lost" : "fw link lost");
        }

        /*
         * Extended scan results (HostCmd 0x0107 -> EVENT 0x058).
         *
         * Event payload at buf+8: u8 more_event, u8 reserved[3], u16 buf_size,
         * u8 num_of_set, then buf_size bytes of BSS TLVs (mwifiex lays
         * struct mwifiex_event_scan_result over the 4-byte event cause at +4,
         * so its trailing fields start where our payload starts). The payload
         * is only collected here, never parsed: hwPollEvents also runs inside
         * hwSendCommand's wait loop, so parsing and mwFeedBeacon stay on the
         * refresh thread.
         */
        if (eid == MW8897_EVENT_BG_SCAN_REPORT && fSoftc.bgScanActive) {
            fSoftc.bgScanReports++;
            MWLOG("scan: bg scan report event (len=%u)", len);
        }
        if (eid == MW8897_EVENT_BG_SCAN_STOPPED && fSoftc.bgScanActive) {
            fSoftc.bgScanStops++;
            MWLOG("scan: bg scan stopped event (len=%u)", len);
        }
        if (eid == MW8897_EVENT_EXT_SCAN && fSoftc.extScanActive) {
            const UInt32 plen = (len > 8) ? (UInt32)(len - 8) : 0;
            if (plen >= 7) {
                const UInt8 *ep = buf + 8;
                if (fSoftc.extScanEvCount < 8) {
                    fSoftc.extScanEvCount++;
                    MWLOG("scan: ext event len=%u more=%u buf=%u sets=%u",
                          len, (unsigned)ep[0],
                          (unsigned)((UInt32)ep[4] | ((UInt32)ep[5] << 8)),
                          (unsigned)ep[6]);
                }
                if (fSoftc.extScanLen + plen <= sizeof(fSoftc.extScanBuf)) {
                    memcpy(fSoftc.extScanBuf + fSoftc.extScanLen, ep, plen);
                    fSoftc.extScanLen += plen;
                } else {
                    fSoftc.extScanOverflow++;
                }
                __sync_synchronize();
                if (ep[0] == 0)          /* more_event == 0: chunk done */
                    fSoftc.extScanFinal = 1;
            } else {
                MWLOG("scan: ext short event len=%u payload=%u", len, plen);
                fSoftc.extScanOverflow++;
                fSoftc.extScanFinal = 1;
            }
        }

        /*
         * Block-Ack setup (2026-11-02).
         *
         * The AP initiates A-MPDU with an ADDBA Request, which the firmware
         * hands to the host as EVENT_ADDBA carrying a
         * host_cmd_ds_11n_addba_req body, and the host is expected to answer
         * with HostCmd 0x00CF (mwifiex sta_event.c:969-974). Ignoring it - what
         * this HAL did until now - leaves the link with no BA session, i.e. one
         * MPDU and one ACK per frame, which is the measured ~7% efficiency.
         *
         * Only queued here: this function also runs inside hwSendCommand()'s
         * wait loop, where starting another command would re-enter.
         */
        if (eid == MW8897_EVENT_ADDBA && len >= 8 + 14 && len <= MW8897_EVT_BUF_SIZE &&
            fSoftc.assocAid && !fSoftc.sta.closing && !memcmp(buf + 9, fSoftc.sta.peer, 6)) {
            const UInt8 tid = (mwBaLE16(buf + 16) >> 2) & 15u;
            memcpy(fSoftc.addbaReq[tid], buf + 8, 14);
            fSoftc.addbaPending |= 1u << tid;
            fSoftc.addbaReqs++;
        }

        // DELBA describes the peer's direction, timeout our direction.
        if (baEventValid && eid == 0x034) {
            const UInt8 *b = buf + 8;
            const UInt16 param = mwBaLE16(b + 7);
            const UInt8 tid = (UInt8)(param >> 12);
            const bool rx = (param & 0x0800u) != 0;
            const UInt32 bit = 1u << tid;
            if (rx && tid < 8 && !memcmp(fSoftc.rxReor[tid].peer, b + 1, 6)) {
                fSoftc.baFlushMask |= bit;
                fSoftc.rxReorDelMask |= bit;
                fSoftc.sta.ba.release(tid, false);
            } else if (!rx && tid < 8 && !memcmp(fSoftc.sta.peer, b + 1, 6)) {
                fSoftc.sta.ba.release(tid, true);
                fSoftc.sta.baWatch.reset();
            }
        }

        /*
         * Events this HAL still does not act on (2026-11-18, task 6-3).
         *
         * These are counted, never handled - deliberately. The open question is
         * whether the firmware reports a power-state transition (PS_AWAKE /
         * PS_SLEEP), a TX-flow-control pause (TX_DATA_PAUSE) or a host-sleep
         * action request (HS_ACT_REQ) at the moment RX submission stops. Every
         * capture so far had no counter for them, so "the firmware never sent
         * one" and "it sent one and we ignored it" were indistinguishable.
         *
         * IDs and names come from two independent sources that agree: mwifiex
         * (reference/mwifiex/src/fw.h:533-591) and the Windows driver's event
         * dispatcher, which keys on 0x80000000|id (artifacts/windows-driver,
         * disassembled 2026-11-18: 0x8000000a/0b PS_AWAKE/PS_SLEEP,
         * 0x80000055 TX_DATA_PAUSE, 0x80000047 HS_ACT_REQ).
         *
         * Logging is bounded: first occurrence, then every 128th, so a firmware
         * that repeats one of these every tick cannot flood the kernel log.
         */
        switch (eid) {
        case 0x00a: fSoftc.evtPsAwake++;     break;
        case 0x00b: fSoftc.evtPsSleep++;     break;
        case 0x055: fSoftc.evtTxPause++;     break;
        case 0x047: fSoftc.evtHsAct++;       break;
        case 0x059: fSoftc.evtRxbaSync++;    break;
        case 0x02b: fSoftc.evtPortRelease++; break;
        case 0x017: fSoftc.evtWmm++;         break;
        default: break;
        }
        if (fSoftc.hsOn || fSoftc.autoDsOn || fSoftc.psModeOn)
            mwPsEvent(eid);
        if (eid == 0x00a || eid == 0x00b || eid == 0x055 || eid == 0x047) {
            const UInt32 seen = (eid == 0x00a) ? fSoftc.evtPsAwake :
                                (eid == 0x00b) ? fSoftc.evtPsSleep :
                                (eid == 0x055) ? fSoftc.evtTxPause
                                               : fSoftc.evtHsAct;
            if (seen == 1 || (seen & 0x7f) == 0) {
                const char *what = (eid == 0x00a) ? "PS_AWAKE" :
                                   (eid == 0x00b) ? "PS_SLEEP" :
                                   (eid == 0x055) ? "TX_DATA_PAUSE"
                                                  : "HS_ACT_REQ";
                MWLOG("event: id=0x%03x %s seen %u time(s)",
                      eid, what, (unsigned)seen);
            }
        }

        d->paddr = 0;
        d->len   = 0;
        d->flags = 0;
        UInt32 next = (rd + 1) & MW8897_EVTBD_MASK;
        UInt32 rb   = rd & 0x80;
        if (next >= count) {
            next = 0;
            rb ^= 0x80;
        }
        rd = rb | next;
        handled++;
        d->paddr = pa;                  /* descriptor back for firmware reuse */
        d->len   = MW8897_EVT_BUF_SIZE;
    }

    if (handled) {
        /* mwifiex ack order: publish the host read pointer, then complete. */
        hwWrite(MW8897_SCRATCH_10, rd);
        hwWrite(MW8897_CPU_INT_EVENT, MW8897_CPU_INT_EVENT_DONE);
        fSoftc.evtRd = rd;
    } else if (notified) {
        // pcie.c:1903: empty EVENT_RDY still requires EVENT_DONE.
        hwWrite(MW8897_CPU_INT_EVENT, MW8897_CPU_INT_EVENT_DONE);
    }
    return handled;
}

/*
 * Answer an ADDBA Request: HostCmd 0x00CF, port of
 * mwifiex_cmd_11n_addba_rsp (11n_rxreorder.c:452-520) and of its call site in
 * mwifiex sta_event.c:969-974.
 *
 * Why this matters: without a Block-Ack session the downlink can only carry
 * single MPDUs, each with its own ACK and backoff - the ~7 % airtime efficiency
 * measured at both 2.4 and 5 GHz on 2026-11-02. The window is clamped to this
 * HAL's RX ring depth (32 descriptors) instead of mwifiex's 64
 * (MWIFIEX_STA_AMPDU_DEF_RXWINSIZE): the firmware cannot hold more frames than
 * the ring has buffers, so a larger window could only stall it.
 *
 * Runs on the service thread with no command in flight.
 */
bool
Marvell8897::mwHandleAddba()
{
    UInt8 index = 0;
    for (; index < 16 && !(fSoftc.addbaPending & (1u << index)); ++index) {}
    if (index == 16) return false;
    UInt8 r[14];
    memcpy(r, fSoftc.addbaReq[index], sizeof(r));
    fSoftc.addbaPending &= ~(1u << index);
    if (!fSoftc.ic.ic_bss || memcmp(r + 1, fSoftc.ic.ic_bss->ni_bssid, 6))
        return false;
    MwAddbaRsp rsp;

    memset(&rsp, 0, sizeof(rsp));
    memcpy(rsp.peer_mac, r + 1, 6);        /* [0] is add_req_result */
    rsp.dialog_token = r[7];

    UInt16 param = (UInt16)(r[8] | (r[9] << 8));
    const UInt8 tid = (UInt8)((param >> 2) & 0xF);
    bool decline = tid >= MW8897_RX_REOR_TIDS || !(param & 2u) ||
                         !fSoftc.rxbaMode || (fSoftc.rxbaMode == 2 && tid != 0);
    rsp.status_code = decline ? MW8897_ADDBA_RSP_DECLINED : 0;
    const UInt16 requested = param;
    param = (UInt16)((param & 0x3fu) | (MW8897_RX_REOR_WIN << 6));
    if (!fSoftc.rxAmsduOn || tid >= MW8897_BA_FIRST_VOICE_TID) param &= (UInt16)~1u;
    rsp.block_ack_param_set = param;
    rsp.block_ack_tmo = (UInt16)(r[10] | (r[11] << 8));
    rsp.ssn           = (UInt16)(r[12] | (r[13] << 8));
    const UInt32 epoch = fSoftc.sta.session();
    if (!decline) {
        MwRxReor &previous = fSoftc.rxReor[tid];
        if (previous.active && memcmp(previous.peer, rsp.peer_mac, 6))
            mwRxReorDel(tid);
        mwRxReorCreate(tid, rsp.ssn & 0xfffu, MW8897_RX_REOR_WIN);
        if (!previous.active) {
            decline = true;
            rsp.status_code = MW8897_ADDBA_RSP_DECLINED;
        } else memcpy(previous.peer, rsp.peer_mac, 6);
    }

    MwCmdReply resp;
    UInt16 size = 0, result = 0;
    const bool sent = hwSendCommand(HOSTCMD_11N_ADDBA_RSP, 1, sizeof(rsp), &rsp,
                                    1000, resp, &size, &result);
    if (!sent || result != 0) {
        if (!decline) mwRxReorDel(tid);
        fSoftc.addbaRspFail++;
        MWLOG("addba: response %s (size=%u result=0x%04x)",
              sent ? "refused" : "no response", size, result);
        return false;
    }
    if (tid < MW8897_RX_REOR_TIDS)
        mwBaObserveReply(fSoftc.baDiag[tid], requested,
                         rsp.block_ack_param_set, resp.data(), size);
    if (decline) {
        fSoftc.addbaRefused++;
        if (fSoftc.addbaRefused <= 8) {
            MWLOG("addba: declined tid=%u dialog=%u (rxba=%u, status=37)",
                  (unsigned)tid, (unsigned)rsp.dialog_token,
                  (unsigned)fSoftc.rxbaMode);
        }
        mwRxReorDel(tid);
        mwTrace("addba declined");
        return true;
    }
    // Success of HostCmd does not imply the stream was accepted.
    if (!resp.data() || size < sizeof(MwAddbaRsp) ||
        size > MW8897_UPLD_SIZE - MW8897_INTF_HDR - sizeof(MwHostCmdHdr) ||
        resp.data()[0] || mwBaLE16(resp.data() + 8) || memcmp(resp.data() + 1, rsp.peer_mac, 6) ||
        (mwBaLE16(resp.data() + 10) & 0x3eu) != (param & 0x3eu) ||
        !fSoftc.sta.active(epoch) || resp.data()[7] != rsp.dialog_token ||
        (fSoftc.rxReorDelMask & (1u << tid))) {
        fSoftc.addbaRspFail++;
        mwRxReorDel(tid);
        return false;
    }
    const UInt16 accepted = mwBaLE16(resp.data() + 10);
    const UInt16 win = accepted >> 6;
    const UInt16 ssn = mwBaLE16(resp.data() + 14) & 0xfffu;
    MwRxReor &table = fSoftc.rxReor[tid];
    if (win && win <= MW8897_RX_REOR_WIN &&
        (win != table.winSize || ssn != (rsp.ssn & 0xfffu)))
        mwRxReorCreate(tid, ssn, win);
    if (!table.active || !win || win > MW8897_RX_REOR_WIN) {
        mwRxReorDel(tid);
        ++fSoftc.addbaRspFail;
        fSoftc.sta.ba.request(tid, false);
        return false;
    }
    fSoftc.sta.ba.release(tid, false);
    memcpy(table.peer, rsp.peer_mac, 6);
    table.nested = (accepted & param & 1u) != 0;
    if (++fSoftc.addbaRspOk <= 8)
        MWLOG("addba: accepted tid=%u win=%u ssn=%u nested=%u",
              (unsigned)tid, win, ssn, (unsigned)table.nested);
    return true;
}

/*
 * Originate a TX Block Ack (HostCmd 0x00CE), the uplink counterpart.
 *
 * The AP only asks for BA on its own downlink. For our uplink the host has to
 * open the session, which mwifiex does from the WMM queue as soon as a TID has
 * queued more than a few packets (wmm.c:1447-1457 -> mwifiex_send_addba,
 * 11n.c:576-632): param_set = (tid << 2) | (64 << 6) | IMMEDIATE_BLOCK_ACK(2),
 * timeout 0xffff, a non-zero dialog token. Without it the firmware can only
 * send single MPDUs on our side too - the uplink measured 1.0 frame per
 * doorbell and 0.35-0.47 MB/s.
 *
 * Runs on the service thread with no command in flight.
 */
bool
Marvell8897::mwSendTxAddba(UInt8 tid)
{
    struct ieee80211com *ic = &fSoftc.ic;
    if (tid >= MW8897_BA_FIRST_VOICE_TID || ic->ic_bss == NULL || !ic->ic_bss->ni_port_valid ||
        fSoftc.txBaDead || !fSoftc.txHt)
        return false;

    const UInt32 epoch = fSoftc.sta.session();
    MwAddbaReq req;
    memset(&req, 0, sizeof(req));
    memcpy(req.peer_mac, ic->ic_bss->ni_bssid, 6);
    /*
     * Dialog token: increment, skip 0 (mwifiex 11n.c:580,620-624).
     *
     * It used to be the constant 1. Reusing one token for every session and
     * every retry makes a new request indistinguishable from a duplicate of the
     * old one, on the AP side and inside the firmware alike - and a BA session
     * that the AP reads as a duplicate is exactly the state that leaves the
     * firmware's aggregation bookkeeping half-open.
     */
    if (++fSoftc.txBaDialog == 0)
        fSoftc.txBaDialog = 1;
    req.dialog_token = (UInt8)fSoftc.txBaDialog;
    req.block_ack_param_set = (UInt16)(((tid & 0x7u) << 2) |
                                       (64u << 6) |        /* TX window      */
                                       0x0002u);           /* immediate BA   */
    if (fSoftc.txAmsduOn && fSoftc.txAmsduLimit)
        req.block_ack_param_set |= 0x0001u;                /* A-MSDU inside  */
    req.block_ack_tmo = 0xFFFF;                            /* fw default     */
    req.ssn = 0;

    MwCmdReply resp;
    UInt16 size = 0, result = 0;
    if (fSoftc.sta.ba.retry & (1u << tid)) {
        fSoftc.txBaRetries++;
        fSoftc.sta.ba.retry &= ~(1u << tid);
    }
    const UInt32 bit = 1u << tid;
    if (memcmp(req.peer_mac, fSoftc.sta.peer, 6)) return false;
    fSoftc.sta.ba.admitted &= ~bit;
    fSoftc.sta.ba.negotiating |= bit;
    const bool sent = hwSendCommand(HOSTCMD_11N_ADDBA_REQ, 0, sizeof(req), &req,
                                    1000, resp, &size, &result);

    /*
     * Read the per-command result, not just the transport result.
     *
     * HostCmd_CMD_11N_ADDBA_REQ answers with host_cmd_ds_11n_addba_rsp
     * (fw.h:1714): byte 0 is add_rsp_result and byte 8 is status_code. Upstream
     * branches on both (11n.c:142-170): a non-zero status_code means the AP
     * refused, BA_RESULT_TIMEOUT (0x2) means "try again later", anything else
     * means "this stream is not allowed" and the table entry is dropped.
     *
     * This HAL only ever looked at the transport result, so a rejected session
     * counted as a success and stayed in the firmware - chapter and verse for
     * the 2026-11-02 experiment that associated fine and then could not DHCP.
     */
    if (!fSoftc.sta.active(epoch) || !(fSoftc.sta.ba.negotiating & bit)) return false;
    fSoftc.sta.ba.negotiating &= ~bit;
    const bool valid = sent && !result && resp.data() && size >= sizeof(MwAddbaRsp) &&
        size <= MW8897_UPLD_SIZE - MW8897_INTF_HDR - sizeof(MwHostCmdHdr) &&
        !memcmp(resp.data() + 1, req.peer_mac, 6) && resp.data()[7] == req.dialog_token;
    const UInt16 param = valid ? mwBaLE16(resp.data() + 10) : 0;
    fSoftc.sta.ba.done |= bit; // A successful request must not repeat next tick.
    if (!valid || resp.data()[0] || mwBaLE16(resp.data() + 8) ||
        (param & 0x3eu) != (req.block_ack_param_set & 0x3eu)) {
        fSoftc.txBaFail++;
        if (!sent) fSoftc.txBaNoReply++;
        else fSoftc.txBaRejected++;
        MWLOG("addba: tx tid=%u sent=%u valid=%u outer=%u result=%u status=%u",
              (unsigned)tid, sent ? 1u : 0u, valid ? 1u : 0u, (unsigned)result,
              valid ? (unsigned)resp.data()[0] : 255u,
              valid ? (unsigned)mwBaLE16(resp.data() + 8) : 65535u);
        if (!(fSoftc.sta.ba.retried & bit) && mwBaRetryable(sent, valid, valid ? resp.data()[0] : 255,
                          (fSoftc.sta.ba.retried & bit) != 0)) {
            // Re-enter via WMM's packet threshold, not a retry timer.
            fSoftc.sta.ba.retry |= bit;
            fSoftc.sta.ba.retried |= bit;
            fSoftc.sta.ba.retryAfter[tid] = mwAbsMs() + 1000;
            fSoftc.sta.ba.done &= ~bit;
            fSoftc.sta.ba.seen &= ~bit;
            fSoftc.sta.ba.packets[tid] = 0;
        }
        return false;
    }
    fSoftc.txBaOk++;
    fSoftc.sta.ba.live |= bit;
    if (param & req.block_ack_param_set & 1u) fSoftc.sta.ba.nested |= bit;
    else fSoftc.sta.ba.nested &= ~bit;
    fSoftc.sta.baWatch.reset();
    MWLOG("addba: tx tid=%u negotiated=0x%04x", (unsigned)tid, (unsigned)param);
    return true;
}

/*
 * Tear a TX BA session down (HostCmd 0x00CF with DELBA semantics is 0x00CE's
 * counterpart: mwifiex uses HostCmd_CMD_11N_DELBA, 11n.c:640-660).
 *
 * Upstream always cleans up: on a refused request, on EVENT_DELBA, on
 * BA_STREAM_TIMEOUT. This HAL had no such path, so a session the AP dropped
 * stayed in the firmware's table for the rest of the association.
 */
bool
Marvell8897::mwSendDelba(UInt8 tid, UInt8 initiator, UInt16 reason)
{
    struct ieee80211com *ic = &fSoftc.ic;
    if (ic->ic_bss == NULL)
        return false;

    const UInt32 epoch = fSoftc.sta.session();
    MwDelbaReq req;
    memset(&req, 0, sizeof(req));
    if (tid >= 8 || !fSoftc.sta.active(epoch)) return false;
    memcpy(req.peer_mac, fSoftc.sta.peer, 6);
    req.reason_code = reason;
    req.del_ba_param_set = (UInt16)((UInt16)(tid & 0x7u) << 12);   /* DELBA_TID_POS */
    if (initiator)
        req.del_ba_param_set |= 0x0800u;   /* DELBA_INITIATOR */

    MwCmdReply resp;
    UInt16 size = 0, result = 0;
    const bool sent = hwSendCommand(HOSTCMD_11N_DELBA, 1, sizeof(req), &req,
                                    1000, resp, &size, &result);
    const bool ok = fSoftc.sta.active(epoch) && sent && !result && resp.data() && size >= sizeof(req) &&
        !resp.data()[0] && !memcmp(resp.data()+1, req.peer_mac, 6) &&
        (mwBaLE16(resp.data()+7) & 0xf800u) == req.del_ba_param_set;
    if (ok) {
        fSoftc.sta.ba.release(tid, initiator != 0);
        if (initiator) fSoftc.sta.baWatch.reset();
    }
    MWLOG("addba: tx delba tid=%u initiator=%u %s (result=0x%04x)",
          (unsigned)tid, (unsigned)initiator, sent ? "sent" : "no response",
          (unsigned)result);
    return ok;
}


/**
 * React to a firmware link-loss event.
 *
 * Runs on the service thread with no command in flight. The firmware already
 * dropped the association on its side, so this only has to make the host agree:
 * close the port, drop the stale keys from our own state, take the link down
 * (that is what makes net80211/DLIL notice and what makes the UI stop showing
 * full bars), then start a fresh join for the configured SSID - which is also
 * the "scan on its own" behaviour that was missing.
 */
/*
 * The chip has just been initialised (power-on, reset or firmware re-download):
 * put every piece of host-side state back to what it is at bring-up, then let
 * net80211 rescan.
 *
 * The event read pointer is the part that matters. Upstream rebuilds the rings
 * in mwifiex_reinit_sw() for exactly this reason; here the phase bit is spelled
 * out at the bring-up site (see the evtRd comment in hwRadioBringUp): the ring
 * index carries a phase the firmware flips when it wraps, so a stale pointer
 * makes hwPollEventsOwned() report "no events" forever, the firmware never gets its
 * event ring acknowledged, and every command issued afterwards waits for a
 * completion that cannot arrive. That is what froze the machine on the AP join
 * after the first successful hibernation resume (2026-11-23 01:0x): the wake
 * path reset the RX pointer but kept evtRd from the previous boot.
 */
bool
Marvell8897::mwChipBackOnline()
{
    struct ieee80211com *ic = &fSoftc.ic;

    fSoftc.evtRd = 0x80;                 /* phase bit set at power-on */
    fSoftc.rxWr = fSoftc.rxWrLast = 0;
    fSoftc.rxRd = MW8897_RX_WRAP_BIT;    /* wrap marker set, as upstream */
    hwWrite(MW8897_SCRATCH_10, fSoftc.evtRd);


    mwStaSession(NULL);
    fSoftc.assocAid = 0;
    fSoftc.assocStatus = 0;
    /*
     * A freshly downloaded firmware starts both rings at zero, so the host
     * side has to follow. The restart pipeline already did this before
     * hwRadioBringUp(); the wake path now shares the same routine, and leaving
     * txWr at its pre-sleep value makes the first post-resume submission land
     * in a slot the new firmware does not expect (txRd never matches again).
     */
    fSoftc.txWr = 0;
    fSoftc.txRd = 0;
    fSoftc.txBatchOpen = false;
    fSoftc.txPending = 0;
    fSoftc.txStallTicks = 0;
    fSoftc.txStalled = false;
    fSoftc.sta.ba.reset();
    fSoftc.addbaPending = fSoftc.baSyncCount = fSoftc.baFlushMask = 0;
    fSoftc.rxReorDelMask = 0xFFu;   /* free reorder tables on the service thread */
    /* New link: start both stall windows from here. */
    fSoftc.rxProgressMs = fSoftc.msNow;
    fSoftc.rxProgressAbsMs = mwAbsMs();
    mwWpaForget();
    mwWpaSetPort(false);
    ieee80211_set_link_state(ic, LINK_STATE_DOWN);

    mwServicePcie();                  /* drop whatever the old session left */
    const bool ok = hwEnableDataPath();
    if (ok) {
        mwServicePcie();
        hwScan();
    }
    fSoftc.scanDone = true;
    if (ok && ic->ic_des_esslen > 0)
        hwStartJoinThread();
    return ok;
}


/*
 * Recovery state machine (2026-11-23).
 *
 * Windows' WDI power handler has three branches (FW still alive / FW gone /
 * device not accessible); mwifiex has one full reinit (mwifiex_reinit_sw) for
 * the reset/D3cold case.  This is the macOS equivalent: transport first, then
 * the firmware cookie decides between the alive path and the full cold path.
 * No MMIO/HostCmd is allowed before mwTransportUp() returns true.
 */
enum {
    MW_REC_ABSENT = 0,
    MW_REC_TRANSPORT,
    MW_REC_BOOTROM,
    MW_REC_FW_ALIVE,
    MW_REC_RINGS,
    MW_REC_DATA_PATH,
    MW_REC_MLME,
    MW_REC_DEGRADED
};
enum { MW_REC_T_RESUME = 1, MW_REC_T_RESTART = 2 };
enum { MW_FW_BOOTROM = 0, MW_FW_ALIVE = 1, MW_FW_ABSENT = 2 };

static const char *
mwRecName(UInt32 s)
{
    switch (s) {
    case MW_REC_ABSENT:     return "absent";
    case MW_REC_TRANSPORT:  return "transport";
    case MW_REC_BOOTROM:    return "bootrom";
    case MW_REC_FW_ALIVE:   return "fw-alive";
    case MW_REC_RINGS:      return "rings";
    case MW_REC_DATA_PATH:  return "data-path";
    case MW_REC_MLME:       return "mlme";
    case MW_REC_DEGRADED:   return "degraded";
    default:                return "?";
    }
}

void
Marvell8897::mwSetRecoveryState(UInt32 state)
{
    const bool changed = (fSoftc.recoveryState != state);
    fSoftc.recoveryState = state;
    if (changed)
        MWLOG("recover: state -> %s", mwRecName(state));
    if (fSoftc.dev != NULL)
        fSoftc.dev->setProperty("mw8897.recovery", mwRecName(state));
}

/*
 * Transport: config space -> BAR2 -> memory/bus master.  Always releases the
 * old mapping first, so a power cut that moved or cleared BAR2 cannot leave a
 * stale regs pointer behind.  hwBringUp() itself now clears hwEnabled on entry
 * and only sets it again on success.
 */
bool
Marvell8897::mwTransportUp()
{
    if (fSoftc.dev == NULL)
        return false;

    const UInt32 barNow =
        fSoftc.dev->configRead32(kIOPCIConfigBaseAddress2);
    /* FLR/SBR can leave BAR2 at 0x0000000c or any other non-zero value, not
     * only 0; the saved enumeration value is the only correct one. */
    if (fSoftc.bar2Base != 0 && barNow != fSoftc.bar2Base) {
        fSoftc.dev->configWrite32(kIOPCIConfigBaseAddress2, fSoftc.bar2Base);
        IOSleep(20);
    }
    if (fSoftc.bar2Map != NULL) {
        fSoftc.bar2Map->release();
        fSoftc.bar2Map = NULL;
    }
    fSoftc.regs = NULL;

    if (!hwBringUp(fSoftc.dev)) {
        fSoftc.hwEnabled = false;
        mwSetRecoveryState(MW_REC_ABSENT);
        return false;
    }
    mwSetRecoveryState(MW_REC_TRANSPORT);
    return true;
}

/*
 * Firmware cookie, after transport is known good.  This is the same signal as
 * Windows' 0xCFC/0xCF0 == 0xFEDCBA00 check and mwifiex's fw_status poll.
 */
UInt32
Marvell8897::mwFwState()
{
    UInt32 st = 0xFFFFFFFFu;
    for (UInt32 i = 0; i < 40; i++) {      /* 2 s, 50 ms steps */
        st = hwRead(MW8897_SCRATCH_3);
        if (st != 0xFFFFFFFFu)
            break;
        IOSleep(50);
    }
    if (st == 0xFFFFFFFFu)
        return MW_FW_ABSENT;
    if (st == MW8897_FW_READY)
        return MW_FW_ALIVE;
    return MW_FW_BOOTROM;
}

bool
Marvell8897::mwRecoverFail(const char *why)
{
    MWLOG("recover: FAILED at %s (state=%s)",
          why != NULL ? why : "?", mwRecName(fSoftc.recoveryState));
    fSoftc.radioUp = false;
    fSoftc.radioDegraded = true;
    fSoftc.scanDone = true;
    fSoftc.joinPending = 0;
    fSoftc.assocPending = 0;
    ieee80211_set_link_state(&fSoftc.ic, LINK_STATE_DOWN);
    mwSetRecoveryState(MW_REC_DEGRADED);
    return false;
}

bool
Marvell8897::mwRecover(UInt32 trigger)
{
    /* Recovery owns the degraded latch: clear it before the transport read,
     * then put it back on any failure. Without this, hwRead()/hwWrite()
     * refuse every register on a retry after a timeout. */
    fSoftc.radioDegraded = false;

    if (!mwTransportUp())
        return mwRecoverFail("transport");

    const UInt32 fw = mwFwState();
    if (fw == MW_FW_ABSENT)
        return mwRecoverFail("firmware/device did not answer");

    if (fw == MW_FW_ALIVE) {
        // A surviving firmware keeps its outstanding DMA transaction.
        mwResumeCommands(false);
        mwSetRecoveryState(MW_REC_FW_ALIVE);
        MWLOG("recover: firmware alive (scr3=0x%08x), no re-download",
              (unsigned)MW8897_FW_READY);
        /*
         * Resume: the chip kept running, so its ring pointers, our host
         * phases and the association all survived.  Only the interrupt mask
         * was dropped in hwSuspendPrep(); the caller restores it.
         */
        if (trigger == MW_REC_T_RESUME) {
            /*
             * S3 only: the firmware survived, so a Host Sleep configuration
             * from hwSuspendPrep() is still armed. Cancel it before any data
             * command (mwifiex_pcie_resume -> mwifiex_cancel_hs). S4 never
             * gets here; it takes the cold path and mwRadioBringUp resets the
             * flags.
             */
            if (fSoftc.hsOn && fSoftc.hsConfigured)
                (void)mwHsCancel();
            return true;
        }
        /*
         * Restart with a live firmware (resetmode=4 sends FUNC_SHUTDOWN but
         * does not power-cycle).  Re-enable the data path without resetting
         * host phases, then rescan; a failed MAC_CONTROL/scan is not a
         * "success" just because the cookie is still there.
         */
        mwServicePcie();
        if (!hwEnableDataPath())
            return mwRecoverFail("MAC_CONTROL on alive fw");
        mwServicePcie();
        if (!hwScan())
            return mwRecoverFail("scan on alive fw");
        fSoftc.scanDone = true;
        if (fSoftc.ic.ic_des_esslen > 0)
            hwStartJoinThread();
        mwSetRecoveryState(MW_REC_MLME);
        return true;
    }

    /* Boot ROM: the full cold path (Windows "FW gone", mwifiex reinit_sw). */
    mwSetRecoveryState(MW_REC_BOOTROM);
    MWLOG("recover: firmware gone (scr3 != 0x%08x), full re-init",
          (unsigned)MW8897_FW_READY);
    fSoftc.radioDegraded = false;


    fSoftc.rxResyncs = 0;
    fSoftc.rxEscalations = 0;
    fSoftc.rxWr = fSoftc.rxWrLast = 0;
    fSoftc.rxRd = MW8897_RX_WRAP_BIT;
    fSoftc.evtRd = 0x80;
    fSoftc.txWr = fSoftc.txRd = 0;
    fSoftc.txBatchOpen = false;
    fSoftc.txPending = 0;
    fSoftc.txStallTicks = 0;
    fSoftc.txStalled = false;
    fSoftc.sta.ba.reset();
    fSoftc.addbaPending = fSoftc.baSyncCount = fSoftc.baFlushMask = 0;
    fSoftc.rxReorDelMask = 0xFFu;   /* free reorder tables on the service thread */
    fSoftc.rxProgressMs = fSoftc.msNow;
    fSoftc.rxProgressAbsMs = mwAbsMs();

    if (!hwRadioBringUp())
        return mwRecoverFail("firmware download/rings/HW spec");
    mwSetRecoveryState(MW_REC_RINGS);
    if (!mwChipBackOnline())
        return mwRecoverFail("data path/scan");
    mwSetRecoveryState(MW_REC_MLME);
    return true;
}

void
Marvell8897::mwHandleLinkLost()
{
    fSoftc.linkLostPending = 0;
    const UInt32 eid = fSoftc.linkLostEid;
    fSoftc.swLinkLost++;

    struct ieee80211com *ic = &fSoftc.ic;
    if (eid != 0)
        MWLOG("link: firmware reported loss (event 0x%03x, aid=0x%04x, state=%d)",
              eid, fSoftc.assocAid, (int)ic->ic_state);
    else
        MWLOG("link: the data-path watchdog declared the loss (aid=0x%04x, state=%d)",
              fSoftc.assocAid, (int)ic->ic_state);

    /*
     * Count RX-dead associations here too (2026-11-08 20:12).
     *
     * The loop breaker was first armed only in the stalled-handshake handler,
     * and that path never runs when the handshake never starts: the firmware's
     * own EVENT_DEAUTHENTICATED(0x008) arrives first, this function drops the
     * association, the join re-runs, and the cycle repeats every 4 s. Measured
     * on the first 80 MHz boot: 7 re-associations in 25 s, port.open=0 the
     * whole time, rxFrames never moving. Counting the same way on both paths is
     * what makes the hold actually trigger.
     */
    if (fSoftc.rxFrames == fSoftc.rxFramesAtAssoc) {
        if (fSoftc.rxDeadAssocs < 0xFFFF)
            fSoftc.rxDeadAssocs++;
        if (fSoftc.rxDeadAssocs >= MW8897_RXDEAD_ASSOC_MAX &&
            fSoftc.joinHoldUntil == 0) {
            fSoftc.joinHoldUntil = mwAbsMs() + MW8897_JOIN_HOLD_MS;
            MWLOG("link: %u associations in a row received nothing - pausing the "
                  "re-join for %u s so the AP can drop its stale station entry",
                  (unsigned)fSoftc.rxDeadAssocs,
                  (unsigned)(MW8897_JOIN_HOLD_MS / 1000));
            mwTrace("rejoin hold");
        }
    } else {
        fSoftc.rxDeadAssocs = 0;
    }

    mwStaSession(NULL);
    fSoftc.assocAid = 0;
    fSoftc.assocStatus = 0;
    fSoftc.pendingMacCtrl = 1;      /* re-arm the data path after the rejoin */
    fSoftc.dataLostProbeMs = 0;     /* the next association starts a fresh window */
    fSoftc.slowSampleMs = 0;
    /* Drop all BA sessions. The boot-wide safety count survives rejoin. */
    fSoftc.sta.ba.reset();
    fSoftc.addbaPending = fSoftc.baSyncCount = fSoftc.baFlushMask = 0;
    mwRxReorReset();
    mwWpaForget();                  /* no HostCmd: the link is already gone */
    mwWpaSetPort(false);
    ieee80211_set_link_state(ic, LINK_STATE_DOWN);

    if (ic->ic_state != IEEE80211_S_SCAN) {
        ieee80211_new_state(ic, IEEE80211_S_SCAN, -1);
    } else if (!fSoftc.joinPending && !fSoftc.assocPending) {
        hwStartJoinThread();
    }
    mwPublishStatus();
}

/*
 * RX Block Ack reorder: port of the mwifiex 11n_rxreorder.c core.
 *
 * Only a table created for an accepted ADDBA (rxba != 0) exists; without one
 * mwRxReorInsert() returns false and hwPollRx() delivers as before. All calls
 * run on the service thread (hwPollRx, mwHandleAddba, mwHandleLinkLost and
 * mwRxReorService); the event ring only sets rxReorDelMask, which
 * mwRxReorService() drains, so a DELBA seen from a command wait loop cannot
 * free a table that hwPollRx() is using.
 */
void
Marvell8897::mwRxReorDel(UInt8 tid)
{
    if (tid >= MW8897_RX_REOR_TIDS)
        return;
    MwRxReor *r = &fSoftc.rxReor[tid];
    fSoftc.baDiag[tid].discarded += r->pending;
    if (r->slots != NULL)
        IOFree(r->slots, (vm_size_t)r->winSize * sizeof(MwRxReorSlot));
    bzero(r, sizeof(*r));
}

void
Marvell8897::mwRxReorReset()
{
    for (UInt8 t = 0; t < MW8897_RX_REOR_TIDS; t++)
        mwRxReorDel(t);
    bzero(fSoftc.rxLast, sizeof(fSoftc.rxLast));
    fSoftc.rxReorDelMask = fSoftc.baFlushMask = 0;
    fSoftc.baSyncCount = 0;
}

void
Marvell8897::mwRxReorCreate(UInt8 tid, UInt16 startWin, UInt16 winSize)
{
    if (tid >= MW8897_RX_REOR_TIDS)
        return;
    MwRxReor *r = &fSoftc.rxReor[tid];
    if (!winSize || winSize > MW8897_RX_REOR_WIN) winSize = MW8897_RX_REOR_WIN;
    if (r->active) {
        if (r->winSize == winSize) {
            // Same peer renegotiating. Keep buffered packets at/after SSN.
            mwRxBar(tid, startWin);
            return;
        }
        if (r->pending) mwRxAdvance(tid, r->winSize);
        mwRxReorDel(tid);
    }
    r->slots = (MwRxReorSlot *)IOMalloc(
        (vm_size_t)winSize * sizeof(MwRxReorSlot));
    if (r->slots == NULL) {
        MWLOG("rxreor: IOMalloc(%u B) for tid=%u failed; declining BA",
              (unsigned)(winSize * sizeof(MwRxReorSlot)), (unsigned)tid);
        return;
    }
    bzero(r->slots, (size_t)winSize * sizeof(MwRxReorSlot));
    fSoftc.baDiag[tid].creates++;
    r->active   = 1;
    r->tid      = tid;
    r->head     = 0;
    r->startWin = (UInt16)(startWin & 0x0FFFu);
    r->initial = r->startWin;
    if (fSoftc.rxLast[tid] > r->startWin) {
        r->startWin = fSoftc.rxLast[tid] & 0xfffu;
        r->shifted = true;
    }
    r->winSize  = winSize;
    r->pending  = 0;
    r->deadlineMs = 0;
    MWLOG("rxreor: table tid=%u win=%u start=%u", (unsigned)tid,
          (unsigned)winSize, (unsigned)r->startWin);
}

// Complete MPDUs own sequence numbers. Split A-MSDU only at release.
// Validate all subframes before delivering any; never inject aggregate EAPOL
// into the firmware key handshake or accept an RFC1042 header as a DA.
static bool
mwAmsduValid(const UInt8 *p, UInt32 n, const UInt8 *mac)
{
    if (!p || n > MW8897_RX_REOR_FRAME)
        return false;
    for (unsigned i = 0; i < 64 && n >= 22; ++i) {
        const UInt32 len = ((UInt32)p[12] << 8) | p[13];
        if (len < 8 || len > 1508 || len > n - 14 || (p[6] & 1) ||
            (!(p[0] & 1) && memcmp(p, mac, 6) != 0))
            return false;
        if ((p[0] == 0xaa && p[1] == 0xaa && p[2] == 3 &&
             !p[3] && !p[4] && !p[5]) || p[14] != 0xaa || p[15] != 0xaa || p[16] != 3 ||
            p[17] || p[18] || (p[19] && p[19] != 0xf8))
            return false;
        const UInt16 type = ((UInt16)p[20] << 8) | p[21];
        if (type < 0x0600 || type == 0x888e)
            return false;
        const UInt32 sub = 14 + len;
        if (sub == n)
            return true;
        const UInt32 step = (sub + 3u) & ~3u;
        if (step >= n)
            return false;
        p += step;
        n -= step;
    }
    return false;
}

void
Marvell8897::mwRxDispatch(const UInt8 *frame, UInt32 len, bool amsdu)
{
    if (!amsdu) {
        hwRxDeliver(frame, len);
        return;
    }
    if (!mwAmsduValid(frame, len, fSoftc.mac)) {
        fSoftc.amsduRxBad++;
        fSoftc.rxDrop.record(MwRxDrops::aggregate);
        return;
    }
    fSoftc.amsduRxOk++;
    for (unsigned i = 0; i < 64 && len >= 22; ++i) {
        const UInt32 sub = 14 + ((UInt32)frame[12] << 8) + frame[13];
        // The entire aggregate was validated. Copy DA/SA and EtherType +
        // payload straight to the mbuf without a second packet-sized copy.
        hwRxDeliver(frame, sub, true);
        fSoftc.rxCopySaved += sub - 8;
        fSoftc.amsduRxFrames++;
        if (sub == len)
            break;
        const UInt32 step = (sub + 3u) & ~3u;
        frame += step;
        len -= step;
    }
}

// Advance at most one physical ring of storage, even across a large SSN jump.
void
Marvell8897::mwRxAdvance(UInt8 tid, UInt16 count, bool timed)
{
    MwRxReor &r = fSoftc.rxReor[tid];
    MwBaDiag &d = fSoftc.baDiag[tid];
    UInt32 holes = count;
    for (UInt32 i = 0; i < count && i < r.winSize; ++i) {
        MwRxReorSlot &slot = r.slots[(r.head + i) % r.winSize];
        if (slot.len) {
            mwRxDispatch(slot.data, slot.len, slot.amsdu != 0);
            d.forwarded++;
            fSoftc.rxReorFwd++;
            if (timed) d.released++;
            --holes;
            --r.pending;
        }
        slot.len = 0;
        slot.missing = 0;
    }
    if (timed) d.holes += holes;
    else d.skipped += holes;
    r.head = (UInt8)((r.head + count) % r.winSize);
    r.startWin = (UInt16)((r.startWin + count) & 0xfffu);
}

void
Marvell8897::mwRxDrain(UInt8 tid, UInt16 before)
{
    MwRxReor &r = fSoftc.rxReor[tid];
    UInt16 n = 0;
    for (; n < r.winSize; ++n) {
        const MwRxReorSlot &slot = r.slots[(r.head + n) % r.winSize];
        if (!slot.len && !slot.missing) break;
    }
    if (n) mwRxAdvance(tid, n);
    if (!r.pending) {
        r.deadlineMs = 0;
    } else if (!r.deadlineMs || before != r.startWin) {
        // A new head means a different gap. Out-of-order arrivals alone
        // must not postpone an existing gap indefinitely.
        UInt64 now = mwAbsMs();
        r.gapSinceMs = (UInt32)now;
        r.deadlineMs = now + (fSoftc.rxReorTimeoutMs ? fSoftc.rxReorTimeoutMs :
                        (r.winSize >= 32 ? 15u : 50u) * r.winSize);
    }
}

void
Marvell8897::mwRxBar(UInt8 tid, UInt16 seq)
{
    if (tid >= MW8897_RX_REOR_TIDS) return;
    MwRxReor &r = fSoftc.rxReor[tid];
    const UInt16 before = r.startWin;
    const UInt16 delta = (seq - before) & 0xfffu;
    if (!r.active || !delta || delta >= 0x800u) return;
    r.shifted = false;
    mwRxAdvance(tid, delta);
    mwRxDrain(tid, before);
}

void
Marvell8897::mwRxSync(const MwBaSync &sync)
{
    const UInt8 tid = sync.tid;
    if (tid >= MW8897_RX_REOR_TIDS || sync.bytes > sizeof(sync.bitmap)) return;
    MwRxReor &r = fSoftc.rxReor[tid];
    if (!r.active) return;
    const UInt16 before = r.startWin;
    for (UInt32 bit = 0; bit < 8u * sync.bytes; ++bit) {
        if (!(sync.bitmap[bit / 8] & (1u << (bit & 7)))) continue;
        UInt16 delta = (sync.start + bit - r.startWin) & 0xfffu;
        if (delta >= 0x800u) continue;
        if (delta >= r.winSize) {
            mwRxAdvance(tid, delta - r.winSize + 1);
            delta = r.winSize - 1;
        }
        MwRxReorSlot &s = r.slots[(r.head + delta) % r.winSize];
        if (!s.len) s.missing = 1;
    }
    mwRxDrain(tid, before);
}

bool
Marvell8897::mwRxReorInsert(UInt8 tid, UInt16 seq, const UInt8 *frame, UInt32 len, bool amsdu)
{
    if (tid >= MW8897_RX_REOR_TIDS || !frame || !len || len > MW8897_RX_REOR_FRAME)
        return false;
    MwRxReor &r = fSoftc.rxReor[tid];
    if (!r.active || !r.slots || !r.winSize || (amsdu && !r.nested)) return false;
    if (r.shifted) {
        r.shifted = false;
        if (!r.pending && seq < r.startWin && seq >= r.initial) r.startWin = seq;
    }
    MwBaDiag &d = fSoftc.baDiag[tid];
    const UInt16 before = r.startWin;
    UInt16 delta = (seq - before) & 0xfffu;
    if (delta >= 0x800u) {
        d.old++;
        fSoftc.rxReorDrop++;
        return true;
    }
    if (delta >= r.winSize) {
        d.advances++;
        mwRxAdvance(tid, delta - r.winSize + 1);
        delta = r.winSize - 1;
    }
    MwRxReorSlot &s = r.slots[(r.head + delta) % r.winSize];
    if (s.len) {
        d.duplicate++;
        fSoftc.rxReorDrop++;
        return true;
    }
    // In-order MPDUs never outlive this call. Deliver from the owned
    // DMA snapshot and drain any contiguous stored successors afterwards.
    if (!delta) {
        s.missing = 0;
        r.head = (UInt8)((r.head + 1) % r.winSize);
        r.startWin = (UInt16)((r.startWin + 1) & 0xfffu);
        d.inserted++;
        d.forwarded++;
        fSoftc.rxReorIn++;
        fSoftc.rxReorFwd++;
        fSoftc.rxDirect++;
        fSoftc.rxCopySaved += len;
        mwRxDispatch(frame, len, amsdu);
        mwRxDrain(tid, before);
        return true;
    }
    d.outOfOrder++;
    fSoftc.rxReorOoo++;
    memcpy(s.data, frame, len);
    s.len = (UInt16)len;
    s.amsdu = amsdu;
    s.missing = 0;
    r.pending++;
    d.inserted++;
    fSoftc.rxReorIn++;
    mwRxDrain(tid, before);
    return true;
}

void
Marvell8897::mwRxReorService()
{
    const UInt32 mask = fSoftc.rxReorDelMask;
    fSoftc.rxReorDelMask = 0;
    const UInt32 flush = fSoftc.baFlushMask;
    fSoftc.baFlushMask = 0;
    const UInt64 now = mwAbsMs();
    for (UInt8 i = 0; i < fSoftc.baSyncCount && i < 8; ++i) {
        const MwBaSync &q = fSoftc.baSync[i];
        if (!(mask & (1u << q.tid))) mwRxSync(q);
    }
    fSoftc.baSyncCount = 0;
    for (UInt8 tid = 0; tid < MW8897_RX_REOR_TIDS; ++tid) {
        MwRxReor &r = fSoftc.rxReor[tid];
        if (mask & (1u << tid)) {
            if ((flush & (1u << tid)) && r.active && r.pending)
                mwRxAdvance(tid, r.winSize);
            mwRxReorDel(tid);
            continue;
        }
        if (!r.active || !r.pending || !r.deadlineMs || now < r.deadlineMs)
            continue;
        UInt16 count = r.winSize;
        for (; count; --count)
            if (r.slots[(r.head + count - 1) % r.winSize].len) break;
        MwBaDiag &d = fSoftc.baDiag[tid];
        const UInt32 wait = (UInt32)now - r.gapSinceMs;
        d.waitMs += wait;
        if (wait > d.maxWait) d.maxWait = wait;
        d.flushes++;
        fSoftc.rxReorFlush++;
        mwRxAdvance(tid, count, true);
        mwRxDrain(tid, r.startWin);
    }
}

/*
 * RX ring "not empty" test, using mwifiex's 8897 phase encoding.
 *
 * The host read pointer starts with the rollover bit set while the firmware
 * write pointer starts at zero. Empty is therefore
 *
 *     (wr & 0x3FF) == (rd & 0x3FF)  &&  (wr & 0x400) != (rd & 0x400)
 *
 * and the loop runs in the complement. Comparing the two packed values for
 * plain equality (what this driver did before 2026-11-24) starts by treating
 * the initial 0x400/0x000 pair as non-empty, silently drains one whole circle
 * of zero-length descriptors, and then runs the ring in-phase with the
 * firmware - a different protocol from the one mwifiex uses for this part.
 */
static inline bool
mwRxRingNotEmpty(UInt32 wr, UInt32 rd)
{
    return ((wr & MW8897_RX_IDX_MASK) != (rd & MW8897_RX_IDX_MASK)) ||
           ((wr & MW8897_RX_WRAP_BIT) == (rd & MW8897_RX_WRAP_BIT));
}

UInt32
Marvell8897::mwRxRecycle(UInt32 idx)
{
    /*
     * Hand the descriptor back exactly the way mwifiex does
     * (pcie.c:1606-1625, PFU path for this chip: pfu_enabled = 1).
     *
     * mwifiex replaces the skb and rewrites desc2->paddr/len/frag_len/
     * offset/flags before advancing the read pointer. We reuse the same
     * buffer (we copy the frame out instead of handing the skb to the
     * stack), but the descriptor still has to be re-armed: the firmware
     * clears ownership as it writes a frame, and a descriptor nobody
     * re-arms is never used again. Without this the ring loses entries lap
     * by lap, and the firmware eventually has nowhere to deliver - which is
     * what "RX stops while TX and HostCmd keep working" looks like.
     */
    {
        MwPfuDesc *d = (MwPfuDesc *)((UInt8 *)fSoftc.rxRing->getBytesNoCopy() +
                                     idx * MW8897_TXRX_BD_SIZE);
        d->paddr    = (UInt32)((fSoftc.rxBufsAddr
                                ? fSoftc.rxBufsAddr
                                : fSoftc.rxBufs->getPhysicalAddress()) +
                               idx * MW8897_RX_BUF_SIZE);
        d->len      = (UInt16)MW8897_RX_BUF_SIZE;
        d->frag_len = (UInt16)MW8897_RX_BUF_SIZE;
        d->offset   = 0;
        d->flags    = MW8897_RX_BD_FLAGS;
        __sync_synchronize();
        /*
         * With an IOVA the descriptor ring itself is a bounce copy. Push
         * this descriptor to the device before the read pointer below is
         * published, exactly like mwifiex's dma_map_single() makes the
         * rewritten descriptor visible before it writes rx_rdptr.
         */
        if (fSoftc.rxRingMap != NULL)
            fSoftc.rxRingMap->writeBytes(
                (UInt64)idx * MW8897_TXRX_BD_SIZE, d,
                MW8897_TXRX_BD_SIZE);
    }

    /*
     * Normalised advance (TxRingArith.h:49-56): the 5-bit index wraps and
     * the rollover bit flips exactly when it does, so the value stays in
     * the same encoding the firmware writes to 0xC08C.
     */
    {
        const UInt32 idxNext = (fSoftc.rxRd + 1) &
                               (MW8897_MAX_TXRX_BD - 1);
        UInt32 roll = fSoftc.rxRd & MW8897_RX_WRAP_BIT;
        if (idxNext == 0)
            roll ^= MW8897_RX_WRAP_BIT;
        fSoftc.rxRd = roll | idxNext;
    }
    /*
     * Publish this descriptor's read pointer, then read the firmware's
     * write pointer back — the exact order of
     * mwifiex_pcie_process_recv_data() (pcie.c:1637-1648). The read-back
     * both flushes the posted 0xC05C write and refreshes `wr` for the next
     * loop iteration. Publishing once per drain was a throughput
     * optimisation (2026-10-31: per-frame MMIO capped the drain at
     * ~430 frames/s), but it leaves up to 32 freed descriptors invisible
     * to the firmware until the tick ends; this revision follows upstream
     * and lets the measurement decide whether that was also the RX stall.
     */
    return hwPublishPtrs();
}

/*
 * RX ring drain. Port of P3 pollRx (Marvell8897.cpp:2136-2284) with the
 * protocol consumers removed: C1a only counts/classifies frames to learn
 * whether the firmware delivers radio traffic inside this kext. The buffer
 * index comes from the ring pointer, never from the fw-written paddr (that was
 * the 2026-10-22 wild-pointer panic).
 */
UInt32
Marvell8897::mwCollectRx()
{
    // pcie.c:1541-1652. The static DMA pool cannot be handed to the
    // stack. Snapshot only the bytes needed by RxPD, then immediately
    // publish the replacement before any net80211 or WPA callback.
    if (!fSoftc.rxStage || !fSoftc.rxBufs || !fSoftc.rxRing) return 0;
    const UInt8 *base = (const UInt8 *)fSoftc.rxBufs->getBytesNoCopy();
    if (!base) return 0;
    MwPcie &irq = fSoftc.irq;
    UInt32 wr = hwRead(MW8897_RX_WR_PTR) & MW8897_RX_PTR_MASK;
    fSoftc.rxWr = wr;
    ++fSoftc.rxTicks;
    UInt32 handled = 0;
    while (handled < MW8897_MAX_TXRX_BD && mwRxRingNotEmpty(wr, fSoftc.rxRd)) {
        if ((wr & MW8897_RX_IDX_MASK) >= MW8897_MAX_TXRX_BD) {
            ++irq.badRxPtr;
            break;
        }
        if (!irq.canCollect()) break;
        const UInt32 idx = fSoftc.rxRd & MW8897_RX_IDX_MASK;
        if (idx >= MW8897_MAX_TXRX_BD) { ++irq.badRxPtr; break; }
        UInt8 *dst = fSoftc.rxStage + irq.rxTail * MW8897_RX_BUF_SIZE;
        const UInt8 *src = base + idx * MW8897_RX_BUF_SIZE;
        if (fSoftc.rxBufsMap) {
            if (fSoftc.rxBufsMap->readBytes((UInt64)idx * MW8897_RX_BUF_SIZE,
                                           dst, MW8897_RX_BUF_SIZE) != kIOReturnSuccess) {
                fSoftc.rxDrop.record(MwRxDrops::dma);
                break;
            }
        } else {
            const UInt32 size = mwStaRxSize(src, MW8897_RX_BUF_SIZE);
            if (size) memcpy(dst, src, size);
            else bzero(dst, 4);
        }
        const UInt32 valid = mwStaRxSize(dst, MW8897_RX_BUF_SIZE);
        const UInt32 epoch = fSoftc.sta.session();
        wr = mwRxRecycle(idx);
        ++handled;
        if (!valid) {
            ++fSoftc.sta.badRx;
            fSoftc.rxDrop.record(MwRxDrops::descriptor);
            continue;
        }
        fSoftc.sta.rxTag[irq.rxTail] = epoch;
        irq.publish();
        ++fSoftc.rxEarly;
    }
    return handled;
}

UInt32
Marvell8897::hwPollRx()
{
    // Only the service thread consumes this queue. In particular a command
    // wait must not enter if_input or recursively install WPA keys.
    MwPcie &irq = fSoftc.irq;
    if (!fSoftc.rxStage) return 0;
    if (fSoftc.sta.closing && fSoftc.assocPending) return 0;
    const UInt32 epoch = fSoftc.sta.session();
    if (fSoftc.sta.rxEpoch != epoch) {
        mwRxReorReset();
        fSoftc.sta.rxEpoch = epoch;
    }
    if (!irq.pending()) return 0;
    uint64_t started = 0;
    clock_get_uptime(&started);
    UInt32 handled = 0;
    while (irq.pending() && handled < MW8897_MAX_TXRX_BD) {
        if (!fSoftc.sta.active(fSoftc.sta.rxTag[irq.rxHead])) {
            ++fSoftc.sta.staleRx;
            fSoftc.rxDrop.record(MwRxDrops::stale);
            irq.consume();
            ++handled;
            continue;
        }
        const UInt8 *buf = fSoftc.rxStage + irq.rxHead * MW8897_RX_BUF_SIZE;
        UInt16 pktLen = *(UInt16 *)(buf + 6);
        UInt16 pktOff = *(UInt16 *)(buf + 8);

        // rxpd begins after the 4-byte Marvell PCIe interface header.
        // BAR may have no Ethernet payload. Observe before the Ethernet filter.
        const UInt16 rxType = *(const UInt16 *)(buf + 10);
        const UInt16 rxSeq  = *(const UInt16 *)(buf + 12);
        const UInt8  rxTid  = buf[14];
        if (rxTid < MW8897_RX_REOR_TIDS && rxType == 0xE7) {
            MwBaDiag &diag = fSoftc.baDiag[rxTid];
            const MwRxReor &window = fSoftc.rxReor[rxTid];
            diag.bars++;
            if (pktLen < 14) diag.shortBar++;
            const UInt16 delta = (rxSeq - window.startWin) & 0x0FFFu;
            if (window.active && delta && delta < 0x0800u)
                diag.ahead++;
            mwRxBar(rxTid, rxSeq);
        }
        if (rxType == 0xe5) { // management does not contain an Ethernet payload
            irq.consume();
            ++handled;
            continue;
        }
        if (pktLen >= 14 && (UInt32)pktOff + pktLen + 4 <= mwStaLE16(buf)) {
            const UInt8 *fr = buf + 4 + pktOff;
            const UInt16 et = (UInt16)((fr[12] << 8) | fr[13]);
            // sta_rx.c:155. Management, BAR and group frames cannot replace
            // the last directed RxPD rate. The private copy passed size checks.
            if (rxType != 0xe7) {
                IOLockLock(fSoftc.chPtrLock);
                if (fSoftc.sta.active(epoch)) {
                    const UInt8 *pd = buf + 4;
                    if (!(fr[0] & 1) && !memcmp(fr, fSoftc.mac, 6)) {
                        fSoftc.link.receive(pd, fr + 6);
                        fSoftc.histogram.add(fSoftc.link.rx, fSoftc.link.rxSnr, fSoftc.link.rxNoise);
                    } else if (fr[0] & 1) {
                        fSoftc.histogram.add(mwPhyRate(pd[11], pd[14]), (signed char)pd[12],
                                             mwDbm((UInt16)(signed char)pd[13]));
                    }
                }
                IOLockUnlock(fSoftc.chPtrLock);
            }
            /*
             * These are Ethernet II frames, not 802.11: our MAC_CONTROL sets
             * ETHERII (hwEnableDataPath), so the firmware does the 802.11<->802.3
             * conversion in both directions - the same contract our TX side
             * relies on (mwTxDataFrame converts to 802.3 before hwTxSend).
             * Measured 2026-10-29 17:27: the first drained frames read
             * `len=60 fc=0xffff`, which is `dst = ff:ff:ff:ff:ff:ff`, i.e. a
             * 60-byte broadcast - real traffic, not garbage.
             *
             * Classification is P3's (Marvell8897.cpp:2161-2170) because it is
             * what answers the C3b question: did the AP's controlled port ever
             * open for us.
             */
            fSoftc.sta.transferred(mwAbsMs());
            fSoftc.rxFrames++;
            if ((fr[0] & fr[1] & fr[2] & fr[3] & fr[4] & fr[5]) == 0xff)
                fSoftc.rxGroup++;
            else if (fr[0] & 0x01)
                fSoftc.rxGroup++;
            else if (fr[0] || fr[1] || fr[2])
                fSoftc.rxUcast++;
            else
                fSoftc.rxOther++;
            if (fSoftc.rxFrames <= 8) {
                MWLOG("rx: eth len=%u et=0x%04x dst=%02x:%02x:%02x:%02x:%02x:%02x",
                      pktLen, et, fr[0], fr[1], fr[2], fr[3], fr[4], fr[5]);
            }
            /*
             * Downlink A-MPDU subframes can arrive out of order; when an ADDBA
             * session was accepted for this TID a reorder table exists, and the
             * frame is buffered there instead of going straight to if_input().
             * rxpd fields from the base at buf+4 (struct rxpd, fw.h:698-728):
             * rx_pkt_type at +6, seq_num at +8, priority at +10.
             */
            bool consumed = false;
            if (rxTid < MW8897_RX_REOR_TIDS && rxType != 0xE7 && rxType != 0xE5 &&
                !memcmp(fr, fSoftc.mac, 6)) {
                // sta_rx.c:230-262. History exists before the ADDBA event.
                fSoftc.rxLast[rxTid] = (rxSeq & 0xfffu) + 1u;
                if (fSoftc.rxReor[rxTid].active) {
                    MwBaDiag &diag = fSoftc.baDiag[rxTid];
                    if (rxType == 0xE6) {
                        diag.amsdu++;
                        if (pktLen > diag.maxLen) diag.maxLen = pktLen;
                    }
                    if (pktLen > MW8897_RX_REOR_FRAME) {
                        diag.bypass++;
                        if ((rxSeq & 0x0FFFu) == fSoftc.rxReor[rxTid].startWin)
                            diag.bypassHead++;
                    }
                    consumed = mwRxReorInsert(rxTid, rxSeq, fr, pktLen, rxType == 0xE6);
                }
            }
            if (!consumed && rxType != 0xE7)
                mwRxDispatch(fr, pktLen, rxType == 0xE6);
        } else if (pktLen != 0) {
            fSoftc.rxDrop.record(MwRxDrops::payload);
        }

        irq.consume();
        ++handled;
    }
    if (handled) {
        uint64_t end = 0, ns = 0;
        clock_get_uptime(&end);
        absolutetime_to_nanoseconds(end - started, &ns);
        fSoftc.rxWorkUs += (UInt32)(ns / 1000);
        fSoftc.rxPasses++;
        if (handled == MW8897_MAX_TXRX_BD) fSoftc.rxFull++;
        if (handled > fSoftc.rxPeak) fSoftc.rxPeak = handled;
    }
    return handled;
}

/*
 * Atomic publish of 0xC05C = {host TX write pointer | host RX read pointer}.
 *
 * The register is PCIE_WR_DATA_PTR_Q0_Q1 (mwifiex pcie.h:71) and carries both
 * pointers, so every writer has to read-modify-write. TX writes it from the
 * command gate; the RX service thread writes it from its own thread.
 */
UInt32
Marvell8897::hwPublishPtrs()
{
    if (fSoftc.chPtrLock)
        IOLockLock(fSoftc.chPtrLock);
    /*
     * Both halves come from the software shadows, never from a read-back.
     *
     * Upstream publishes the RX read pointer the same way: it writes
     * `card->rxbd_rdptr | (card->txbd_wrptr & reg->tx_wrap_mask)` in one go
     * (pcie.c:1632-1635) and leaves the other half to the shadow. A read of
     * 0xC05C takes the TX write pointer from a register that the firmware
     * updates only when it retires a descriptor, so a read-modify-write can
     * publish a TX half that is older than what hwTxSend already wrote here -
     * and the write that follows then moves the TX ring backwards. That cannot
     * happen with the shadow, and it also removes one MMIO read from the drain.
     */
    const UInt32 ptr = fSoftc.txWr | (fSoftc.rxRd & 0x7FF);
    if (fSoftc.ptrFlush && !fSoftc.radioDegraded && fSoftc.regs &&
        MW8897_TX_RX_PTR + 4 <= (UInt32)fSoftc.regLen)
        fSoftc.regs[MW8897_TX_RX_PTR / 4] = ptr;
    else hwWrite(MW8897_TX_RX_PTR, ptr);
    /*
     * Read the RX write pointer right after publishing the read pointer,
     * exactly as mwifiex_pcie_process_recv_data() does (pcie.c:1639-1648).
     * It serves two purposes: it flushes the posted write that carries the new
     * read pointer (the 88W8897's known ASPM-sensitive posted-write problem),
     * and it returns the firmware's current write pointer so the drain loop can
     * continue without a second read. ptrflush=0 keeps the old no-read-back
     * behaviour for a single-variable comparison.
     */
    UInt32 wr = fSoftc.rxWr;
    if (fSoftc.ptrFlush != 0) {
        wr = hwRead(MW8897_RX_WR_PTR) & MW8897_RX_PTR_MASK;
        fSoftc.rxWr = wr;
    }
    if (fSoftc.chPtrLock)
        IOLockUnlock(fSoftc.chPtrLock);
    return wr;
}

/*
 * Hand one received Ethernet II frame to the network stack.
 *
 * This is deliberately NOT ieee80211_input(). With ETHERII set in MAC_CONTROL
 * the firmware converts both directions, so what arrives in the RX ring is
 * already 802.3 - feeding it to net80211 (which parses an 802.11 header) would
 * mis-read the destination MAC as a frame-control field. mwifiex does the same
 * thing on Linux: its RX path hands the skb to netif_rx as Ethernet.
 *
 * The delivery call is the exact tail of net80211's own ieee80211_input()
 * (ieee80211_input.c:723-731):
 *
 *     struct mbuf_list ml = MBUF_LIST_INITIALIZER();
 *     ml_enqueue(&ml, m);
 *     if_input(ifp, &ml);
 *
 * and if_input() (itl80211/openbsd/sys/_mbuf.cpp:57) runs that on the
 * net80211 command gate and calls
 *     ifq->iface->inputPacket(m, 0, kInputOptionQueuePacket)
 *     ifq->iface->flushInputQueue()
 * i.e. exactly the IONetworkInterface input path the 802.11 side ends in.
 *
 * The mbuf is a copy: our RX buffers belong to the firmware ring and are
 * overwritten as soon as the read pointer moves. iwn can hand over its DMA
 * buffer because it swaps in a fresh one; we cannot.
 */
bool
Marvell8897::hwRxDeliver(const UInt8 *frame, UInt32 len, bool snap)
{
    struct ieee80211com *ic = &fSoftc.ic;
    struct _ifnet *ifp = &ic->ic_ac.ac_if;

    if (frame == NULL || len < 14 || len > MW8897_RX_BUF_SIZE) {
        fSoftc.rxDrop.record(MwRxDrops::ethernet);
        return false;
    }
    /* Never push into an ifnet the stack has taken down. */
    if (!fSoftc.enabled || !(ifp->if_flags & IFF_UP) || ifp->iface == NULL) {
        fSoftc.rxDrop.record(MwRxDrops::interface);
        return false;
    }

    // One EAPOL owner per association. Aggregated or malformed control
    // traffic must never enter the controlled-port exception.
    const bool eapol = !snap && frame[12] == 0x88 && frame[13] == 0x8e;
    if (snap) {
        // mwAmsduValid already rejected EAPOL and invalid SNAP lengths.
        if (len < 22 || len > 1522) {
            fSoftc.rxDrop.record(MwRxDrops::snap);
            return false;
        }
        len -= 8;
    } else if (eapol && mwEnterpriseActive()) {
        if (!mwEnterpriseRx(frame, len)) {
            fSoftc.rxDrop.record(MwRxDrops::eapol);
            return false;
        }
    } else if (eapol && mwWpaHandleEapol(frame, len)) {
        return true;
    }
    if ((eapol && !mwEnterpriseActive()) ||
        (!eapol && (mwEnterpriseBlocked() ||
         (mwWpaActive() && (!ic->ic_bss || !ic->ic_bss->ni_port_valid))))) {
        fSoftc.rxDrop.record(eapol ? MwRxDrops::eapol : MwRxDrops::port);
        return false;
    }

    /*
     * Ethernet's minimum frame is 60 bytes (without FCS). The firmware hands
     * us the on-air length, and an ARP frame is 42 bytes; the stack and the
     * peer both expect the driver to pad. Without this, the phone's ARP
     * requests for our address are processed, but our 42-byte ARP reply is
     * dropped by the AP, so it can never resolve our MAC and every NAT reply
     * (TCP SYN-ACK included) is discarded. That was the exact 2026-10-30
     * symptom: DHCP/gateway work, public traffic never comes back.
     */
    UInt32 mlen = (!eapol && len < 60) ? 60 : len;
    /*
     * Non-blocking allocation, deliberately.
     *
     * IONetworkController::allocatePacket() waits (MBUF_WAITOK underneath) when
     * the system is short of packet buffers, and under sustained memory
     * pressure that wait does not end: the caller parks until memory frees,
     * which under pressure may never happen. This runs on the RX service
     * thread, so a parked allocation stops the whole data path - RX frames stop
     * being drained, the read pointer stops moving and the firmware ring fills
     * up. That is exactly the "memory usage climbs and then no data moves at
     * all" report of 2026-11-02.
     *
     * Dropping the frame is the correct answer: the firmware has already
     * acknowledged it, TCP retransmits, and the driver stays alive. The same
     * mbuf_allocpacket() call is what mwFeedBeacon() already feeds to net80211,
     * so the packet type is known to work on this stack.
     */
    mbuf_t m = NULL;
    unsigned int chunks = 1;
    if (mbuf_allocpacket(MBUF_DONTWAIT, mlen, &chunks, &m) != 0 || m == NULL) {
        if (fSoftc.rxNoBuf++ < 8)
            MWLOG("rx: no packet buffer (memory pressure), dropping frames");
        fSoftc.rxDrop.record(MwRxDrops::memory);
        return false;
    }
    mbuf_setlen(m, mlen);
    mbuf_pkthdr_setlen(m, mlen);
    mwCopyEthernet((UInt8 *)mbuf_data(m), frame, len, snap);
    if (mlen > len)
        memset((UInt8 *)mbuf_data(m) + len, 0, mlen - len);

    struct mbuf_list ml = MBUF_LIST_INITIALIZER();
    ml_enqueue(&ml, m);
    IOLockLock(fSoftc.chPtrLock);
    if (!fSoftc.sta.closing && fSoftc.sta.rxEpoch == fSoftc.link.epoch) {
        fSoftc.link.rxBytes += len;
        ++fSoftc.link.rxPackets;
    }
    IOLockUnlock(fSoftc.chPtrLock);
    if_input(ifp, &ml);
    fSoftc.rxFed++;
    if (!(frame[0] & 1) && IEEE80211_ADDR_EQ(frame, fSoftc.mac))
        ++fSoftc.rxHostUnicast;
    return true;
}

/*
 * Monotonic milliseconds. Declared here because hwScan() (below) timestamps the
 * last scan for the fast-join path; the definition is further down with the
 * other time helpers.
 */
static inline UInt64 mwAbsMs(void);

/*
 * Scan. Command body and channel list are P3's (Marvell8897.cpp:1890-1934); the
 * parser only logs SSID/BSSID/RSSI/channel because C1a's question is "does a
 * scan issued from this kext return real APs at all". Feeding them into
 * net80211 is C1b (see HANDOFF).
 */
/*
 * Take the firmware off the AP it is associated to (HostCmd 0x0024).
 *
 * Split out of hwScan() on 2026-11-02 so the switch path can deauthenticate
 * *without* following it with a scan: issuing SCAN immediately after a
 * DEAUTHENTICATE, and especially right after a scan that just completed, is
 * what produced `cmd 0x0006: timeout after 15000 ms` on 2026-11-05 18:01 and
 * left "network could not be joined" (-3905) on every attempt to leave the
 * hotspot the machine was on.
 *
 * Runs with the chip gate held, no other command in flight.
 */
bool
Marvell8897::mwDeauthCurrent()
{
    if (fSoftc.assocAid == 0)
        return true;

    MwDeauthCmd da;
    memset(&da, 0, sizeof(da));
    // The OS BSS can already describe a new selection.
    memcpy(da.mac_addr, fSoftc.sta.peer, sizeof(da.mac_addr));
    da.reason_code = 3;             /* IEEE80211_REASON_AUTH_LEAVE */

    MwCmdReply dresp;
    UInt16 dsize = 0, dres = 0;
    bool dok = hwSendCommand(HOSTCMD_802_11_DEAUTHENTICATE, 1,
                             (UInt16)sizeof(da), &da, 2000,
                             dresp, &dsize, &dres);
    MWLOG("deauth: %s (result=0x%04x aid=0x%04x)",
          dok ? "ok" : "timeout", dres, fSoftc.assocAid);
    if (!dok || dres) {
        fSoftc.swDeauthFail++;
        mwTrace("deauth FAIL");
        return false;
    }

    fSoftc.swDeauthOk++;
    mwTrace("deauth ok");
    /* The previous network's keys belong to an association that no longer
     * exists; dropping them here is what makes switching to an open network
     * safe. */
    mwWpaClearKeys();
    /*
     * Report the link down while the old association is gone: DHCP is driven by
     * the DLIL link transition, and the raise happens in hwAssocTask(), which
     * gives configd the down->up edge that restarts the DHCP client
     * (measured 2026-10-30 21:03).
     */
    ieee80211_set_link_state(&fSoftc.ic, LINK_STATE_DOWN);
    mwTrace("link down");
    /*
     * Forget the association only when the firmware actually took it down.
     * Clearing it on a timeout left the HAL claiming "unassociated" while the
     * chip was still associated (2026-10-29), and put the post-association
     * probe gate out of step with reality.
     */
    mwStaSession(NULL);
    fSoftc.assocAid = 0;
    return true;
}

// scan.c:451,613,982. Share the supported station channel plan across
// legacy, extended and scheduled scans. DFS channels always stay passive.
static UInt32
mwStaChannels(MwChanParam *out, UInt32 overrideMs)
{
    static const UInt8 channels[] = {
        1,2,3,4,5,6,7,8,9,10,11,12,13, 36,40,44,48,52,56,60,64,
        100,104,108,112,116,120,124,128,132,136,140,144,149,153,157,161,165
    };
    static_assert(sizeof(channels) == MwScanMax, "8897 channel plan");
    for (UInt32 i = 0; i < MwScanMax; ++i) {
        const UInt8 ch = channels[i];
        const bool dfs = (ch >= 52 && ch <= 64) || (ch >= 100 && ch <= 144);
        out[i].radio_type = ch > 14;
        out[i].chan_number = ch;
        out[i].scan_mode = MW8897_DISABLE_CHAN_FILT | MW8897_HIDDEN_SSID_REPORT |
                           (dfs ? MW8897_PASSIVE_SCAN : 0);
        out[i].min_time = 0;
        out[i].max_time = (UInt16)((overrideMs ? overrideMs : 40) + (dfs ? 70 : 0));
    }
    return MwScanMax;
}

static UInt32
mwStaChunk(const MwChanParam *ch, UInt32 count, UInt32 limit)
{
    UInt32 n = 0;
    while (n < count && n < limit && ch[n].radio_type == ch[0].radio_type) {
        const UInt8 num = ch[n].chan_number;
        if (num == 1 || num == 6 || num == 11) return n ? n : 1;
        ++n;
    }
    return n;
}

// scan.c:1746,2128. Descriptor bytes and trailing TLVs have separate ends.
UInt32
Marvell8897::mwParseBss(const UInt8 *data, UInt32 size)
{
    if (!data || size < sizeof(MwScanRspHdr)) return 0;
    const MwScanRspHdr *hdr = (const MwScanRspHdr *)data;
    UInt32 left = hdr->bss_descript_size;
    if (left > size - sizeof(*hdr)) return 0;
    const UInt8 *p = data + sizeof(*hdr);
    const UInt8 *channels = NULL;
    UInt32 chanLen = 0;
    for (UInt32 off = sizeof(*hdr) + left; off + 4 <= size; ) {
        const UInt32 n = mwStaLE16(data + off + 2);
        if (n > size - off - 4) return 0;
        if (mwStaLE16(data + off) == MW8897_TLV_TYPE_CHANNELBANDLIST) {
            channels = data + off + 4;
            chanLen = n;
        }
        off += 4 + n;
    }
    UInt32 fed = 0;
    for (UInt32 i = 0; i < hdr->number_of_sets && left >= 2; ++i) {
        const UInt32 n = mwStaLE16(p);
        left -= 2;
        p += 2;
        if (n > left) break;
        const UInt8 *bss = p;
        p += n;
        left -= n;
        if (n < 19) continue;
        UInt8 channel = 0;
        bool rsn = false;
        UInt32 pos = 19;
        while (pos + 2 <= n) {
            const UInt32 len = bss[pos + 1];
            if (len > n - pos - 2) break;
            if (bss[pos] == 3 && len) channel = bss[pos + 2];
            if (bss[pos] == 48) rsn = true;
            pos += 2 + len;
        }
        if (pos != n) continue;
        if (channels && (i + 1) * 2 <= chanLen) channel = channels[2*i + 1];
        mwFeedBeacon(bss, n, bss[6], channel ? channel : 1, rsn);
        ++fed;
    }
    return fed;
}

bool
Marvell8897::mwScanLive()
{
    const MwSta &s = fSoftc.sta;
    return !s.abortScan && !fSoftc.commands.stopped && !fSoftc.radioDegraded &&
           (!fSoftc.resumeReinit || fSoftc.resumeInitActive) &&
           s.scanEpoch == s.session() &&
           (s.scan == MwStaScanLegacy || (!fSoftc.linkLostPending &&
            !fSoftc.joinPending && !fSoftc.assocPending && fSoftc.assocAid));
}

// The command dispatcher signals this predicate under cmdLock, including
// reports delivered before the command reply. No polling thread touches BARs.
bool
Marvell8897::mwWaitScanEvent(UInt32 seen, UInt32 stops, UInt64 deadline)
{
    IOLock *lock = fSoftc.cmdLock;
    if (!lock) return false;
    IOLockLock(lock);
    bool ready = false;
    const bool ext = fSoftc.sta.scan == MwStaScanExt;
    const UInt64 now = mwAbsMs();
    uint64_t end;
    clock_interval_to_deadline((UInt32)(deadline > now ? deadline - now : 0),
                               kMillisecondScale, &end);
    // The channel deadline bounds all wakeups, including unrelated events.
    for (UInt32 i = 0; i < MwCmdWaitMs && mwScanLive() && !fSoftc.serviceStop; ++i) {
        if (!ext && stops != fSoftc.bgScanStops) break;
        if (ext ? fSoftc.extScanFinal != 0 : seen != fSoftc.bgScanReports) {
            ready = true;
            break;
        }
        if (mwAbsMs() >= deadline || fSoftc.commands.fenced) break;
        IOLockSleepDeadline(lock, &fSoftc.sta.scan, end, THREAD_UNINT);
    }
    IOLockUnlock(lock);
    return ready;
}

bool
Marvell8897::mwStopScheduledScan()
{
    MwSta &s = fSoftc.sta;
    if (!s.bgArmed) return true;
    MwBgScanCfgHdr stop = {};
    stop.action = 1;
    stop.bss_type = 1;
    MwCmdReply reply;
    UInt16 size, result;
    if (!hwSendCommand(HOSTCMD_802_11_BG_SCAN_CONFIG, 1, sizeof(stop), &stop,
                       1000, reply, &size, &result) || result) return false;
    s.bgArmed = 0;
    ++s.scanStops;
    return true;
}

bool
Marvell8897::hwScan(bool full)
{
    (void)full;
    MwSta &sta = fSoftc.sta;
    if (sta.scan || (fSoftc.resumeReinit && !fSoftc.resumeInitActive) ||
        fSoftc.radioDegraded || fSoftc.commands.stopped) return false;
    const bool connected = fSoftc.assocAid && fSoftc.scanKeepLink && fSoftc.extScanOn;
    if (!mwStopScheduledScan()) return false;
    if (!connected && fSoftc.assocAid && !mwDeauthCurrent()) return false;
    const UInt64 start = mwAbsMs();
    sta.scanEpoch = sta.session();
    sta.abortScan = 0;
    sta.scan = connected ? (fSoftc.extScanBg ? MwStaScanBg : MwStaScanExt) : MwStaScanLegacy;
    ++fSoftc.scanCount;
    fSoftc.scanSeenCount = fSoftc.scanSsidPendCount = 0;
    const bool ok = sta.scan == MwStaScanBg ? hwScanBg(start) :
                    sta.scan == MwStaScanExt ? hwScanExt(start) : mwScanLegacy(start);
    const bool live = mwScanLive();
    if (!live) ++sta.scanCancelled;
    sta.scan = MwStaScanIdle;
    mwSignalWork();
    return ok && live;
}

bool
Marvell8897::mwScanLegacy(UInt64 start)
{
    MwChanParam chans[MwScanMax];
    const UInt32 total = mwStaChannels(chans, fSoftc.scanDwellMs);
    fSoftc.ic.ic_state = IEEE80211_S_SCAN;
    UInt32 count = 0;
    for (UInt32 pos = 0; pos < total; ) {
        if (!mwScanLive() || mwAbsMs() - start >= MwCmdWaitMs) return false;
        const UInt32 n = mwStaChunk(chans + pos, total - pos, MwScanDefault);
        if (!n) return false;
        UInt8 body[sizeof(MwScanCmd) + 10 + MwScanDefault * sizeof(MwChanParam)] = {};
        ((MwScanCmd *)body)->bss_mode = 1;
        MwTlvHdr *probe = (MwTlvHdr *)(body + sizeof(MwScanCmd));
        probe->type = MW8897_TLV_TYPE_NUMPROBES;
        probe->len = 2;
        const UInt16 probes = MW8897_SCAN_PROBES;
        memcpy(probe + 1, &probes, 2);
        MwTlvHdr *list = (MwTlvHdr *)(body + sizeof(MwScanCmd) + 6);
        list->type = MW8897_TLV_TYPE_CHANLIST;
        list->len = (UInt16)(n * sizeof(MwChanParam));
        memcpy(list + 1, chans + pos, list->len);
        MwCmdReply reply;
        UInt16 size, result;
        if (!hwSendCommand(HOSTCMD_802_11_SCAN, 1, sizeof(MwScanCmd) + 10 + list->len,
                           body, MwCmdTimeoutMs, reply, &size, &result) ||
            result || !mwScanLive()) return false;
        count += mwParseBss(reply.data(), size);
        ++fSoftc.sta.scanChunks;
        pos += n;
    }
    return mwScanCommit(count, count, total, start, false) != 0;
}

/*
 * Shared publish tail of hwScan() (legacy 0x0006) and hwScanExt() (0x0107):
 * keep the scan cache alive against airportd's setSCANCACHE_CLEAR, publish the
 * SSIDs + timestamp for the fast-join path, and prune nodes the sweep did not
 * see.
 */
UInt32
Marvell8897::mwScanCommit(UInt32 count, UInt32 fed, UInt32 channels, UInt64 scanT0,
                        bool keepLink)
{
    struct ieee80211com *ic = &fSoftc.ic;
    ic->ic_flags |= IEEE80211_F_ASCAN;
    fSoftc.scanAps = count;

    UInt32 nodes = 0, withSsid = 0;
    struct ieee80211_node *ni = NULL;
    RB_FOREACH(ni, ieee80211_tree, &ic->ic_tree) {
        nodes++;
        if (ni->ni_esslen)
            withSsid++;
        if (nodes <= 6) {
            MWLOG("scan: node%u essid=\"%.*s\" chan=%u rssi=%d esslen=%u",
                  nodes, (int)ni->ni_esslen, (const char *)ni->ni_essid,
                  ieee80211_chan2ieee(ic, ni->ni_chan), (int)ni->ni_rssi,
                  (unsigned)ni->ni_esslen);
        }
    }
    fSoftc.scanNodes = nodes;
    if (count > 0) {
        const UInt32 n = fSoftc.scanSsidPendCount < MW8897_SCAN_SSID_SLOTS
                       ? fSoftc.scanSsidPendCount : MW8897_SCAN_SSID_SLOTS;
        for (UInt32 i = 0; i < n; i++) {
            memcpy(fSoftc.scanSsid[i], fSoftc.scanSsidPend[i],
                   fSoftc.scanSsidPendLen[i]);
            fSoftc.scanSsidLen[i] = fSoftc.scanSsidPendLen[i];
        }
        fSoftc.scanSsidCount = n;
        fSoftc.lastScanMs = mwAbsMs();
    }
    fSoftc.scanLastMs = (UInt32)(mwAbsMs() - scanT0);
    MWLOG("scan: parsed %u APs, fed %u beacons, ic_tree nodes=%u (with ssid %u); "
          "ASCAN set so setSCANCACHE_CLEAR keeps them, %s; %u channels, %u ms",
          count, fed, nodes, withSsid,
          keepLink ? "link kept (ext scan)" : "state left at S_SCAN",
          channels, (unsigned)fSoftc.scanLastMs);
    if (count > 0) {
        mwPruneScanNodes();
    } else {
        MWLOG("scan: empty result, keeping the cached AP list (no pruning)");
    }
    return count > 0;
}

/*
 * Connected scan via HostCmd 0x0107 (mwifiex ext_scan), 2026-12-17.
 *
 * Why this command: 0x0006 is the pre-ext-scan API and this firmware refuses it
 * with a station associated - the command times out and leaves the whole
 * command channel dead (2026-11-06 23:04), which is why the refresh thread
 * stood down while associated. mwifiex's pcie8897 sets can_ext_scan=true and
 * uses 0x0107 for every scan, dropping to 2 channels per command when
 * media_connected (scan.c MWIFIEX_DEF_CHANNELS_PER_SCAN_CMD / 2); results
 * arrive out of band as EVENT_EXT_SCAN_REPORT (0x058) whose TLVs carry each
 * BSS (BSS_SCAN_RSP + BSS_SCAN_INFO with RSSI/channel), not in the command
 * response.
 *
 * The sweep runs on the refresh thread under the chip gate, like hwScan().
 * Each chunk is one command; the next is only sent after the previous chunk's
 * event with more_event == 0, which is exactly mwifiex's
 * mwifiex_check_next_scan_command() ordering. hwPollEventsOwned() copies the event
 * payloads into extScanBuf (it also runs inside command wait loops and must
 * not feed net80211); parsing and mwFeedBeacon happen here.
 *
 * Failure clears F_BGSCAN/F_DISABLE before returning so hwRefreshTask() does not
 * call end_scan() on a sweep that did not happen, and never deauthenticates:
 * the link stays up regardless of the outcome.
 */
bool
Marvell8897::hwScanExt(UInt64 scanT0)
{
    struct ieee80211com *ic = &fSoftc.ic;
    MwChanParam chans[MwScanMax];
    const UInt32 ci = mwStaChannels(chans, fSoftc.scanDwellMs);
    ic->ic_flags |= IEEE80211_F_BGSCAN | IEEE80211_F_DISABLE_BG_AUTO_CONNECT;
    fSoftc.extScanLen = 0;
    fSoftc.extScanOverflow = 0;
    fSoftc.extScanEvCount = 0;
    fSoftc.extScanFinal = 0;
    fSoftc.extScanRunning = 1;
    fSoftc.extScanActive = 1;
    __sync_synchronize();

    /*
     * One command for all 38 channels by default. Measured 2026-12-17: a
     * 2-channel first chunk was answered with EVENT 0x058, but sending the next
     * chunk 2 ms later left the firmware deaf to every HostCmd (the same wedge
     * signature as 0x0006 while associated). The firmware splits result events
     * itself through more_event, so a single command avoids the chained-command
     * path entirely. scan_chunk remains tunable for experiments.
     */
    const bool gaps = fSoftc.sta.fwApi == 15;
    const UInt32 limit = gaps ? MwScanSpecific : MwScanDefault / 2;
    UInt32 chunk = fSoftc.extScanChunk;
    if (!chunk || chunk > limit) chunk = limit;
    const UInt64 deadline = scanT0 + MwCmdWaitMs;
    UInt32 chunks = 0;
    bool ok = true;

    for (UInt32 off = 0; off < ci; off += chunk) {
        if (!mwScanLive() || mwAbsMs() >= deadline) {
            MWLOG("scan: ext sweep deadline reached after %u chunks", (unsigned)chunks);
            ok = false;
            break;
        }
        const UInt32 n = (ci - off < chunk) ? (ci - off) : chunk;
        UInt8 body[512];
        memset(body, 0, sizeof(body));
        UInt8 *p = body + sizeof(UInt32);       /* host_cmd_ds_802_11_scan_ext.reserved */
        MwTlvHdr *t = (MwTlvHdr *)p;
        t->type = MW8897_TLV_TYPE_BSS_MODE;
        t->len  = 1;
        p += sizeof(MwTlvHdr);
        *p++ = 1;                               /* MWIFIEX_BSS_MODE_INFRA */
        t = (MwTlvHdr *)p;
        t->type = MW8897_TLV_TYPE_NUMPROBES;
        t->len  = 2;
        p += sizeof(MwTlvHdr);
        {
            const UInt16 np = (UInt16)MW8897_SCAN_PROBES;
            memcpy(p, &np, 2);
            p += 2;
        }
        t = (MwTlvHdr *)p;
        t->type = MW8897_TLV_TYPE_CHANLIST;
        if (gaps) {
            t->type = MwScanGapTlv;
            t->len = 2;
            const UInt16 gap = MwScanGapMs;
            memcpy(t + 1, &gap, 2);
            p += 6;
            t = (MwTlvHdr *)p;
            t->type = MW8897_TLV_TYPE_CHANLIST;
        }
        t->len  = (UInt16)(n * sizeof(MwChanParam));
        p += sizeof(MwTlvHdr);
        memcpy(p, &chans[off], n * sizeof(MwChanParam));
        p += n * sizeof(MwChanParam);
        const UInt32 bodyLen = (UInt32)(p - body);
        if (bodyLen > sizeof(body)) {
            MWLOG("scan: ext body overflow (%u)", (unsigned)bodyLen);
            ok = false;
            break;
        }

        fSoftc.extScanFinal = 0;
        __sync_synchronize();
        MwCmdReply resp;
        UInt16 size = 0, result = 0;
        const UInt64 cmdT0 = mwAbsMs();

        const bool answered = hwSendCommand(HOSTCMD_802_11_SCAN_EXT, 1,
                                            (UInt16)bodyLen, body, 3000,
                                            resp, &size, &result);

        const UInt32 cmdMs = (UInt32)(mwAbsMs() - cmdT0);
        if (!answered || result != 0) {
            MWLOG("scan: ext chunk %u failed (n=%u answered=%u result=0x%04x "
                  "size=%u cmd=%u ms)", (unsigned)chunks, (unsigned)n,
                  answered ? 1u : 0u, result, size, (unsigned)cmdMs);
            ok = false;
            break;
        }
        /* Results arrive on the event ring; the service thread drains it. */
        const UInt64 waitStart = mwAbsMs();
        const bool final = mwWaitScanEvent(0, 0, deadline);
        const UInt32 waited = (UInt32)(mwAbsMs() - waitStart);
        MWLOG("scan: ext chunk %u n=%u cmd=%u ms final=%u wait=%u ms len=%u",
              (unsigned)chunks, (unsigned)n, (unsigned)cmdMs,
              fSoftc.extScanFinal ? 1u : 0u, (unsigned)waited,
              (unsigned)fSoftc.extScanLen);
        if (!final) {
            MWLOG("scan: ext chunk %u cancelled or missing final event",
                  (unsigned)chunks);
            ok = false;
            break;
        }
        chunks++;
    }

    fSoftc.extScanActive = 0;
    fSoftc.extScanRunning = 0;
    fSoftc.extScanChunks = chunks;
    fSoftc.sta.scanChunks += chunks;
    if (!mwScanLive()) {
        ic->ic_flags &= ~(IEEE80211_F_BGSCAN | IEEE80211_F_DISABLE_BG_AUTO_CONNECT);
        return false;
    }

    /*
     * Parse whatever complete events were collected, even when a command
     * answer was missed: a single 38-channel command may already have delivered
     * every BSS on the event ring before its completion was lost.
     */
    static UInt8 desc[19 + 1024];
    UInt32 count = 0, fed = 0, pos = 0;
    while (pos + 7 <= fSoftc.extScanLen) {
        const UInt8 *ev = fSoftc.extScanBuf + pos;
        const UInt32 bufSize = (UInt32)ev[4] | ((UInt32)ev[5] << 8);
        const UInt8 numSets = ev[6];
        const UInt32 recLen = 7 + bufSize;
        if (recLen > fSoftc.extScanLen - pos) {
            MWLOG("scan: ext event truncated at %u (need %u, have %u)",
                  (unsigned)pos, (unsigned)recLen,
                  (unsigned)(fSoftc.extScanLen - pos));
            break;
        }
        const UInt8 *p = ev + 7;
        UInt32 left = bufSize;
        for (UInt8 i = 0; i < numSets && left >= 4; i++) {
            const UInt16 type = *(const UInt16 *)p;
            const UInt16 tlen = *(const UInt16 *)(p + 2);
            if (type != MW8897_TLV_TYPE_BSS_SCAN_RSP || tlen > left - 4)
                break;
            const UInt8 *d = p + 4;
            const UInt32 dlen = tlen;
            p += sizeof(MwTlvHdr) + tlen;
            left -= sizeof(MwTlvHdr) + tlen;
            const UInt8 *info = NULL;
            while (left >= 4) {
                const UInt16 t2 = *(const UInt16 *)p;
                const UInt16 l2 = *(const UInt16 *)(p + 2);
                if (t2 == MW8897_TLV_TYPE_BSS_SCAN_RSP)
                    break;                      /* next BSS starts here */
                if (l2 > left - 4) {
                    left = 0;
                    break;
                }
                if (t2 == MW8897_TLV_TYPE_BSS_SCAN_INFO && l2 >= 16)
                    info = p + 4;
                p += sizeof(MwTlvHdr) + l2;
                left -= sizeof(MwTlvHdr) + l2;
            }
            if (dlen < 18 || dlen - 18 > 1024)
                continue;
            const UInt8 *bssid = d;
            const UInt8 *frm = d + 6;           /* timestamp, interval, cap, IEs */
            const UInt32 ielen = dlen - 18;
            const SInt32 rssi = info
                ? (SInt32)(SInt16)((UInt16)info[0] | ((UInt16)info[1] << 8))
                : -90;
            const UInt8 chan = info ? info[6] : 0;
            SInt32 mag = (rssi < 0) ? -rssi : rssi;
            if (mag > 127)
                mag = 127;
            memcpy(desc, bssid, 6);
            desc[6] = (UInt8)mag;
            memcpy(desc + 7, frm, 8);           /* timestamp */
            memcpy(desc + 15, frm + 8, 2);      /* beacon interval */
            memcpy(desc + 17, frm + 10, 2);     /* capability */
            memcpy(desc + 19, frm + 12, ielen);

            char ssid[33];
            UInt32 slen = 0;
            bool hasRsn = false, hasHtcap = false, hasVhtcap = false, hasVhtop = false;
            const UInt8 *ie = desc + 19;
            UInt32 r = ielen;
            while (r >= 2) {
                const UInt8 id = ie[0], l = ie[1];
                if ((UInt32)l + 2 > r)
                    break;
                if (id == 0 && l <= 32) {
                    memcpy(ssid, ie + 2, l);
                    slen = l;
                }
                if (id == 48) hasRsn = true;
                if (id == 45) hasHtcap = true;
                if (id == 191) hasVhtcap = true;
                if (id == 192) hasVhtop = true;
                ie += 2 + l;
                r -= 2 + l;
            }
            ssid[slen] = 0;
            MWLOG("scan: AP%u \"%s\" %02x:%02x:%02x:%02x:%02x:%02x rssi=-%u band=%u chan=%u rsn=%u ht=%u vht=%u/%u",
                  count, ssid, bssid[0], bssid[1], bssid[2], bssid[3], bssid[4],
                  bssid[5], (unsigned)mag, (unsigned)(chan > 14 ? 1 : 0),
                  (unsigned)chan, hasRsn ? 1 : 0, hasHtcap ? 1 : 0,
                  hasVhtcap ? 1 : 0, hasVhtop ? 1 : 0);
            mwFeedBeacon(desc, 19 + ielen, (UInt8)mag, chan, hasRsn);
            fed++;
            count++;
        }
        pos += recLen;
    }
    if (fSoftc.extScanOverflow)
        MWLOG("scan: ext buffer overflow, %u event(s) dropped",
              (unsigned)fSoftc.extScanOverflow);
    fSoftc.lastExtScanMs = mwAbsMs();
    if (!mwScanLive()) {
        ic->ic_flags &= ~(IEEE80211_F_BGSCAN | IEEE80211_F_DISABLE_BG_AUTO_CONNECT);
        return false;
    }
    if (!ok) {
        fSoftc.extScanFails++;
        fSoftc.extScanHoldUntil = mwAbsMs() + 60000;
        MWLOG("scan: ext sweep failed (chunks=%u bytes=%u aps=%u) - holding "
              "connected scans for 60 s",
              (unsigned)chunks, (unsigned)fSoftc.extScanLen, (unsigned)count);
    }
    if (count == 0) {
        ic->ic_flags &= ~(IEEE80211_F_BGSCAN | IEEE80211_F_DISABLE_BG_AUTO_CONNECT);
        return false;
    }
    if (ok)
        fSoftc.extScans++;
    MWLOG("scan: ext sweep done, %u chunks, %u bytes collected, %u APs%s",
          (unsigned)chunks, (unsigned)fSoftc.extScanLen, (unsigned)count,
          ok ? "" : " (partial: command completion missing)");
    return mwScanCommit(count, fed, ci, scanT0, true) != 0;
}

/*
 * Connected scan through the firmware's own background-scan task (2026-12-17).
 *
 * Upstream flow (mwifiex cfg80211.c sched_scan_start, sta_event.c
 * EVENT_BG_SCAN_REPORT, sta_cmdresp.c BG_SCAN_QUERY):
 *   1. HostCmd_CMD_802_11_BG_SCAN_CONFIG 0x006B enable=1 with the channel list
 *   2. firmware scans in its background task; EVENT_BG_SCAN_REPORT 0x018
 *   3. HostCmd_CMD_802_11_BG_SCAN_QUERY 0x006C returns the standard scan
 *      response (after a 4-byte report_condition)
 *   4. BG_SCAN_CONFIG enable=0 stops the scheduled scan
 * HostCmd 0x0107 (hwScanExt) completed its sweep but left the firmware command
 * CPU deaf afterwards, so this is the connected-scan path that keeps HostCmd
 * working.
 *
 * Queries are driven by firmware reports, never by polling the command
 * channel. The owner retains the reply until parsing is complete.
 */
bool
Marvell8897::hwScanBg(UInt64 scanT0)
{
    struct ieee80211com *ic = &fSoftc.ic;
    MwChanParam chans[MwScanMax];
    const UInt32 ci = mwStaChannels(chans, fSoftc.scanDwellMs);
    ic->ic_flags |= IEEE80211_F_BGSCAN | IEEE80211_F_DISABLE_BG_AUTO_CONNECT;
    UInt32 seenReports = fSoftc.bgScanReports;
    const UInt32 seenStops = fSoftc.bgScanStops;
    fSoftc.bgScanActive = 1;
    __sync_synchronize();

    UInt8 body[512];
    memset(body, 0, sizeof(body));
    MwBgScanCfgHdr *cfg = (MwBgScanCfgHdr *)body;
    cfg->action           = 1;          /* MWIFIEX_BGSCAN_ACT_SET */
    cfg->enable           = 1;
    cfg->bss_type         = 1;          /* MWIFIEX_BSS_MODE_INFRA */
    cfg->chan_per_scan    = (UInt8)ci;
    cfg->scan_interval    = fSoftc.bgScanIntervalMs;
    cfg->report_condition = 0x80000001u;/* SSID_MATCH | WAIT_ALL_CHAN_DONE, cfg80211.c */
    UInt8 *p = body + sizeof(MwBgScanCfgHdr);
    MwTlvHdr *t = (MwTlvHdr *)p;
    t->type = MW8897_TLV_TYPE_NUMPROBES;
    t->len  = 2;
    p += sizeof(MwTlvHdr);
    {
        const UInt16 np = (UInt16)MW8897_SCAN_PROBES;
        memcpy(p, &np, 2);
        p += 2;
    }
    t = (MwTlvHdr *)p;
    t->type = MW8897_TLV_TYPE_REPEAT_COUNT;
    t->len  = 2;
    p += sizeof(MwTlvHdr);
    {
        const UInt16 rc = 6;            /* MWIFIEX_BGSCAN_REPEAT_COUNT */
        memcpy(p, &rc, 2);
        p += 2;
    }
    t = (MwTlvHdr *)p;
    t->type = MW8897_TLV_TYPE_WILDCARDSSID;
    t->len  = 1;
    p += sizeof(MwTlvHdr);
    *p++ = 32;                          /* max_ssid_length: wildcard */
    t = (MwTlvHdr *)p;
    t->type = MW8897_TLV_TYPE_CHANLIST;
    t->len  = (UInt16)(ci * sizeof(MwChanParam));
    p += sizeof(MwTlvHdr);
    memcpy(p, chans, ci * sizeof(MwChanParam));
    p += ci * sizeof(MwChanParam);
    const UInt32 bodyLen = (UInt32)(p - body);
    if (bodyLen > sizeof(body)) {
        MWLOG("scan: bg config overflow (%u)", (unsigned)bodyLen);
        fSoftc.bgScanActive = 0;
        ic->ic_flags &= ~(IEEE80211_F_BGSCAN | IEEE80211_F_DISABLE_BG_AUTO_CONNECT);
        return false;
    }

    bool ok = true;
    MwCmdReply resp;
    UInt16 size = 0, result = 0;

    bool answered = hwSendCommand(HOSTCMD_802_11_BG_SCAN_CONFIG, 1,
                                  (UInt16)bodyLen, body, 1500,
                                  resp, &size, &result);

    if (!answered || result != 0) {
        MWLOG("scan: bg config failed (answered=%u result=0x%04x size=%u)",
              answered ? 1u : 0u, result, size);
        ok = false;
    } else {
        fSoftc.sta.bgArmed = 1;
        MWLOG("scan: bg config ok (size=%u, interval=%u ms)", size,
              (unsigned)fSoftc.bgScanIntervalMs);
    }

    UInt32 count = 0, fed = 0;
    UInt32 attempts = 0;
    if (ok) {
        // sta_event.c:849 and scan.c:2754. One flush query per report,
        // including early reports. An empty report leaves the scan armed.
        const UInt64 rStart = mwAbsMs();
        const UInt64 deadline = scanT0 + fSoftc.bgScanIntervalMs + MwCmdWaitMs; // existing connected scan budget
        bool gotResults = false;
        while (ok && !gotResults && mwAbsMs() < deadline &&
               mwWaitScanEvent(seenReports, seenStops, deadline)) {
            seenReports = fSoftc.bgScanReports;
            ++fSoftc.sta.scanReports;
            const UInt8 flush = 1;
            answered = hwSendCommand(HOSTCMD_802_11_BG_SCAN_QUERY, 0, sizeof(flush),
                                     &flush, 1500, resp, &size, &result);
            ++attempts;
            if (!answered || result || size < 4 + sizeof(MwScanRspHdr)) {
                MWLOG("scan: bg query failed (answered=%u result=%u size=%u)",
                      answered ? 1u : 0u, result, size);
                ok = false;
                break;
            }
            const MwScanRspHdr *hdr = (const MwScanRspHdr *)(resp.data() + 4);
            gotResults = hdr->number_of_sets && hdr->bss_descript_size &&
                         hdr->bss_descript_size <= size - 4 - sizeof(*hdr);
        }
        if (ok && !gotResults) {
            MWLOG("scan: bg no results after %u ms (queries=%u)",
                  (unsigned)(mwAbsMs() - rStart), (unsigned)attempts);
            ok = false;
        }
        if (ok && gotResults && mwScanLive()) {
            count = fed = mwParseBss(resp.data() + 4, size - 4);
            ok = count != 0;
        }
    }
    if (fSoftc.bgScanStops != seenStops) fSoftc.sta.bgArmed = 0;
    if (!fSoftc.commands.stopped && !mwStopScheduledScan()) ok = false;
    fSoftc.bgScanActive = 0;

    fSoftc.lastExtScanMs = mwAbsMs();
    if (!mwScanLive()) {
        ic->ic_flags &= ~(IEEE80211_F_BGSCAN | IEEE80211_F_DISABLE_BG_AUTO_CONNECT);
        return false;
    }
    if (!ok) {
        fSoftc.extScanFails++;
        fSoftc.extScanHoldUntil = mwAbsMs() + 60000;
        MWLOG("scan: bg sweep failed (aps=%u) - holding connected scans for 60 s",
              (unsigned)count);
    }
    if (count == 0) {
        ic->ic_flags &= ~(IEEE80211_F_BGSCAN | IEEE80211_F_DISABLE_BG_AUTO_CONNECT);
        return false;
    }
    if (ok)
        fSoftc.extScans++;
    MWLOG("scan: bg sweep done, %u APs (ok=%u)", (unsigned)count, ok ? 1u : 0u);
    return mwScanCommit(count, fed, ci, scanT0, true) != 0;
}

/*
 * Cheap stall recovery: republish the read pointer only.
 *
 * The full re-arm rewrites all 32 descriptors, including any the firmware is
 * currently filling; when the stall repeats during a download that is more
 * than it is worth. Empty in the 8897 phase encoding is rd = wr ^ 0x400, not
 * rd = wr: the host pointer carries the opposite rollover bit from the
 * firmware's write pointer. "One slot behind" was tried on 2026-10-31 18:20
 * and made the firmware stop; that was a different (invalid) encoding, not
 * the upstream phase relationship.
 */
void
Marvell8897::mwRxNudge()
{
    fSoftc.rxRd = (fSoftc.rxWr ^ MW8897_RX_WRAP_BIT) & MW8897_RX_PTR_MASK;
    fSoftc.rxWrLast = fSoftc.rxWr;
    hwPublishPtrs();

    fSoftc.rxNudges++;
    fSoftc.rxStallTicks = 0;
    fSoftc.rxTxAtStall = fSoftc.txSent;
    mwTrace("rx nudge");
}

/*
 * Re-arm the RX ring after a stall.
 *
 * Every descriptor is rewritten with the buffer it always owns (same paddr,
 * full length, SOP|EOP) and the read pointer is set to the firmware's write
 * pointer - anything before it is by definition consumed. Bounded: only the
 * 32 descriptors of the ring, no allocation, no chip access beyond the pointer
 * publish.
 */
void
Marvell8897::mwRxResync()
{
    UInt8 *ring = fSoftc.rxRing ? (UInt8 *)fSoftc.rxRing->getBytesNoCopy() : NULL;
    if (ring == NULL || fSoftc.rxBufs == NULL)
        return;
    const IOPhysicalAddress pa = fSoftc.rxBufsAddr ? fSoftc.rxBufsAddr
        : fSoftc.rxBufs->getPhysicalAddress();

    for (UInt32 i = 0; i < MW8897_MAX_TXRX_BD; i++) {
        MwPfuDesc *d = (MwPfuDesc *)(ring + i * MW8897_TXRX_BD_SIZE);
        d->paddr    = (UInt32)(pa + i * MW8897_RX_BUF_SIZE);
        d->len      = (UInt16)MW8897_RX_BUF_SIZE;
        d->frag_len = (UInt16)MW8897_RX_BUF_SIZE;
        d->offset   = 0;
        d->flags    = MW8897_RX_BD_FLAGS;
    }
    __sync_synchronize();

    /*
     * Empty in the 8897 phase encoding: rd = wr ^ rollover bit. The host
     * pointer must carry the opposite wrap bit from the firmware's write
     * pointer, exactly as mwifiex's initial 0x400/0x000 pair does.
     * "One behind" was tried on 2026-10-31 18:20 and made the firmware stop;
     * that was a different invalid encoding (see mwRxNudge).
     */
    if (fSoftc.rxRingMap != NULL)
        fSoftc.rxRingMap->writeBytes(0, ring,
            MW8897_MAX_TXRX_BD * MW8897_TXRX_BD_SIZE);
    fSoftc.rxRd = (fSoftc.rxWr ^ MW8897_RX_WRAP_BIT) & MW8897_RX_PTR_MASK;
    fSoftc.rxWrLast = fSoftc.rxWr;
    hwPublishPtrs();

    fSoftc.rxResyncs++;
    fSoftc.rxStallTicks = 0;
    fSoftc.rxTxAtStall = fSoftc.txSent;
    MWLOG("rx: ring re-armed after a stall (#%u, wr=0x%x rd=0x%x tx=%u)",
          (unsigned)fSoftc.rxResyncs, fSoftc.rxWr, fSoftc.rxRd,
          (unsigned)fSoftc.txSent);
    mwTrace("rx resync");
}

/*
 * Last-resort recovery: re-arm the firmware data path.
 *
 * MAC_CONTROL with RX|TX|ETHERII is what enables the data path after firmware
 * download (hwEnableDataPath). Sending it right after every association was
 * tried on 2026-10-30 (8f478ef2) and cost the boot case its connectivity, so it
 * is only used here - when the ring re-arm has failed three times in a row on a
 * link that is demonstrably sending - and after a firmware-reported link loss,
 * where the firmware has already dropped its side anyway.
 */
void
Marvell8897::mwRxEscalate()
{
    fSoftc.rxStallStreak = 0;
    fSoftc.rxStallTicks = 0;
    fSoftc.rxTxAtStall = fSoftc.txSent;

    /*
     * rxauto=0 (2026-11-10): leave a stalled ring exactly as the firmware left
     * it. Every snapshot so far was taken after this ladder had already
     * rewritten the descriptors or the read pointer, so the pristine stall
     * state has never been captured; with the ladder off the freeze snapshot
     * is the firmware's own state and nothing else.
     */
    if (!fSoftc.rxAuto) {
        fSoftc.rxHeld++;
        return;
    }

    /*
     * MAC_CONTROL is a bring-up command upstream: it is prepared once from the
     * init path and never re-sent to a running station. Re-sending it was this
     * HAL's own idea of "re-arm the data path", and the 2026-11-07 12:10 capture
     * shows what it looks like when the firmware's data engine is gone rather
     * than merely stalled: rxEscalations reached 20 in 12 minutes, every
     * re-send was accepted by the command CPU (SCRATCH_3 READY, RSSI answers
     * arriving, cmd.timeouts 0) and the RX write pointer never moved again.
     *
     * Two per association is the whole budget. The transient stalls this
     * watchdog exists for recovered on the first or second escalation in every
     * capture where the link came back (2026-10-31 16:20 and 18:20, switch
     * instant), so the budget costs nothing in the case that works. Past it the
     * pointer-only nudge is used instead: it cannot disturb the firmware and it
     * still recovers the case where only our read pointer lost sync.
     */
    if (fSoftc.escThisAssoc >= MW8897_ESC_PER_ASSOC) {
        mwRxNudge();
        return;
    }
    fSoftc.escThisAssoc++;
    fSoftc.rxEscalations++;
    MWLOG("rx: stall survived three re-arms, re-sending MAC_CONTROL (#%u, this assoc %u/%u)",
          (unsigned)fSoftc.rxEscalations, (unsigned)fSoftc.escThisAssoc,
          (unsigned)MW8897_ESC_PER_ASSOC);
    mwTrace("rx escalate");
    if (hwEnableDataPath())
        mwRxResync();
}

/*
 * Remove scan-table nodes the most recent scan did not return.
 *
 * Same traversal as net80211's own ieee80211_clean_inactive_nodes()
 * (ieee80211_node.c:2333-2355): save the next pointer before freeing, never
 * touch a node someone holds a reference to, and never touch ic_bss - that is
 * the association, not a scan result.
 */
void
Marvell8897::mwPruneScanNodes()
{
    struct ieee80211com *ic = &fSoftc.ic;
    struct ieee80211_node *ni, *next;
    UInt32 removed = 0;

    for (ni = RB_MIN(ieee80211_tree, &ic->ic_tree); ni != NULL; ni = next) {
        next = RB_NEXT(ieee80211_tree, &ic->ic_tree, ni);
        if (ni == ic->ic_bss || ni->ni_refcnt > 0)
            continue;
        bool seen = false;
        for (UInt32 i = 0; i < fSoftc.scanSeenCount; i++) {
            if (IEEE80211_ADDR_EQ(fSoftc.scanSeen[i], ni->ni_bssid)) {
                seen = true;
                break;
            }
        }
        if (!seen) {
            ieee80211_free_node(ic, ni);
            removed++;
        }
    }
    if (removed)
        MWLOG("scan: pruned %u node(s) not present in this scan", removed);
}

/*
 * net80211/iwm RSSI convention: the drivers store 100 + dBm (a 0..~100
 * percentage-style value) and the overlay converts back with -100 on the way
 * out. Anything outside a sane dBm range is clamped instead of wrapping.
 */
static UInt8
mwNormRssi(int dbm)
{
    if (dbm > -10)
        dbm = -10;
    if (dbm < -95)
        dbm = -95;
    return (UInt8)(100 + dbm);
}

// IOCTL readers never issue synchronous HostCmd or retain a BSS pointer.
bool
Marvell8897::mwReadLink(MwLink &out)
{
    bzero(&out, sizeof(out));
    if (!fSoftc.chPtrLock) return false;
    IOLockLock(fSoftc.chPtrLock);
    const bool ok = fSoftc.enabled && fSoftc.assocAid && !fSoftc.linkLostPending &&
        !fSoftc.radioDegraded && !fSoftc.resumeReinit && !fSoftc.serviceStop &&
        fSoftc.ic.ic_state == IEEE80211_S_RUN && fSoftc.sta.active(fSoftc.link.epoch);
    if (ok) out = fSoftc.link;
    IOLockUnlock(fSoftc.chPtrLock);
    return ok;
}

int16_t Marvell8897::getBSSNoise()
{
    MwLink s;
    return mwReadLink(s) ? s.level(true) : 0;
}

int Marvell8897::getTxNSS()
{
    MwLink s;
    return mwReadLink(s) && s.has(MwTxRate) ? s.tx.nss : 0;
}

/*
 * HostCmd 0x0086 MEM_ACCESS: the last remaining view into a wedged firmware
 * (2026-11-11).
 *
 * The PCIe-side dump (0xEE into SCRATCH_13, memory back through
 * 0xCF8..0xCFF) dies WITH the firmware: two captures 40 s apart on a wedged
 * chip differed in 94% of their bytes and the region table read
 * "60:809334881", i.e. nothing was being served (docs/FIRMWARE-DUMP.md §4).
 * Commands, however, keep being answered after the wedge - RSSI polling,
 * scanning and HostCmd all still work, which is the whole reason the loss is
 * hard to see. So the only observation channel left is a command that reads
 * firmware memory through the command CPU.
 *
 * mwifiex has exactly that command (fw.h:367 HostCmd_CMD_MEM_ACCESS 0x0086,
 * sta_cmd.c:1085-1115, response sta_cmdresp.c:767-776): payload
 * {u16 action, u16 reserved, u32 addr, u32 value}, action 0 = GET, and the
 * response echoes {addr, value}. This HAL never sent it.
 *
 * Safety comes from the address table, not from the firmware: every address is
 * inside the first 64 KB of ITCM, the region the healthy dump captured in full
 * (artifacts/fwdump/fwdump-1-224314.bin). An unmapped address could fault the
 * firmware side, so nothing outside that snapshot is ever touched. The healthy
 * word at each address is in the comment, so a wedged read is comparable
 * without another reference run.
 */
static const UInt32 kMwMemProbeAddr[16] = {
    0x00000, 0x00004,   /* 0xE59FF01C 0xE59FF01C  vector table (1c f0 9f e5) */
    0x00010, 0x00014,   /* 0xE59FF01C 0xE59FF01C                            */
    0x00030, 0x00034,   /* 0xFFD56CFC 0xFFD56D0C  relocated handler literals */
    0x01000, 0x02000,   /* 0x69DB6A5A 0x00000000                            */
    0x0239C, 0x04000,   /* 0x00000600 0x00800428                            */
    0x06000, 0x08000,   /* 0x000E8040 0x00000000                            */
    0x0C000, 0x0F000,   /* 0x06E80400 0x903636BF                            */
    0x0FFF0, 0x0FFFC    /* 0x07070707 0x00000000                            */
};

#define MW_MEMPROBE_WALL_MS   900u   /* whole probe (AGENTS rule 11)          */
#define MW_MEMPROBE_CMD_MS    150u   /* one MEM_ACCESS command                */
#define MW_MEMPROBE_MAX_FAIL  4u     /* stop before the channel looks dead    */

/*
 * One 0x0086 GET, counted nowhere: mwMemRead() wraps it for the 16-word probe
 * and the chunked scan counts its own reads, so the two instruments do not
 * pollute each other's counters in ioreg.
 */
bool
Marvell8897::mwMemReadEx(UInt32 addr, UInt32 *val)
{
    if (val != NULL)
        *val = 0xFFFFFFFFu;
    if (fSoftc.cmdDma == NULL || fSoftc.rspDma == NULL)
        return false;
    if (fSoftc.radioDegraded || fSoftc.cmdInFlight)
        return false;

    /* {u16 action, u16 reserved, u32 addr, u32 value} - fw.h:1910-1915 */
    UInt8 body[12];
    memset(body, 0, sizeof(body));
    *(UInt16 *)(body + 0) = 0;              /* HostCmd_ACT_GEN_GET (fw.h:455) */
    *(UInt32 *)(body + 4) = addr;
    *(UInt32 *)(body + 8) = 0;

    MwCmdReply resp;
    UInt16 size = 0, result = 0;
    if (!hwSendCommand(HOSTCMD_MEM_ACCESS, 0, sizeof(body), body,
                       MW_MEMPROBE_CMD_MS, resp, &size, &result))
        return false;
    if (resp.data() == NULL || size < sizeof(body) || result != 0)
        return false;
    if (val != NULL)
        *val = *(const UInt32 *)(resp.data() + 8);
    return true;
}

bool
Marvell8897::mwMemRead(UInt32 addr, UInt32 *val)
{
    if (mwMemReadEx(addr, val)) {
        fSoftc.memProbeOk++;
        return true;
    }
    fSoftc.memProbeFail++;
    return false;
}

void
Marvell8897::mwMemProbe(const char *why, bool force)
{
    if (!force && fSoftc.memProbeOn == 0)
        return;
    if (fSoftc.radioDegraded)
        return;

    const UInt64 t0 = mwAbsMs();
    fSoftc.memProbeSeq++;
    fSoftc.memProbeOk = 0;
    fSoftc.memProbeFail = 0;
    fSoftc.memProbeWhy = (why != NULL) ? why : "?";
    UInt32 n = 0;
    for (UInt32 i = 0; i < 16; i++) {
        if ((mwAbsMs() - t0) >= MW_MEMPROBE_WALL_MS)
            break;                          /* wall-clock budget, not a count */
        if (fSoftc.memProbeFail >= MW_MEMPROBE_MAX_FAIL)
            break;
        fSoftc.memAddr[i] = kMwMemProbeAddr[i];
        fSoftc.memVal[i] = 0xFFFFFFFFu;
        (void)mwMemRead(kMwMemProbeAddr[i], &fSoftc.memVal[i]);
        n++;
    }
    fSoftc.memProbeN = n;
    /*
     * One line with the first four words. Healthy, [0] must read 0xE59FF01C
     * (the ARM vector instruction 1c f0 9f e5): that single value proves the
     * command really reached firmware memory rather than echoing our buffer.
     */
    MWLOG("mem: probe #%u (%s) n=%u ok=%u fail=%u [0]=0x%08x [1]=0x%08x "
          "[2]=0x%08x [3]=0x%08x",
          (unsigned)fSoftc.memProbeSeq, fSoftc.memProbeWhy, (unsigned)n,
          (unsigned)fSoftc.memProbeOk, (unsigned)fSoftc.memProbeFail,
          fSoftc.memVal[0], fSoftc.memVal[1], fSoftc.memVal[2],
          fSoftc.memVal[3]);
    mwTrace("mem probe");
}

/*
 * Chunked ITCM scan (2026-11-20): the read-only instrument the wedge needs.
 *
 * The 16-word probe above answers "can the command CPU still read ITCM?". It
 * cannot answer "what changed", because its addresses were picked for being
 * stable. This walks the whole 64 KB the healthy dump covers, 64 words (256 B)
 * per chunk, reduces each chunk to a CRC and keeps the words themselves, so a
 * chunk that changed can be reported address by address.
 *
 * Why a recent reference and not the healthy dump file: two healthy dumps 21
 * minutes apart already differ in 0/256 words on the code pages but 163-227/256
 * on the stack pages (artifacts/fwdump/fwdump-1-222204.bin vs
 * fwdump-1-224314.bin). Comparing against an old image would report the stack,
 * not the wedge. So each chunk carries memScanStable[c] = passes in a row
 * without a change, and a capture pass only re-reads the chunks above
 * memscan_stable. That makes the question sharp: "which word had been stable
 * for N passes and changed in the pass after RX died?"
 *
 * Bounds (AGENTS.md rule 11): one chunk per service tick, MW_MEMSCAN_SLICE_MS
 * per tick, 4 consecutive read failures abort, one pass per memscan_period, at
 * most 8 capture passes per boot (the freeze ring's own limit), and a capture
 * stops at memscan_capture ms. Nothing here writes firmware memory.
 */
static inline UInt32
mwMemScanSeed(UInt32 chunk)
{
    return 0x811C9DC5u ^ chunk;
}

static inline UInt32
mwMemScanMix(UInt32 crc, UInt32 word)
{
    return (crc * 33u) ^ word;
}

/*
 * Read one chunk, compare it with the stored reference, log the word-level
 * difference and roll the reference forward.
 *
 * flags: 1 = may log the diff (up to memscan_dump chunks per pass), 2 = record
 * the first candidate's words for ioreg.
 * Return: 1 = complete, 0 = gave up (chip gate or repeated read failures),
 *        -1 = the caller's wall-clock budget ran out mid-chunk.
 */
int
Marvell8897::mwMemScanChunk(UInt32 chunk, UInt64 t0, UInt64 budgetMs,
                          UInt32 flags, UInt32 *diffWords)
{
    UInt32 cur[MW_MEMSCAN_CHUNK_WORDS];
    const UInt32 base = chunk * MW_MEMSCAN_CHUNK_WORDS;
    UInt32 crc = mwMemScanSeed(chunk);
    UInt32 fails = 0;
    UInt32 i = 0;

    if (diffWords != NULL)
        *diffWords = 0;
    while (i < MW_MEMSCAN_CHUNK_WORDS) {
        if (budgetMs != 0 && (mwAbsMs() - t0) >= budgetMs)
            return -1;
        if (fSoftc.cmdInFlight || fSoftc.radioDegraded)
            return 0;
        UInt32 val = 0;
        if (!mwMemReadEx(fSoftc.memScanBase + (base + i) * 4u, &val)) {

            fSoftc.memScanFail++;
            if (++fails >= MW_MEMSCAN_MAX_FAIL)
                return 0;
            IOSleep(1);
            /* Same word again: skipping it would look like a change. */
            continue;
        }
        fails = 0;
        fSoftc.memScanOk++;
        fSoftc.memScanWords++;
        cur[i] = val;
        crc = mwMemScanMix(crc, val);
        i++;
    }

    UInt32 diffs = 0;
    if (fSoftc.memScanPass != 0 && crc != fSoftc.memScanCrc[chunk]) {
        for (UInt32 k = 0; k < MW_MEMSCAN_CHUNK_WORDS; k++) {
            if (cur[k] != fSoftc.memScanRef[base + k])
                diffs++;
        }
    }
    if (diffWords != NULL)
        *diffWords = diffs;

    const UInt32 stable = fSoftc.memScanStable[chunk];
    const bool interesting = (stable >= fSoftc.memScanStableMin);
    if (diffs != 0) {
        /*
         * Recording (capture) is independent of the stability filter: an
         * unfiltered capture still has to publish something, otherwise a boot
         * with only one completed pass reports "cand=0" and the reader cannot
         * tell "nothing moved" from "nothing was compared". The most stable
         * changing chunk wins; the periodic pass never records (flags has no
         * bit 2).
         */
        if ((flags & 2u) != 0 &&
            (fSoftc.memScanCandChunk == 0xFFFFFFFFu ||
             stable > fSoftc.memScanCandStable)) {
            for (UInt32 k = 0; k < MW_MEMSCAN_CHUNK_WORDS; k++) {
                fSoftc.memScanCandBase[k] = fSoftc.memScanRef[base + k];
                fSoftc.memScanCandVal[k] = cur[k];
            }
            fSoftc.memScanCandChunk = chunk;
            fSoftc.memScanCandStable = stable;
        }
        /*
         * Logging stays filtered: printing the stack pages every pass is the
         * noise the stability counter exists to remove.
         */
        if ((flags & 1u) != 0 && interesting &&
            fSoftc.memScanLogged < fSoftc.memScanDump) {
            UInt32 shown = 0;
            fSoftc.memScanLogged++;
            MWLOG("memscan: chunk 0x%05x changed after %u stable passes "
                  "(diffs=%u of %u)",
                  (unsigned)(fSoftc.memScanBase + base * 4u),
                  (unsigned)stable, (unsigned)diffs,
                  (unsigned)MW_MEMSCAN_CHUNK_WORDS);
            for (UInt32 k = 0; k < MW_MEMSCAN_CHUNK_WORDS &&
                               shown < MW_MEMSCAN_LOG_WORDS; k++) {
                if (cur[k] == fSoftc.memScanRef[base + k])
                    continue;
                MWLOG("memscan:   0x%05x 0x%08x -> 0x%08x",
                      (unsigned)(fSoftc.memScanBase + (base + k) * 4u),
                      fSoftc.memScanRef[base + k], cur[k]);
                shown++;
            }
            if (diffs > shown)
                MWLOG("memscan:   ... %u more changed words in this chunk",
                      (unsigned)(diffs - shown));
        }
    }

    for (UInt32 k = 0; k < MW_MEMSCAN_CHUNK_WORDS; k++)
        fSoftc.memScanRef[base + k] = cur[k];
    fSoftc.memScanCrc[chunk] = crc;
    if (fSoftc.memScanPass == 0 || diffs != 0) {
        fSoftc.memScanStable[chunk] = 0;
    } else if (fSoftc.memScanStable[chunk] < 0xFFFFu) {
        fSoftc.memScanStable[chunk]++;
    }
    return 1;
}

/*
 * Paced pass: one chunk per service tick, and only while the link is quiet.
 *
 * The idle gate is the point. A chunk blocks this thread for the duration of 64
 * commands, and the RX drain shares this thread; gating on rxIdleTicks > 25
 * (~0.5 s without a frame) means a link that carries data is never slowed by
 * the instrument, while a link that has stopped delivering is exactly when it
 * runs. The scan pauses, it does not queue up: the next tick re-checks the gate.
 */
void
Marvell8897::mwMemScanTick()
{
    if (fSoftc.memScanOn == 0 || fSoftc.radioDegraded)
        return;
    if (fSoftc.memScanBaseBad != 0)
        return;                            /* window base unreadable */
    /*
     * Checked on entry, not only after a good chunk: the failure path returns
     * before the old check, so a region that answers for a while and then
     * errors never tripped it (measured 2026-11-22 00:52: 471 failures on
     * 0x04000000 without the scan ever disabling itself).
     */
    if ((fSoftc.memScanFail - fSoftc.memScanPassFails) >
        MW_MEMSCAN_PASS_FAIL_MAX) {
        fSoftc.memScanBaseBad = 1;
        MWLOG("memscan: %u read failures on base 0x%08x - scan disabled",
              (unsigned)(fSoftc.memScanFail - fSoftc.memScanPassFails),
              fSoftc.memScanBase);
        return;
    }
    if (fSoftc.memScanPauseUntil != 0) {   /* mid-pass gap between windows */
        if (mwAbsMs() < fSoftc.memScanPauseUntil)
            return;
        fSoftc.memScanPauseUntil = 0;
    }
    if (fSoftc.assocAid == 0 || fSoftc.enabled == 0 || fSoftc.cmdInFlight ||
        fSoftc.joinPending || fSoftc.assocPending)
        return;
    if (fSoftc.memScanChunk == 0 && fSoftc.memScanStartMs == 0 &&
        mwAbsMs() < fSoftc.memScanNextMs)
        return;                            /* pacing between passes */
    if (fSoftc.rxIdleTicks <= 25)
        return;                            /* real traffic first */

    if (fSoftc.memScanChunk == 0 && fSoftc.memScanStartMs == 0) {
        /*
         * Smoke-test the window base once before committing to 16k reads.
         *
         * memscan_base selects which 64 KB window the scan walks (ITCM by
         * default, a DRAM region for the 2026-11-21 experiment). A wrong base
         * would otherwise mean a whole pass of failures against whatever is
         * unmapped there, and on this part a bad read can cost the firmware
         * its command CPU. One read decides, and a failure disables the scan
         * for the rest of the boot instead of retrying forever.
         */
        if (fSoftc.memScanBase != MW_MEMSCAN_BASE) {
            UInt32 probe = 0;
            if (!mwMemReadEx(fSoftc.memScanBase, &probe)) {
                fSoftc.memScanBaseBad = 1;
                MWLOG("memscan: base 0x%08x not readable, scan disabled for "
                      "this boot", fSoftc.memScanBase);
                return;
            }
            MWLOG("memscan: base 0x%08x readable, first word 0x%08x",
                  fSoftc.memScanBase, probe);
        }
        fSoftc.memScanStartMs = mwAbsMs();
        fSoftc.memScanChanged = 0;
        fSoftc.memScanLogged = 0;
        fSoftc.memScanPassFails = fSoftc.memScanFail;
        /*
         * memScanCandChunk is deliberately NOT cleared here: only a capture
         * pass writes it, and the 2 s publisher may not have seen the previous
         * one yet. Losing the wedge answer to a pass boundary would be silly.
         */
    }

    UInt32 diffs = 0;
    const int rc = mwMemScanChunk(fSoftc.memScanChunk, mwAbsMs(),
                                  MW_MEMSCAN_SLICE_MS, 1u, &diffs);
    if (rc != 1) {
        /*
         * A slice that runs out mid-chunk means the next tick re-reads this
         * chunk from word 0. Counting it is what makes that visible: 2026-11-21
         * the counter was absent and `words` grew while `pass` stayed 0.
         */
        if (rc < 0)
            fSoftc.memScanStalls++;
        return;
    }
    if (diffs != 0)
        fSoftc.memScanChanged++;
    fSoftc.memScanChunk++;
    /*
     * Damage control for a region that answers for a while and then stops
     * (measured 2026-11-21 on 0x04000000: reads were fine up to ~8192 words,
     * then every 0x0086 timed out and the ITCM probe failed too). One pass of
     * blind retries is what kills the command CPU, so a pass that accumulates
     * more than MW_MEMSCAN_PASS_FAIL_MAX failures is abandoned and the scan
     * disabled for the boot.
     */
    if (fSoftc.memScanGapMs != 0 && fSoftc.memScanWindow != 0 &&
        fSoftc.memScanChunk < fSoftc.memScanChunks &&
        (fSoftc.memScanChunk % (fSoftc.memScanWindow /
                                MW_MEMSCAN_CHUNK_WORDS)) == 0) {
        fSoftc.memScanPauseUntil = mwAbsMs() + (UInt64)fSoftc.memScanGapMs;
    }
    if (fSoftc.memScanChunk >= fSoftc.memScanChunks)
        mwMemScanPassDone();
}

void
Marvell8897::mwMemScanPassDone()
{
    UInt32 stableN = 0;
    for (UInt32 c = 0; c < fSoftc.memScanChunks; c++) {
        if (fSoftc.memScanStable[c] >= fSoftc.memScanStableMin)
            stableN++;
    }
    fSoftc.memScanPass++;
    fSoftc.memScanPassMs = mwAbsMs() - fSoftc.memScanStartMs;
    fSoftc.memScanStableN = stableN;
    fSoftc.memScanChunk = 0;
    fSoftc.memScanStartMs = 0;
    fSoftc.memScanNextMs = mwAbsMs() + (UInt64)fSoftc.memScanPeriodMs;
    /*
     * Link power state once per pass (2026-11-21). The bring-up survey alone
     * cannot answer whether macOS turns ASPM/L1.1/L1.2 on later; mwAspmSurvey
     * logs only transitions, so this is a time series at memscan_period.
     */
    mwAspmSurvey("memscan");
    MWLOG("memscan: pass #%u (base 0x%08x) done in %u ms, %u/%u chunks changed, "
          "%u stable>=%u, words=%u ok=%u fail=%u",
          (unsigned)fSoftc.memScanPass, fSoftc.memScanBase,
          (unsigned)fSoftc.memScanPassMs,
          (unsigned)fSoftc.memScanChanged, (unsigned)fSoftc.memScanChunks,
          (unsigned)stableN, (unsigned)fSoftc.memScanStableMin,
          (unsigned)fSoftc.memScanWords, (unsigned)fSoftc.memScanOk,
          (unsigned)fSoftc.memScanFail);
    mwTrace("memscan pass");
}

/*
 * Capture pass at a declared loss (or any diagnostic capture): re-read only the
 * chunks that had been quiet, and report the ones that moved.
 *
 * This runs before the rebuild touches the command channel, so it is the last
 * view of the firmware state that killed RX. It is bounded by memscan_capture
 * ms and by the read retry cap; on a wedged chip a command can cost its full
 * timeout, so an incomplete pass is expected and is reported as such rather
 * than silently looking like "nothing changed".
 */
void
Marvell8897::mwMemScanCapture(const char *why)
{
    if (fSoftc.memScanOn == 0 || fSoftc.radioDegraded ||
        fSoftc.memScanBaseBad != 0)
        return;
    if (fSoftc.memScanPass == 0) {
        MWLOG("memscan: capture (%s) skipped - no completed pass to compare",
              (why != NULL) ? why : "?");
        return;
    }
    /*
     * Capped at the freeze ring's own limit (8 per boot, gFrz.seq >= 8): a
     * capture costs up to memscan_capture ms, so the instrument must never be
     * able to run longer than the recovery it precedes.
     */
    if (fSoftc.memScanCaptureN >= 8)
        return;
    if (fSoftc.assocAid == 0 || fSoftc.enabled == 0)
        return;

    /*
     * A command may be in flight (the RSSI poll shares this channel). Wait for
     * it, bounded: starting mid-command would read four failures and abort.
     */
    for (UInt32 wait = 0; wait < 20 && fSoftc.cmdInFlight; wait++)
        IOSleep(1);
    if (fSoftc.cmdInFlight)
        return;

    fSoftc.memScanCaptureN++;
    fSoftc.memScanCand = 0;
    fSoftc.memScanCandChunk = 0xFFFFFFFFu;
    fSoftc.memScanLogged = 0;

    /*
     * Which chunks to re-read.
     *
     * The stable filter is what makes the answer sharp, but it must never be
     * able to return "nothing" when there IS a reference: measured 2026-11-21
     * 13:18, the first real stall produced
     *   capture (...) scanned=0/0 cand=0 skipped=256
     * because only one pass had completed and every chunk's stable counter was
     * still 0. The instrument was blind at the exact moment it was built for.
     * So: use the stable subset when it is non-empty, otherwise scan every
     * chunk and say so (the report carries stable= values, so the reader can
     * tell a filtered capture from an unfiltered one).
     */
    UInt32 qualify = 0;
    for (UInt32 q = 0; q < fSoftc.memScanChunks; q++) {
        if (fSoftc.memScanStable[q] >= fSoftc.memScanStableMin)
            qualify++;
    }
    const bool scanAll = (qualify == 0);

    const UInt64 t0 = mwAbsMs();
    const UInt64 budget = (UInt64)fSoftc.memScanCaptureMs;
    const UInt32 fail0 = fSoftc.memScanFail;
    UInt32 scanned = 0, cand = 0, skipped = 0, gaveUp = 0;
    int partial = 0;

    UInt32 c = 0;
    while (c < fSoftc.memScanChunks) {
        if (!scanAll && fSoftc.memScanStable[c] < fSoftc.memScanStableMin) {
            skipped++;
            c++;
            continue;
        }
        UInt32 diffs = 0;
        const int rc = mwMemScanChunk(c, t0, budget, 3u, &diffs);
        if (rc < 0) {
            partial = 1;                   /* wall budget exhausted */
            break;
        }
        if (rc == 0) {
            /*
             * A command from another thread (join/assoc/restart) held the
             * channel, or the read kept failing. Retry the same chunk twice
             * with a gap; give up on the third so a dead chip cannot turn the
             * capture into the wedge.
             */
            if (++gaveUp >= 3) {
                partial = 2;
                break;
            }
            IOSleep(5);
            continue;
        }
        gaveUp = 0;
        scanned++;
        if (diffs != 0)
            cand++;
        c++;
    }
    fSoftc.memScanCand = cand;
    MWLOG("memscan: capture (%s) scanned=%u/%u cand=%u skipped=%u filtered=%d "
          "partial=%d fails=%u elapsed=%u ms budget=%u ms",
          (why != NULL) ? why : "?", (unsigned)scanned,
          (unsigned)(scanAll ? fSoftc.memScanChunks
                             : fSoftc.memScanChunks - skipped),
          (unsigned)cand, (unsigned)skipped, scanAll ? 0 : 1, partial,
          (unsigned)(fSoftc.memScanFail - fail0), (unsigned)(mwAbsMs() - t0),
          (unsigned)fSoftc.memScanCaptureMs);
    if (scanned == 0)
        MWLOG("memscan: capture (%s) read no chunk - not evidence of silence",
              (why != NULL) ? why : "?");
    mwTrace("memscan capture");
}

/*
 * PCIe link power state survey (2026-11-20): read-only, logged at bring-up and
 * at every capture.
 *
 * Why it exists: the 88W8897 is famous for dying after minutes-to-hours of
 * normal traffic, and every investigation that ever named a mechanism named
 * PCIe link power management - kernel bug 109681 pinned it on ASPM L1 / L1.1 /
 * L1.2, and linux-surface's fix list is per Surface model (Surface 3 "L1 and
 * all substates", SP3 "L1.1+L1.2", SP5 and Surface Book 2 "L1.2"). Our own
 * 2026-10-30 attempt only cleared the classic ASPM enable bits in Link
 * Control, which is NOT where L1 substates live: those are an extended
 * capability (ID 0x001E) with its own control word. Before anything is
 * disabled the state has to be observable - and observable AT THE WEDGE,
 * which is why mwFreezeCapture calls this too.
 *
 * Everything here is config-space reads. Nothing writes, nothing touches BAR2.
 */
/*
 * Config-space offsets used by the survey (no dependency on SDK spellings).
 * The names match the ones mwPciPmCap() already uses further down, and there is
 * exactly one definition of each.
 */
#define MW_PCI_STATUS_REG  0x06    /* Status: bit 4 = capability list present */
#define MW_PCI_CAP_PTR     0x34    /* Capabilities Pointer                   */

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

    /*
     * Read first, log afterwards: the decision to log depends on the whole set
     * (device + parent), and the point of the surviving lines is a time series
     * of CHANGES. From 2026-11-21 the survey also runs once per ITCM pass, so a
     * line per pass would be the same numbers 240 times a night; ioreg already
     * carries the current value, so only a transition needs a line.
     */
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
    /*
     * P7 Host Sleep is opt-in twice: hs=1 builds the command path and hs_suspend=1
     * lets the suspend callback use it. Keeping the second key separate means a
     * later hs=1 experiment cannot silently change the verified S4 path.
     */
    if (fSoftc.hsOn && fSoftc.hsSuspendOn && !fSoftc.resumeReinit)
        (void)mwHsEnable();
    /*
     * Quiet the device before the hibernation image is written.
     *
     * The interface stays up on purpose: 2026-10-31 showed that disabling the
     * adapter on a power-state cycle leaves en4 down for the rest of the boot,
     * and that path is indistinguishable from this one. What must stop is the
     * device's own bus activity - the firmware reads the RX ring out of host
     * memory continuously, and those reads crossing the image are exactly the
     * state a restore cannot reconstruct.
     */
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
    /*
     * Nothing but a flag.
     *
     * This callback runs during the S4 image restore, before the platform has
     * finished bringing the link back, and setPowerState() gives the system a
     * 5 s acknowledge window. Any register access here can either stall (the
     * device is not ready yet) or overrun that window, and the machine then
     * hangs on the progress bar - measured twice on 2026-11-22 (full download
     * in the callback at 22:32, and a 2 s SCRATCH_3 poll plus BAR restore at
     * 22:46); the same machine resumes normally with the driver removed.
     * Upstream's mwifiex_pcie_resume() likewise only re-enables host interrupts
     * and leaves re-initialisation to a work item, so the whole sequence runs on
     * the service thread instead (see the resumeReinit block in the tick).
     */
    fSoftc.resumeAtMs = (UInt32)mwAbsMs();
    fSoftc.resumeTries = 0;
    fSoftc.resumeReinit = 1;
    MWLOG("pm: resume queued for the service thread (grace 5 s)");
    return true;
}

/*
 * Raw physical dword access for the GPIO rail.
 *
 * The DSDT reaches these registers through an OperationRegion it builds on the
 * fly (SGOV: OperationRegion (PDW0, SystemMemory, SBRG + ..., 4)), so they are
 * plain MMIO. A kext cannot evaluate ACPI methods, so the same two windows are
 * mapped here. Both live in PCH MMIO space, where a wrong address reads
 * 0xFFFFFFFF instead of faulting, and mwGpioProbe() refuses to arm the write
 * path unless SBRG lands inside the window the DSDT itself declares for the
 * chipset (Device PRRE, PNP0C02 "PCHRESV": 0xFD000000 + 0xAC0000, plus
 * 0xFDAD0000 and 0xFDB00000).
 */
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

    /*
     * A rail pin is only writable if its pad is in GPIO mode and owned by
     * ACPI. Linux pinctrl-sunrisepoint is the reference:
     *
     *   PADCFG0 bits 13:10 PMODE      0 = GPIO
     *   PADCFG0 bit  8    GPIOTXDIS   1 = output disabled
     *   PADCFG0 bit  9    GPIORXDIS
     *   PAD_OWN 4 bits/pad            0 = host GPIO, non-zero = native
     *   HOSTSW_OWN 1 bit/pad          1 = host driver, 0 = ACPI
     *   PADCFGLOCK / PADCFGLOCKTX     per-pad lock bits
     *
     * Measured on this machine (2026-11-23 00:15 bring-up):
     *   pin 0x12 = 0x44000700  PMODE=1, TX disabled   -> native function
     *   pin 0x15 = 0x44000102  PMODE=0, TX disabled, RX=1 -> GPIO input
     * i.e. the ACPI PRWF pins are not outputs in the state macOS leaves them,
     * so writing SGOV bit0 cannot cut the rail. Windows can because its GPIO
     * driver reconfigures the pads. Keep the write path disarmed unless every
     * check below passes.
     */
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

/*
 * D3cold-equivalent recovery: the rail cycle the platform would perform if the
 * OS could enter D3cold. Mirrors PRWF exactly - _OFF clears 0x02000012, waits
 * 150 ms, clears 0x02000015, waits 100 ms; _ON sets the same two in the same
 * order. The device keeps no state across the cut, so the BAR and the command
 * register are restored and BAR2 is re-mapped before anything touches the
 * chip again; a stale mapping would read the old window and look like a
 * successful reset.
 *
 * Success is judged by the firmware cookie, not by a return code: after a real
 * power cycle SCRATCH_3 can no longer be 0xFEDCBA00.
 */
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

/*
 * One-shot boot-time D3cold experiment (tune rail_test=1).
 *
 * Runs before the firmware download, when the chip is still the boot ROM, so a
 * power cut cannot corrupt a live firmware or ring. It:
 *   1. re-reads SBRG/canary/PAD_OWN/PADCFGLOCK and refuses unless the two pads
 *      are unlocked, not native-owned, and stable;
 *   2. writes a sentinel to SCRATCH_12 (before hwWaitFirmwareReady rewrites it);
 *   3. quiesces the endpoint (host int mask 0, bus master/memory off);
 *   4. temporarily sets PADCFG0 PMODE=GPIO and clears GPIOTXDIS (and GPIORXDIS
 *      on pin 0x12), with read-back verification;
 *   5. pulses exactly like PRWF._OFF/_ON (0x12=0/150 ms, 0x15=0/100 ms,
 *      300 ms, 0x12=1/150 ms, 0x15=1/100 ms);
 *   6. restores the original PADCFG0 dwords, BAR, command, memory/bus master
 *      and the BAR2 mapping;
 *   7. reads the sentinel back: it must be gone (and not 0xffffffff) for a real
 *      power cut. An unchanged sentinel means these pins are not the rail.
 *
 * Any read-back mismatch before the pulse aborts without touching the rail; a
 * mismatch during/after it restores everything, logs "reboot required" and
 * returns false. Default is off; this is the only function that writes a pad.
 */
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


/*
 * PCIe Function Level Reset, the macOS replacement for the FLR step Linux'
 * pci_try_reset_function() performs.
 *
 * macOS exposes no IOKit FLR API; the PCIe Device Control register's Initiate
 * Function Level Reset bit (cap+0x08 bit 15) is the hardware operation.
 * FLR resets the PCI function (BAR/command/MSI state) but on this Surface it
 * does not necessarily reset the firmware CPU - upstream's D3cold quirk exists
 * because FLR alone cannot recover a hung firmware.  The state machine handles
 * both outcomes: after this function the caller goes through mwRecover(),
 * which re-maps the BAR (including the 0x0000000c SBR/FLR case) and branches
 * on SCRATCH_3.
 *
 * Returns true only if the FLR bit self-cleared and config space answers
 * again.  Memory/bus master are deliberately left off; mwTransportUp()
 * restores them.
 */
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

/*
 * Take the PCIe link out of ASPM L1 and its L1.1/L1.2 substates.
 *
 * mwifiex commit e5f4eb82 ("Read a PCI register after writing the TX ring write
 * pointer") states the mechanism for this part: "On the 88W8897 PCIe+USB card
 * the firmware randomly crashes after setting the TX ring write pointer ...
 * This fixes a bug where during RX/TX traffic and with ASPM L1 substates
 * enabled ... the firmware crashes and eventually a command timeout appears in
 * the logs." linux-surface reaches the same conclusion as per-machine quirks
 * (Surface Book 2 / Pro 5: disable L1.2; Surface 3 / Pro 3: disable L1 and all
 * substates).
 *
 * Our own survey has always shown the substates enabled - card 0x40A0440F and
 * root port 0x40A04C0F, both with the ASPM L1.0/L1.1/L1.2 bits set - and the
 * root port also has Link Control ASPM = L0s|L1 (0x0043). The downstream port
 * decides whether the link enters L1, so clearing the card's Link Control alone
 * (the 2026-10-30 attempt) could not have helped.
 *
 * One idempotent write per node: L1SS Control 1 bit 2 (ASPM L1.2) <- 0.
 * Link Control is deliberately left alone - see the note inside the loop.
 * The caller's follow-up survey re-reads the values, logs the transition and
 * republishes ioreg.
 *
 * Default is OFF (aspm_fix=0). Three variants were deployed on 2026-11-22 and
 * every one of them brought the RX engine down faster than the baseline:
 * full disable wedged downstream TLP delivery immediately, L1.2-only froze
 * rx.frames at 27,142, and L1.2-only with a link retrain froze it at 35,140
 * (rxWr=0x4) three minutes after boot. The control run with aspm_fix=0 reached
 * 67,677 frames under the same load. This firmware manages its own L1SS, so a
 * host-side write after the link is up fights it; keep the path only as a
 * documented experiment, never as the default.
 */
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

    /*
     * aspm_parent (2026-11-24, E4) is deliberately narrower than aspm_fix:
     * only the immediate upstream root port (nodes[1]), only the two ASPM
     * substate enables (L1.1 bit 1, L1.2 bit 2). The card's own L1SS control
     * and the PCI-PM L1.2 bit stay as the firmware left them. This is the
     * single-variable form of the linux-surface "disable L1.2 / L1.1" quirk;
     * aspm_fix's all-node variant was measured worse on 2026-11-22.
     */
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

        /*
         * L1.2 only in the historical aspm_fix path. Measured 2026-11-22
         * 20:10: clearing Link Control [1:0] and all substate bits together
         * wedged downstream TLP delivery on this platform - association
         * succeeded, the AP was never heard again, RX froze with tx and
         * HostCmd healthy, and the control run with the same binary and
         * aspm_fix=0 was fine. Disabling ASPM on a live root port is the part
         * that cannot be done after the link is up, so this stays with the
         * smallest change linux-surface actually ships for the closest
         * machines (Surface Book 2 / Pro 5: "disable L1.2").
         */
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
    /*
     * Retrain the link once both ends agree.
     *
     * Changing substate enables on a live link needs a renegotiation; without
     * it the two ports can end up in a mixed view of which substates exist and
     * the downstream direction stops delivering TLPs. Measured 2026-11-22:
     * 20:10 (LnkCtl cleared as well) association succeeded but the AP was never
     * heard again, and 20:32 (L1.2 only, no retrain) rx.frames froze at 27,142
     * about three minutes into the boot while the control run with aspm_fix=0
     * reached 67,677 under the same load. Linux retrains after touching these
     * registers (pcie_retrain_link), so do the same and bound the wait.
     */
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


/*
 * IE scanner with the same contract as P3's findIe() (Marvell8897.cpp:2078):
 * returns the element header and its length byte, NULL when absent.
 */
// WMM ACI wire order: BE, BK, VI, VO. Order queues by average backoff,
// then by AC. All STA traffic has one receiver (the associated AP).
static UInt8
mwAc(UInt8 tid)
{
    static const UInt8 ac[8] = {0,1,1,0,2,2,3,3};
    return ac[tid & 7];
}

static bool
mwWmmSetup(MwWmm &w, const UInt8 *ies, UInt32 len)
{
    static const UInt8 fallback[4] = { 10, 14, 5, 3 };
    bzero(&w, sizeof(w));
    for (unsigned ac = 0; ac < 4; ++ac) w.cost[ac] = fallback[ac];
    if (!ies) return false;
    for (UInt32 off = 0; off + 2 <= len; ) {
        const UInt8 *v = ies + off + 2;
        const UInt32 n = ies[off + 1];
        if (n > len - off - 2) break;
        if (ies[off] == 0xdd && n >= 7 && !v[0] && v[1] == 0x50 &&
            v[2] == 0xf2 && v[3] == 2 && v[5] == 1) {
            if (v[4] == 0) return true;
            if (v[4] == 1 && n >= 24) {
                MwWmm tmp = {};
                UInt32 seen = 0;
                for (unsigned i = 0; i < 4; ++i) {
                    const UInt8 *p = v + 8 + 4*i;
                    const UInt8 ac = (p[0] >> 5) & 3;
                    seen |= 1u << ac;
                    if (p[0] & 16) tmp.acm |= 1u << ac;
                    tmp.cost[ac] = (UInt16)((p[0] & 15) + (((1u << (p[1] & 15)) - 1) >> 1));
                }
                if (seen != 15) return false;
                w = tmp;
                return true;
            }
        }
        off += n + 2;
    }
    return false;
}

static UInt8
mwWmmTid(const MwWmm &w, UInt8 tid)
{
    if (tid >= 8) tid = 0;
    const UInt8 ac = mwAc(tid);
    // wmm.c:292-400. With no firmware restriction the AC is unchanged.
    // An ACM bit alone says nothing about the flow admission status.
    static const UInt8 rank[4] = {1,0,2,3};
    static const UInt8 map[4][2] = {{1,2},{0,3},{4,5},{6,7}};
    const UInt8 queue = rank[ac];
    UInt8 down = queue;
    if (w.disabled & (1u << queue)) {
        down = 0;
        for (UInt8 i = 0; i < queue; ++i)
            if (!((w.disabled | w.required) & (1u << i))) down = i;
    }
    return map[down][tid & 1];
}

// wmm.c:910-994. Parse the whole response before committing any policy.
static bool
mwStaWmmStatus(MwWmm &w, const UInt8 *p, UInt32 len)
{
    MwWmm next = w;
    bool seen = false;
    while (len >= 4) {
        const UInt16 type = mwStaLE16(p), n = mwStaLE16(p + 2);
        if (n > len - 4) return false;
        const UInt8 *v = p + 4;
        if (type == MwQueueStatus) {
            if (n < 6 || v[0] >= 4) return false;
            const UInt8 bit = (UInt8)(1u << v[0]);
            next.disabled = (next.disabled & ~bit) | (v[1] ? bit : 0);
            next.required = (next.required & ~bit) | (v[4] ? bit : 0);
            next.admitted = (next.admitted & ~bit) | (v[5] ? bit : 0);
            next.status |= bit;
            seen = true;
        } else if (type == 0xdd) {
            if (n != 24 || v[4] != 1) return false;
            UInt8 ie[26] = {0xdd,24};
            memcpy(ie + 2, v, n);
            MwWmm params = {};
            if (!mwWmmSetup(params, ie, sizeof(ie))) return false;
            memcpy(next.cost, params.cost, sizeof(next.cost));
            next.acm = params.acm;
            seen = true;
        }
        len -= 4 + n;
        p += 4 + n;
    }
    if (len || !seen) return false;
    w = next;
    return true;
}

// wmm.c:35-71, 211-290. The ACI on the wire puts BE before BK.
// Compare the Linux queue index on equal contention cost, then the TID.
static bool
mwHigher(const MwWmm &w, UInt8 a, UInt8 b)
{
    static const UInt8 queue[4] = {1,0,2,3};
    const UInt8 x = mwAc(a), y = mwAc(b);
    if (x == y) return a > b;
    return w.cost[x] == w.cost[y] ? queue[x] > queue[y] : w.cost[x] < w.cost[y];
}

static UInt8
mwWmmPick(const MwWmm &w, UInt32 mask)
{
    UInt8 best = 8;
    for (UInt8 t = 0; t < 8; ++t)
        if ((mask & (1u << t)) && (best == 8 || mwHigher(w, t, best))) best = t;
    return best;
}

// 11n.h:100-151. Admit at most one setup per service pass. An inferior
// request cannot stall scanning when all firmware streams are occupied.
static UInt8
mwBaPlan(const MwWmm &w, UInt32 want, UInt32 live, UInt8 limit, UInt8 &victim)
{
    victim = 8;
    // Rank by the admitted AC while retaining the original on-air TID.
    auto higher = [&w](UInt8 a, UInt8 b) {
        const UInt8 x = mwWmmTid(w,a), y = mwWmmTid(w,b);
        return mwAc(x) == mwAc(y) ? a > b : mwHigher(w,x,y);
    };
    UInt8 next = 8;
    for (UInt8 t=0; t<8; ++t)
        if ((want & ~live & (1u << t)) && (next==8 || higher(t,next))) next=t;
    if (next == 8) return 8;
    UInt8 used = 0, lowest = next;
    for (UInt8 t = 0; t < 8; ++t) {
        if (!(live & (1u << t))) continue;
        ++used;
        if (higher(lowest, t)) lowest = t;
    }
    if (used < limit) return next;
    if (lowest == next) return 8;
    victim = lowest;
    return next;
}

// wmm.c:121. Draw once per active TID, including after a teardown.
static UInt8
mwBaThreshold(UInt64 ns)
{
    ns += (ns >> 32) + (ns >> 16);
    return MW8897_BA_SETUP_PACKET_OFFSET + (UInt8)ns % MW8897_BA_SETUP_MAX_PACKET_THRESHOLD;
}

static UInt32
mwTxAppend(UInt8 *out, UInt32 used, UInt32 cap, const MwTxPacket &p)
{
    const UInt32 start = (used + 3u) & ~3u;
    if (p.len < 14 || p.len > sizeof(p.eth) || used > cap || start > cap ||
        p.len + 8u > cap - start || (p.eth[0] & 1) ||
        (p.eth[12] == 0x88 && p.eth[13] == 0x8e))
        return 0;
    if (start > used) memset(out + used, 0, start - used);
    UInt8 *q = out + start;
    memcpy(q, p.eth, 12);
    const UInt16 msdu = p.len - 6;
    q[12] = (UInt8)(msdu >> 8);
    q[13] = (UInt8)msdu;
    q[14] = q[15] = 0xaa;
    q[16] = 3;
    q[17] = q[18] = q[19] = 0;
    memcpy(q + 20, p.eth + 12, p.len - 12);
    return start + p.len + 8u;
}

static const UInt8 *
mwFindIe(const UInt8 *ies, UInt32 len, UInt8 id, UInt32 *outLen)
{
    UInt32 off = 0;

    if (ies == NULL) {
        if (outLen)
            *outLen = 0;
        return NULL;
    }
    while (off + 2 <= len) {
        const UInt8 tid = ies[off];
        const UInt8 l   = ies[off + 1];
        if (off + 2u + l > len)
            break;
        if (tid == id) {
            if (outLen)
                *outLen = l;
            return ies + off;
        }
        off += 2u + l;
    }
    if (outLen)
        *outLen = 0;
    return NULL;
}

/*
 * Per-NSS VHT MCS map intersection, the same rule as
 * mwifiex_fill_vht_cap_tlv() (11ac.c:110-155): a spatial stream is usable only
 * if both sides support it, and the result takes the smaller of the two 2-bit
 * caps (0 = MCS 0-7, 1 = 0-8, 2 = 0-9, 3 = not supported).
 */
static UInt16
mwVhtMcsIntersect(UInt16 own, UInt16 peer)
{
    UInt16 out = 0;
    for (int n = 0; n < 8; n++) {
        const UInt16 a = (UInt16)((own >> (2 * n)) & 3u);
        const UInt16 b = (UInt16)((peer >> (2 * n)) & 3u);
        UInt16 r;
        if (a == 3u || b == 3u)
            r = 3u;
        else
            r = (a < b) ? a : b;
        out |= (UInt16)(r << (2 * n));
    }
    return out;
}

/*
 * C2a: 802_11_ASSOCIATE.
 *
 * This is a transcription of the association request that the P3 kext already
 * got accepted by real hardware (kext/Marvell8897/Marvell8897.cpp:3667-3804):
 * same command id (0x0012), same action (1), same body order, same capability
 * mask, same TLV ids. The only change is where the inputs come from - net80211
 * has already parsed the selected AP into ic->ic_bss, so SSID, rates, channel,
 * beacon interval and capability are read from that node instead of from P3's
 * captured target descriptor.
 *
 * OPEN_SYSTEM is the 802.11 auth algorithm for both open and WPA2 APs.
 * A protected association must also send its selected RSN element.
 */
bool
Marvell8897::mwAssociate()
{
    struct ieee80211com *ic = &fSoftc.ic;
    struct ieee80211_node *ni = ic->ic_bss;

    if (ni == NULL) {
        MWLOG("assoc: no ic_bss yet");
        return false;
    }
    if (ni->ni_esslen == 0 || ni->ni_chan == NULL || ni->ni_chan == IEEE80211_CHAN_ANYC) {
        MWLOG("assoc: net80211 has not selected a BSS (esslen=%u chan=%p)",
              (unsigned)ni->ni_esslen, (void *)ni->ni_chan);
        return false;
    }
    if (IEEE80211_ADDR_EQ(ni->ni_bssid, etheranyaddr)) {
        MWLOG("assoc: selected node has no BSSID yet");
        return false;
    }

    /* WPA2-PSK: derive the PMK from the boot-arg PSK and this BSS's SSID. */
    if (fSoftc.assocAid || !mwWpaPrepare()) {
        mwTrace("assoc: security selection failed or old association live");
        return false;
    }

    const UInt8 chan = (UInt8)ieee80211_chan2ieee(ic, ni->ni_chan);
    if (chan == 0) {
        MWLOG("assoc: cannot map ni_chan to a channel number");
        return false;
    }

    UInt8 body[400];
    memset(body, 0, sizeof(body));
    UInt8 *p = body;

    /* ---- P3 associate() body, field for field ---- */
    memcpy(p, ni->ni_bssid, 6); p += 6;

    /* mwifiex CAPINFO_MASK: bits 15/14 are reserved and 12/11/9/8 describe the
     * AP's features, not the STA's (P3 comment at Marvell8897.cpp:3690). */
    const UInt16 capMask = (UInt16)~((1u << 15) | (1u << 14) | (1u << 12) |
                                     (1u << 11) | (1u << 9)  | (1u << 8));
    const UInt16 capSent = (UInt16)(ni->ni_capinfo & capMask);
    *(UInt16 *)p = capSent; p += 2;
    *(UInt16 *)p = 10; p += 2;                              /* listen interval */
    *(UInt16 *)p = ni->ni_intval ? ni->ni_intval : 100; p += 2;
    *p++ = 1;                                               /* dtim period */

    /* SSID TLV (id 0) - the configured target, compared byte for byte. */
    *(UInt16 *)p = 0;
    *(UInt16 *)(p + 2) = (UInt16)ni->ni_esslen;
    p += 4;
    memcpy(p, ni->ni_essid, ni->ni_esslen); p += ni->ni_esslen;

    *(UInt16 *)p = 3;                                       /* DS params */
    *(UInt16 *)(p + 2) = 1;
    p += 4;
    *p++ = chan;

    *(UInt16 *)p = 2;                                       /* CF params */
    *(UInt16 *)(p + 2) = 2;
    p += 4;
    *(UInt16 *)p = 0; p += 2;

    /* P3 copies the AP's supported-rates IE; net80211 already parsed it into
     * ni_rates, which is the same data without re-walking frames. */
    UInt32 rn = ni->ni_rates.rs_nrates;
    if (rn > IEEE80211_RATE_MAXSIZE)
        rn = IEEE80211_RATE_MAXSIZE;
    if (rn == 0) {
        MWLOG("assoc: selected node has no rates");
        return false;
    }
    *(UInt16 *)p = 1;                                       /* supported rates */
    *(UInt16 *)(p + 2) = (UInt16)rn;
    p += 4;
    memcpy(p, ni->ni_rates.rs_rates, rn); p += rn;

    *(UInt16 *)p = 0x011F;                                  /* TLV_TYPE_AUTH_TYPE */
    *(UInt16 *)(p + 2) = 2;
    p += 4;
    *(UInt16 *)p = 0;                                       /* OPEN_SYSTEM */
    p += 2;

    // join.c: send the selected RSN body, not the AP suite list.
    {
        UInt8 rsn[40];
        UInt32 rsnLen = mwWpaRsnIe(rsn, sizeof(rsn));
        if (mwWpaActive() && (!rsnLen || (UInt32)(p - body) + 4 + rsnLen > sizeof(body)))
            return false;
        if (rsnLen) {
            *(UInt16 *)p = 0x0030;                         /* WLAN_EID_RSN */
            *(UInt16 *)(p + 2) = (UInt16)rsnLen;
            p += 4;
            memcpy(p, rsn, rsnLen);
            p += rsnLen;
            MWLOG("assoc: WPA2 RSN IE %u bytes, enterprise=%d", rsnLen, mwEnterpriseActive());
        }
    }

    MWLOG("assoc: C2a request \"%.*s\" %02x:%02x:%02x:%02x:%02x:%02x chan=%u "
          "cap=0x%04x bcn=%u rates=%u rsn=%s",
          (int)ni->ni_esslen, (const char *)ni->ni_essid,
          ni->ni_bssid[0], ni->ni_bssid[1], ni->ni_bssid[2],
          ni->ni_bssid[3], ni->ni_bssid[4], ni->ni_bssid[5],
          chan, capSent, (unsigned)ni->ni_intval, (unsigned)rn,
          mwWpaActive() ? "present" : "absent");

    /*
     * Append the AP's HT / VHT / extended-rates elements, exactly the set P3
     * appends (Marvell8897.cpp:3751-3763) and for the same reason: 5 GHz APs
     * reject an association request that omits them.
     *
     * The cached IEs are also kept for the channel TLV below, which needs the
     * AP's HT Operation to tell the firmware whether this BSS is 40 MHz and on
     * which side the extension channel sits.
     */
    const UInt8 *ies = NULL;
    UInt32 iesLen = 0;
    for (UInt32 i = 0; i < fSoftc.ieCount && i < MW8897_IE_CACHE_SLOTS; i++) {
        if (IEEE80211_ADDR_EQ(fSoftc.ieBssid[i], ni->ni_bssid)) {
            ies = fSoftc.ieBuf[i];
            iesLen = fSoftc.ieLen[i];
            break;
        }
    }
    /*
     * HT Operation body is {primary channel, HT parameter, MCS set[16],
     * extended HT capabilities[2], ...}; bit 2 of the HT parameter is the STA
     * channel width and bits 0-1 are the secondary channel offset
     * (0 = none, 1 = above, 3 = below).
     */
    UInt8 secOffset = 0;
    bool  apHt40    = false;
    if (ies != NULL) {
        UInt32 opLen = 0;
        const UInt8 *op = mwFindIe(ies, iesLen, 0x3D, &opLen);
        if (op != NULL && opLen >= 22) {
            const UInt8 htParam = op[3];
            if (htParam & 0x04) {
                secOffset = (UInt8)(htParam & 0x03);
                apHt40    = (secOffset != 0);
            }
        }
    }
    {
        /*
         * 0xBF (VHT Capabilities) is deliberately NOT in this list: those bits
         * describe the transmitter, so echoing the AP's own VHT capabilities
         * negotiated nothing. Ours is built below from ic_vhtcaps.
         * 0x32 (extended rates) and 0x2D (HT Capabilities, corrected below) are
         * echoed - P3 proved that shape on this firmware.
         *
         * 0x3D (HT Operation) was in this list until 2026-11-02 and must not be:
         * an HT Operation element describes the *BSS* and belongs in beacons and
         * (re)association responses, not in a station's association request.
         * mwifiex only ever sends it for ad-hoc (11n.c:367-391); the 40 MHz
         * intent travels in the channel TLV's secondary-channel nibble instead.
         */
        static const UInt8 extraIds[] = { 0x32, 0x2D };
        UInt32 appended = 0;
        for (UInt32 k = 0; ies != NULL && k < sizeof(extraIds); k++) {
            UInt32 l2 = 0;
            const UInt8 *ie2 = mwFindIe(ies, iesLen, extraIds[k], &l2);
            if (ie2 != NULL && (UInt32)(p - body) + 4 + l2 < sizeof(body)) {
                *(UInt16 *)p = extraIds[k];
                *(UInt16 *)(p + 2) = (UInt16)l2;
                p += 4;
                memcpy(p, ie2 + 2, l2);
                /*
                 * HT Capabilities describe the transmitter, not the AP.
                 *
                 * mwifiex copies the AP's element and then overwrites
                 * cap_info, the A-MPDU parameters and the whole MCS set with
                 * the STA's own (11n.c:319-329 -> mwifiex_fill_cap_info, which
                 * reads the band capabilities cfg80211 negotiated for this
                 * device). Echoing the AP's cap_info - what this HAL did until
                 * 2026-11-01 - advertises the AP's SM Power Save mode, channel
                 * width and TX STBC as if they were ours. A peer in "static SM
                 * power save" is addressed with a single spatial stream, i.e.
                 * half the link rate on this 2x2 part.
                 *
                 * Fixed bits for the 88W8897 radio: LDPC, 20/40 MHz, SM PS
                 * disabled (mode 3), short GI both widths, TX STBC, and the
                 * 3839-byte A-MSDU limit. The 40 MHz bits are cleared when the
                 * AP's HT Operation says 20 MHz, which is mwifiex's rule when
                 * the channel cannot do HT40 (11n.c:341-361).
                 * mw8897.ht_self=0 restores the verbatim echo.
                 */
                if (fSoftc.htSelfIe && extraIds[k] == 0x2D && l2 >= 26) {
                    UInt16 htCap = 0x0001 |   /* LDPC coding             */
                                   0x0002 |   /* supported width 20/40   */
                                   0x000C |   /* SM power save disabled  */
                                   0x0020 |   /* short GI, 20 MHz        */
                                   0x0040 |   /* short GI, 40 MHz        */
                                   0x0080 |   /* TX STBC                 */
                                   0x0100;    /* RX STBC, 3839 B A-MSDU */
                    if (!apHt40)
                        htCap &= (UInt16)~(0x0002 | 0x0040);
                    p[0] = (UInt8)(htCap & 0xFF);
                    p[1] = (UInt8)(htCap >> 8);
                }
                p += l2;
                appended++;
            }
        }
        /*
         * Our own VHT Capabilities IE (191), 12-byte body, little endian:
         * cap(4), rx_mcs_map(2), rx_highest(2), tx_mcs_map(2), tx_highest(2)
         * - same order as net80211's ieee80211_add_vhtcaps().
         *
         * Only for a 5 GHz VHT BSS. mwifiex keeps disable_11ac = true until the
         * BSS carries a VHT Capabilities element (scan.c:1421) and only appends
         * the VHT TLVs when that is cleared and config_bands includes BAND_AAC
         * (join.c:537-540); net80211 likewise gates VHT on 5 GHz and the node's
         * VHT Cap. This block used to key on F_VHTON alone, so a 2.4 GHz or
         * 11n-only AP received a VHT Capabilities element it never offered.
         */
        UInt32 apVhtLen = 0;
        const UInt8 *apVhtCap = (ies != NULL && chan > 14)
                              ? mwFindIe(ies, iesLen, 0xBF, &apVhtLen) : NULL;
        if ((fSoftc.ic.ic_flags & IEEE80211_F_VHTON) &&
            apVhtCap != NULL && apVhtLen >= 12) {
            if ((UInt32)(p - body) + 4 + 12 < sizeof(body)) {
                /*
                 * Body layout: cap(4), rx_mcs_map(2), rx_highest(2),
                 * tx_mcs_map(2), tx_highest(2); the AP's MCS maps sit at
                 * offsets 4 and 8. Intersect them with ours per NSS
                 * (mwifiex 11ac.c:110-155) instead of advertising the raw
                 * firmware 0xfffa.
                 */
                const UInt16 apRx = *(const UInt16 *)(apVhtCap + 6);
                const UInt16 apTx = *(const UInt16 *)(apVhtCap + 10);
                const UInt16 rxMap = mwVhtMcsIntersect(
                    fSoftc.ic.ic_vht_rx_mcs_map, apRx);
                const UInt16 txMap = mwVhtMcsIntersect(
                    fSoftc.ic.ic_vht_tx_mcs_map, apTx);
                *(UInt16 *)p = 0x00BF;
                *(UInt16 *)(p + 2) = 12;
                p += 4;
                const UInt32 caps = fSoftc.ic.ic_vhtcaps;
                *(UInt16 *)p = (UInt16)(caps & 0xFFFF);
                *(UInt16 *)(p + 2) = (UInt16)(caps >> 16);
                p += 4;
                *(UInt16 *)p = rxMap; p += 2;
                *(UInt16 *)p = fSoftc.ic.ic_vht_rx_highest; p += 2;
                *(UInt16 *)p = txMap; p += 2;
                *(UInt16 *)p = fSoftc.ic.ic_vht_tx_highest; p += 2;
                appended++;
            }
            /* VHT Operation describes the AP's BSS and does belong in a VHT
             * association request, so it is echoed verbatim - but only when we
             * advertise VHT at all (mw8897.vht=1). */
            {
                UInt32 l4 = 0;
                const UInt8 *op = mwFindIe(ies, iesLen, 0xC0, &l4);
                if (op != NULL && (UInt32)(p - body) + 4 + l4 < sizeof(body)) {
                    *(UInt16 *)p = 0x00C0;
                    *(UInt16 *)(p + 2) = (UInt16)l4;
                    p += 4;
                    memcpy(p, op + 2, l4);
                    /*
                     * Channel width is a negotiation, not an echo (2026-11-08,
                     * mwifiex 11ac.c:200-230): upstream writes
                     *     min(our supported width, bss_desc->bcn_vht_oper->chan_width)
                     * because echoing an AP that advertises 160 MHz would claim a
                     * width this chip (2x2, 80 MHz max) cannot use. Width codes:
                     * 0 = use the HT width, 1 = 80, 2 = 160, 3 = 80+80.
                     */
                    if (l4 >= 1) {
                        const UInt8 apw = p[0];
                        const UInt8 ours = 1;              /* 80 MHz at most */
                        p[0] = (apw == 0) ? 0
                             : (UInt8)((apw < ours) ? apw : ours);
                        if (p[0] != apw)
                            MWLOG("assoc: vht operation width %u -> %u (our cap)",
                                  (unsigned)apw, (unsigned)p[0]);
                        /*
                         * Clamping a 160 MHz AP to 80 MHz must also move
                         * center_freq_seg0 to the 80 MHz half containing our
                         * primary channel (net80211 does this in
                         * ieee80211_vht_negotiate(), ieee80211_proto.c:880-893;
                         * mwifiex copies the AP's seg0 even after clamping).
                         * For 80+80 (width 3) seg0 already is the primary
                         * 80 MHz centre; only the secondary seg1 is cleared.
                         */
                        if (apw == 2 && l4 >= 3) {
                            const UInt8 c0 = p[1];
                            const UInt8 n0 = (chan < c0) ? (UInt8)(c0 - 8)
                                                         : (UInt8)(c0 + 8);
                            p[1] = n0;
                            p[2] = 0;
                            MWLOG("assoc: vht 160 centre %u -> %u for primary chan %u",
                                  (unsigned)c0, (unsigned)n0, (unsigned)chan);
                        } else if (apw == 3 && l4 >= 3) {
                            p[2] = 0;
                        }
                    }
                    p += l4;
                    appended++;
                }
            }
        }
        /*
         * WMM Information IE (mwifiex wmm.c:47-50, appended by
         * mwifiex_wmm_process_association_req, wmm.c:1004-1048).
         *
         * 802.11n requires WMM: an HT association without QoS gets no A-MPDU
         * and, on most APs, no HT at all. This HAL has never sent the element,
         * which is visible in the field: the link that carried 25 Mbit/s while
         * the USB adapter on the same AP carried 168 Mbit/s (2026-11-02).
         * The bytes are mwifiex's, verbatim: OUI 00:50:F2, OUI type 2,
         * subtype 0 (Information), version 1, QoS info 0 (no U-APSD).
         * Match the WMM OUI/type, not an unrelated vendor IE.
         */
        fSoftc.txHt = false;
        if (fSoftc.wmmIe && mwWmmSetup(fSoftc.txWmm, ies, iesLen)) {
            if ((UInt32)(p - body) + 4 + 7 < sizeof(body)) {
                UInt32 htLen = 0;
                fSoftc.txHt = mwFindIe(ies, iesLen, 0x2d, &htLen) && htLen >= 26;
                static const UInt8 wmmInfo[7] = { 0x00, 0x50, 0xF2, 0x02,
                                                  0x00, 0x01, 0x00 };
                *(UInt16 *)p = 0x00DD;
                *(UInt16 *)(p + 2) = 7;
                p += 4;
                memcpy(p, wmmInfo, 7);
                p += 7;
                appended++;
            }
        }
        MWLOG("assoc: extra IEs appended=%u (cache %s, vht=%d, ht40=%d sec=%u "
              "ht_self=%d wmm=%d)", appended, ies != NULL ? "hit" : "miss",
              ((fSoftc.ic.ic_flags & IEEE80211_F_VHTON) &&
               apVhtCap != NULL && apVhtLen >= 12) ? 1 : 0,
              apHt40 ? 1 : 0, (unsigned)secOffset, fSoftc.htSelfIe ? 1 : 0,
              fSoftc.wmmIe ? 1 : 0);
        /*
         * Which elements the scan actually cached for this BSSID. The
         * association path can only echo what is here, so when a rate stays
         * low this single line separates "the AP never sent an HT/WMM element"
         * from "we did not pass it on".
         */
        {
            char ids[64];
            UInt32 n = 0, off = 0, guard = 0;
            static const char hx[] = "0123456789abcdef";
            while (ies != NULL && off + 2 <= iesLen && guard < 12) {
                const UInt8 id = ies[off], l = ies[off + 1];
                if (off + 2u + l > iesLen || n + 4 >= sizeof(ids))
                    break;
                ids[n++] = hx[(id >> 4) & 0xF];
                ids[n++] = hx[id & 0xF];
                ids[n++] = ' ';
                off += 2u + l;
                guard++;
            }
            ids[n] = '\0';
            MWLOG("assoc: ap ie ids=[%s]", n ? ids : "none");
        }
    }

    /*
     * Channel TLV, P3 layout (Marvell8897.cpp:3766-3775), with mwifiex's
     * secondary-channel hint in the upper nibble of radio_type
     * (SET_SECONDARYCHAN, fw.h:308; 11n.c:404-410 sets it only when the STA
     * supports 20/40 and the AP's HT Operation carries it). Without the nibble
     * the firmware associates on the primary channel only, which pins an 11n
     * link to 20 MHz - half the rate the same AP offers at 40 MHz.
     */
    *(UInt16 *)p = MW8897_TLV_TYPE_CHANLIST;
    *(UInt16 *)(p + 2) = 7;
    p += 4;
    p[0] = (UInt8)(((chan > 14) ? 1 : 0) |      /* 0 = 2.4G, 1 = 5G */
                   (fSoftc.htSelfIe ? (UInt32)(secOffset << 4) : 0u));
    p[1] = chan;
    p[2] = 0;
    *(UInt16 *)(p + 3) = 0;
    *(UInt16 *)(p + 5) = 0;
    p += 7;

    const UInt32 bodyLen = (UInt32)(p - body);
    MwCmdReply resp;
    UInt16 size = 0, result = 0;

    /*
     * No PS hint here any more (2026-11-06).
     *
     * It was advisory, it was already sent at bring-up and again after every
     * successful association, and on 2026-11-06 11:59 this one timed out at its
     * 300 ms budget *immediately before* the association request - which then
     * timed out too, and a third timeout latched radioDegraded for the rest of
     * the boot (`join-thread: refused (up=1 scanDone=1 degraded=1)`), i.e. "no
     * AP connects at all". An advisory command must not be able to spend the
     * retry budget of the command that actually matters.
     */

    mwStaSession(ni->ni_bssid);
    if (!hwSendCommand(0x0012, 1, (UInt16)bodyLen, body, 10000,
                       resp, &size, &result)) {
        MWLOG("assoc: no response (body=%u)", bodyLen);
        return false;
    }

    MWLOG("assoc: resp size=%u result=0x%04x", size, result);
    if (result || size < 4 || resp.data() == NULL)
        return false;

    const UInt16 cap    = *(const UInt16 *)resp.data();
    const UInt16 status = *(const UInt16 *)(resp.data() + 2);
    const UInt16 aid    = (size >= 6) ? *(const UInt16 *)(resp.data() + 4) : 0;
    fSoftc.assocStatus = (UInt8)(status & 0xFF);
    /*
     * Only a successful response carries a meaningful AID. Storing the field
     * regardless left assocAid != 0 after a rejected association (measured
     * 2026-10-31: status=18 with aid=0xc000), which made the scan path think we
     * were still associated - so the next switch neither deauthenticated nor
     * cleared keys, and the AP kept answering "rejected temporarily".
     */
    fSoftc.assocAid    = (status == 0) ? aid : 0;
    if (fSoftc.assocAid) {
        IOLockLock(fSoftc.chPtrLock);
        MwLink &link = fSoftc.link;
        link.beacon = ni->ni_intval;
        link.capability = ni->ni_capinfo;
        link.txPower = fSoftc.sta.power;
        link.powerValid = (fSoftc.sta.initMask & 2) != 0;
        // Keep the associated AP country separate from the firmware region.
        for (UInt32 i = 0; ies && i + 2 <= iesLen; ) {
            const UInt32 n = ies[i+1];
            if (n > iesLen - i - 2) break;
            if (ies[i] == 7 && n >= 3 && ies[i+2] >= 'A' && ies[i+2] <= 'Z' &&
                ies[i+3] >= 'A' && ies[i+3] <= 'Z') {
                memcpy(link.country, ies + i + 2, 2);
                break;
            }
            i += 2 + n;
        }
        fSoftc.sta.closing = 0;
        IOLockUnlock(fSoftc.chPtrLock);
    }
    /*
     * Start the stalled-handshake clock here, at the exact moment the
     * association exists - not in hwAssocTask() after this function returns.
     *
     * Measured 2026-11-06 19:16:55.142: the association succeeded (aid=0xc008),
     * and the very same millisecond the service loop printed "wpa: port still
     * closed 6000 ms after association - the handshake is stuck; deauth". It
     * then deauthenticated us at 19:16:56.345, 1.2 s after the association and
     * 0.005 s AFTER the AP's msg1 arrived - so the handshake was killed before
     * it could run. The counters showed assoc.aid=0 and msg3=0 while msg2ok
     * kept climbing.
     *
     * The cause is ordering, not timing: assocDoneMs is written by hwAssocTask()
     * only after mwAssociate() returns, and the watchdog guards on
     * `assocDoneMs != 0`. The first association of a boot is therefore safe
     * (assocDoneMs is still 0), but every LATER association - switch, rejoin,
     * link-loss recovery - inherits the timestamp of the previous one, which is
     * minutes old, so the watchdog fires on its first tick. It only ever
     * recovered because it rewrites assocDoneMs after deauthenticating, giving
     * the next attempt a fresh 6 s window; that is why the failure looked like
     * "connects, but only on the second try and it takes 20 s".
     */
    if (fSoftc.assocAid != 0) {
        fSoftc.assocDoneMs = mwAbsMs();
        fSoftc.wpaStall = 0;
        /*
         * Both RX watchdogs measure from the moment the data path came up. The
         * MAC_CONTROL budget is per association, and the data-path loss watchdog
         * must not fire on an association that has not had a chance to receive
         * anything yet (its window is absolute, so a stale start would make it
         * fire on the first tick).
         */
        fSoftc.escThisAssoc = 0;
        // One new association may retry. Two safety trips lock out TX BA
        // for the rest of this boot, even across repeated link resets.
        fSoftc.txBaDead = fSoftc.txBaKills >= 2;
        fSoftc.rxProgressAbsMs = mwAbsMs();
        fSoftc.txAtRxProgress = fSoftc.txSent;
        fSoftc.rxFramesAtProgress = fSoftc.rxFrames;
        fSoftc.rxFramesAtAssoc = fSoftc.rxFrames;
        fSoftc.dataLostProbeMs = 0;    /* a new association opens a fresh window */
        fSoftc.slowSampleMs = 0;       /* and a fresh 60 s traffic snapshot */
        fSoftc.rxStallTicks = 0;
        fSoftc.rxStallStreak = 0;
        fSoftc.rxTxAtStall = fSoftc.txSent;
    } else {
        fSoftc.assocDoneMs = 0;    /* no association, no handshake deadline */
    }
    MWLOG("assoc: cap=0x%04x status=%u aid=0x%04x", cap, status, aid);

    /*
     * What the AP answered with. The response is {cap, status, aid} followed by
     * the association response frame's own information elements - raw 802.11
     * IEs ({u8 id, u8 len, body}), NOT the {u16 type, u16 len} TLV encoding the
     * request body uses. The first attempt at this parsed u16 TLVs and found
     * nothing ("[none] (6 of 140 bytes)"), which is what a raw IE walk looks
     * like when it is read the wrong way round.
     *
     * This is the only direct evidence available on the target for "did the AP
     * grant HT, and at what channel width": measured size is 140 bytes, i.e.
     * 134 bytes nobody had ever looked at.
     */
    if (resp.data() != NULL && size > 6) {
        const UInt8 *ies = resp.data() + 6;
        const UInt32 iesLen = (UInt32)size - 6;
        char ids[80];
        UInt32 n = 0, off = 0, guard = 0;
        static const char hx[] = "0123456789abcdef";
        while (off + 2 <= iesLen && guard < 12) {
            const UInt8 id = ies[off], l = ies[off + 1];
            if (off + 2u + l > iesLen || n + 4 >= sizeof(ids))
                break;
            ids[n++] = hx[(id >> 4) & 0xF];
            ids[n++] = hx[id & 0xF];
            ids[n++] = ' ';
            off += 2u + l;
            guard++;
        }
        ids[n] = '\0';
        MWLOG("assoc: resp raw ie ids=[%s] (%u of %u bytes)", n ? ids : "none",
              off, (unsigned)size);

        UInt32 hl = 0;
        const UInt8 *hop = mwFindIe(ies, iesLen, 0x3D, &hl);
        if (hop != NULL && hl >= 2) {
            /* HT Operation body: [0] primary channel, [1] HT parameter where
             * bits 0-1 are the secondary-channel offset (0 none, 1 above,
             * 3 below) and bit 2 is STA channel width (0 = 20 MHz). */
            MWLOG("assoc: resp ht-op primary=%u htparam=0x%02x width=%s sec=%u",
                  hop[2], hop[3],
                  (hop[3] & 0x04) ? "20/40" : "20MHz", (unsigned)(hop[3] & 0x03));
        } else {
            MWLOG("assoc: resp carries no HT Operation (hl=%u)", (unsigned)hl);
        }

        /*
         * Protocol promotion, ported from ieee80211_input.c:2868-2876.
         *
         * This is why the UI said "802.11a" on a 40 MHz HT link. Upstream hands
         * the association response frame to net80211, whose parse path runs
         *     ieee80211_setup_htcaps/htop -> ieee80211_ht_negotiate
         *     -> if (ni_flags & NODE_HT) ieee80211_setmode(ic, MODE_11N)
         * and only then does ic_curmode stop being whatever
         * ieee80211_chan2mode() said during end_scan. That function is
         * legacy-only on purpose (ieee80211.c:1323-1361: 5 GHz -> 11A,
         * 2.4 GHz OFDM -> 11G), so without this block ic_curmode stays 11A for
         * the whole association and getPHY_MODE() reports active_phy_mode 11A
         * (AirportSTAIOCTL.cpp:832-858) even though maxRate is an HT MCS.
         *
         * This HAL associates through HostCmd 0x0012 and never feeds the
         * response to net80211, so the block above never ran for us. Doing the
         * same steps here restores both the reported protocol and the state
         * net80211 derives from it (ni_chw, ni_htrates, ERP).
         */
        {
            struct ieee80211_node *ni = ic->ic_bss;
            /*
             * Pointer conventions, checked against the implementations before
             * this was written (2026-11-08):
             *
             *   setup_htcaps(ni, data, len)  - `data` is the IE BODY, the cap
             *       word is data[0..1] and it insists on len == 26
             *       (ieee80211_node.c:2382-2390); upstream calls it with
             *       `htcaps + 2`.
             *   setup_htop(ni, data, len, isprobe) - likewise the BODY.
             *   setup_vhtcaps(ic, ni, ie)    - `ie` is the IE HEADER, it reads
             *       ie+2..ie+12 (ieee80211_node.c:2499-2515).
             *   setup_vhtopmode(ni, ie)      - IE HEADER; the struct starts
             *       with {ie, len} (ieee80211.h:1321-1328).
             *
             * The HT half of this block shipped on 2026-11-08 00:37 passing the
             * IE HEADER to setup_htcaps/setup_htop, i.e. two bytes off: the node
             * got a capability word built from {EID, len} and consequently wrong
             * HT rates and A-MPDU parameters. Fixed here.
             */
            UInt32 hcl = 0, vcl = 0, vol = 0;
            const UInt8 *htc  = mwFindIe(ies, iesLen, 0x2D, &hcl);   /* HT Cap   */
            const UInt8 *vhtc = mwFindIe(ies, iesLen, 0xBF, &vcl);   /* VHT Cap  */
            const UInt8 *vhto = mwFindIe(ies, iesLen, 0xC0, &vol);   /* VHT Op   */
            /*
             * Only 0xBF and 0xC0 are VHT elements net80211 consumes. The old
             * code also looked up 0xC1 as "oper mode" and fed it to
             * setup_vhtopmode(); 0xC1 is actually Extended BSS Load
             * (ieee80211.h:605-609: 192=0xC0 VHT Operation, 193=0xC1 Extended
             * BSS Load, 199=0xC7 Operating Mode Notification). When an AP sent
             * 0xC1, that call overwrote ni_vht_chanwidth/chan1/chan2 with the
             * Extended BSS Load body and broke vht_negotiate's width and
             * centre-frequency choice. net80211 does not parse OMN either.
             */
            if (ni != NULL && htc != NULL && hcl >= 2)
                ieee80211_setup_htcaps(ni, htc + 2, (uint8_t)hcl);
            if (ni != NULL && hop != NULL && hl >= 2)
                (void)ieee80211_setup_htop(ni, hop + 2, (uint8_t)hl, 0);
            if (ni != NULL && vhtc != NULL && vcl >= 12)
                ieee80211_setup_vhtcaps(ic, ni, vhtc);
            if (ni != NULL && vhto != NULL && vol >= 5)
                ieee80211_setup_vhtopmode(ni, vhto);
            if (ni != NULL) {
                ieee80211_ht_negotiate(ic, ni);
                ieee80211_vht_negotiate(ic, ni);
                /* Same order as ieee80211_input.c:2868-2876. */
                if (ni->ni_flags & IEEE80211_NODE_HE)
                    (void)ieee80211_setmode(ic, IEEE80211_MODE_11AX);
                else if (ni->ni_flags & IEEE80211_NODE_VHT)
                    (void)ieee80211_setmode(ic, IEEE80211_MODE_11AC);
                else if (ni->ni_flags & IEEE80211_NODE_HT)
                    (void)ieee80211_setmode(ic, IEEE80211_MODE_11N);
                else
                    (void)ieee80211_setmode(ic, ieee80211_chan2mode(ic, ni->ni_chan));
                ieee80211_reset_erp(ic);
                MWLOG("assoc: mode=%d chw=%d htcaps=0x%04x vhtcaps=0x%08x "
                      "(HT=%d VHT=%d, protocol now from the negotiated node)",
                      (int)ic->ic_curmode, (int)ni->ni_chw,
                      (unsigned)(ni->ni_htcaps & 0xffff),
                      (unsigned)ni->ni_vhtcaps,
                      (ni->ni_flags & IEEE80211_NODE_HT) ? 1 : 0,
                      (ni->ni_flags & IEEE80211_NODE_VHT) ? 1 : 0);
            }
            fSoftc.assocMode = (UInt32)ic->ic_curmode;
            fSoftc.assocChw = (UInt32)(ni != NULL ? ni->ni_chw : 0);
        }
    }

    /*
     * Do NOT re-send MAC_CONTROL here.
     *
     * Tried on 2026-10-30 22:54 (8f478ef2): re-arming the data path inside the
     * association path made even the boot case lose connectivity (associated,
     * lease kept, AP answered nothing; trace showed "mac-control rearmed"
     * before "assoc-done"). The firmware does not want it at this point, so the
     * switch-back TX problem must be solved elsewhere.
     */

    /*
     * No post-association PS command here.
     *
     * Tried on 2026-10-30 23:16 (c7b264a8): DIS_AUTO_PS re-sent right after a
     * successful association, to test whether the firmware turns PS back on at
     * association and that is why the uplink dies minutes later. Both boots on
     * that build were silent end to end - zero inbound frames, gateway ARP
     * unanswered, DHCP DISCOVER repeated with no OFFER - while the same AP had
     * carried the previous build (76b02896) minutes earlier. Reverted so the
     * next boot isolates the GTK-removal fix; if 76b02896's link survives, the
     * PS command at this point is the regression, and if it dies the same way,
     * the AP or the firmware link supervision is the cause.
     */

    /*
     * Disable PS once associated, the way both references do it.
     *
     * mwifiex brings a connected station up in CAM (mwifiex_drv_set_power with
     * ps off -> PS_MODE_ENH / DIS_AUTO_PS), and the Windows driver's PSM keeps
     * the device in AWAKE while associated (docs/WINDOWS-DRIVER-RE.md §3.1).
     * The 88W8897 firmware re-arms its own power save at association: measured
     * 2026-10-31, a boot that carried traffic fine went RX-dead a few minutes
     * later while TX kept working, which is what the chip entering PS looks
     * like from the host.
     *
     * An earlier attempt at this placement (c7b264a8) coincided with two silent
     * boots, but those boots were already broken by the RX read-pointer bug
     * (rx.fed grew at ~1200 frames/s with nothing on the air), so PS was never
     * the cause. With the pointer fixed this is the Linux/Windows behaviour.
     */
    if (result == 0 && status == 0 && fSoftc.pendingMacCtrl) {
        /*
         * The firmware dropped the link and, with it, its data path; a plain
         * re-association leaves RX dead (measured 2026-10-31: DHCP DISCOVER out,
         * rx.wr frozen, ring re-arms ineffective). Re-enable it now that the new
         * association exists.
         */
        fSoftc.pendingMacCtrl = 0;
        if (hwEnableDataPath())
            mwTrace("mac-ctrl after link loss");
        else
            MWLOG("assoc: MAC_CONTROL after link loss failed");
    }

    if (result == 0 && status == 0 && fSoftc.rePsMode) {
        /*
         * P7: a new association starts from CAM again. If a feature is armed,
         * the tick below enables exactly that one after this DIS pair; the
         * counters are reset so Auto DS gets one fresh attempt per link.
         */
        if (fSoftc.autoDsOn || fSoftc.psModeOn) {
            fSoftc.autoDsEnables = 0;
            fSoftc.autoDsFails = 0;
            fSoftc.psModeApplied = 0;
        }
        if (mwReDisablePs())
            mwTrace("ps-off post-assoc");
        else
            MWLOG("assoc: PS disable after association failed");
    }

    return (result == 0 && status == 0);
}

/*
 * Single-flight gate for chip access. See the note on chipGate in the header:
 * the 2026-10-29 09:59 boot panic came from a join thread entering hwScan()
 * while the boot radio thread was still programming the rings.
 *
 * Token, not flag: the 30 s watchdog may free the gate under a holder that is
 * gone, and that holder must not then release somebody else's hold.
 */
enum {
    MW_GATE_BOOT    = 1,
    MW_GATE_JOIN    = 2,
    MW_GATE_ASSOC   = 3,
    MW_GATE_REFRESH = 4,
    MW_GATE_RESTART = 5,
    MW_GATE_PROBE   = 6,
    MW_GATE_TXBA,
    MW_GATE_KEYS,
    MW_GATE_LINK,
};

/*
 * Monotonic milliseconds, independent of the service loop.
 *
 * The old watchdog counted in fSoftc.msNow, which only advances inside
 * hwServiceLoop() - so a gate held by a wedged thread could never age, and the
 * 30 s timeout was unreachable in exactly the case it existed for.
 */
static inline UInt64
mwAbsMs(void)
{
    uint64_t uptime = 0, ns = 0;
    clock_get_uptime(&uptime);
    absolutetime_to_nanoseconds(uptime, &ns);
    return ns / 1000000ULL;
}

static const char *
mwGateName(UInt32 owner)
{
    switch (owner) {
    case MW_GATE_BOOT:    return "boot";
    case MW_GATE_JOIN:    return "join";
    case MW_GATE_ASSOC:   return "assoc";
    case MW_GATE_REFRESH: return "refresh";
    case MW_GATE_RESTART: return "restart";
    case MW_GATE_PROBE:   return "probe";
    case MW_GATE_TXBA:    return "txba";
    case MW_GATE_KEYS:    return "keys";
    case MW_GATE_LINK:    return "link";
    default:              return "?";
    }
}

/*
 * Put the scan state machine back into a usable state after a forced release.
 *
 * Only flags are reset. The firmware may still hold a half-finished command;
 * clearing cmdInFlight here would let a second command be issued on top of it,
 * so that is left to the existing 20 s in-flight watchdog.
 */
// The owner must release its own token. A deadline requests cancellation
// but never lets a second task submit concurrently with the first.
static UInt32
mwChipTake(struct mw8897_softc *sc, UInt32 owner, UInt32 waitMs, const char *who)
{
    /*
     * Fixed number of passes, not a time loop: AGENTS.md rule 11 forbids an
     * unbounded loop in this kext, and the bound is exact - one try every
     * 20 ms, so 15 s is 751 passes.
     */
    const UInt32 passes = waitMs / 20u + 1u;
    bool waited = false;

    for (UInt32 pass = 0; pass < passes; pass++) {
        UInt32 tok = sc->gateSeq + 1;
        if (tok == 0)
            tok = 1;
        sc->gateSeq = tok;
        if (OSCompareAndSwap(0, tok, (volatile UInt32 *)&sc->chipGate)) {
            sc->chipBusy     = 1;
            sc->gateOwner    = owner;
            sc->gateSinceAbs = mwAbsMs();
            if (waited) {
                sc->gateWaits++;
                MWLOG("gate: %s took the gate after waiting", who);
            }
            return tok;
        }

        if (sc->chipGate && mwAbsMs() - sc->gateSinceAbs > MW8897_GATE_TIMEOUT_MS)
            sc->sta.abortScan = 1;
        if (pass + 1 < passes) {
            waited = true;
            IOSleep(20);
        }
    }
    sc->gateTimeouts++;
    MWLOG("gate: %s gave up after %u ms (held by %s)",
          who, waitMs, mwGateName(sc->gateOwner));
    return 0;
}

static void
mwChipPut(struct mw8897_softc *sc, UInt32 tok)
{
    if (tok == 0)
        return;
    if (sc->chipGate == tok) {          /* a stolen token must not clear ours */
        sc->chipGate = 0;
        sc->chipBusy = 0;
    }
}

// sta_cmd.c:158,258,2354 and sta_cmdresp.c:256,424. No power or
// fixed-rate override. The rate bitmap is read from the firmware.
bool
Marvell8897::mwStaInit(UInt16 txCap)
{
    MwSta &sta = fSoftc.sta;
    sta.initMask = 0;
    bzero(sta.rateMap, sizeof(sta.rateMap));
    sta.txCap = txCap <= MW8897_TX_DMA ? txCap : 0;
    sta.fwLimit = sta.txCap;
    fSoftc.txAmsduLimit = 0;
    UInt16 rate[26] = {}; // action/index, RATE_SCOPE (18 words), DROP_CONTROL
    rate[2] = MwRateScope;
    rate[3] = sizeof(sta.rateMap);
    rate[22] = MwRateDrop;
    rate[23] = sizeof(UInt32);
    MwCmdReply reply;
    UInt16 size, result;
    if (!hwSendCommand(MwRateGet, 0, sizeof(rate), rate, MwCmdTimeoutMs,
                       reply, &size, &result)) return false;
    if (!result && size >= 4) {
        for (UInt32 off = 4; off + 4 <= size; ) {
            const UInt8 *p = reply.data() + off;
            const UInt16 n = mwStaLE16(p + 2);
            if (n > size - off - 4) { ++sta.badTlv; break; }
            if (mwStaLE16(p) == MwRateScope && n >= 20) {
                bzero(sta.rateMap, sizeof(sta.rateMap));
                memcpy(sta.rateMap, p + 4, sta.fwApi == 15 && n >= 36 ? 36 : 20);
                sta.initMask |= 1;
            }
            off += 4 + n;
        }
    }
    if (!hwSendCommand(MwPowerGet, 0, 6, NULL, MwCmdTimeoutMs,
                       reply, &size, &result)) return false;
    if (!result && size >= 6) {
        sta.power = mwStaLE16(reply.data() + 2);
        sta.maxPower = reply.data()[4];
        sta.minPower = reply.data()[5];
        sta.initMask |= 2;
    }
    const UInt16 aggr[] = {1, (UInt16)(fSoftc.txAmsduOn && sta.txCap > MwTxMinBuffer), 0};
    if (!hwSendCommand(MwAmsduControl, 1, sizeof(aggr), aggr, MwCmdTimeoutMs,
                       reply, &size, &result)) return false;
    if (!result) {
        sta.initMask |= 4;
        if (size >= 6 && mwStaLE16(reply.data() + 4))
            sta.fwLimit = mwStaLE16(reply.data() + 4);
        fSoftc.txAmsduLimit = sta.aggregateLimit();
    }
    MWLOG("sta: api=%u initMask=%u aggrLimit=%u", sta.fwApi, sta.initMask, fSoftc.txAmsduLimit);
    return true;
}

// New receiver, disconnect or firmware replacement. Command and descriptor
// ownership remain valid until completion; the old session cannot submit.
void
Marvell8897::mwStaSession(const UInt8 *peer)
{
    MwSta &sta = fSoftc.sta;
    if (!fSoftc.chPtrLock) return;
    IOLockLock(fSoftc.chPtrLock);
    sta.closing = 1;
    sta.paused = sta.pendingCsa = sta.pendingWmm = 0;
    __atomic_store_n(&fSoftc.retireEpoch, 0u, __ATOMIC_RELEASE);
    sta.ba.reset();
    sta.trafficWindowMs = sta.lastTransferMs = 0;
    sta.trafficPackets = 0;
    __atomic_store_n(&sta.quietUntilMs, 0ull, __ATOMIC_RELEASE);
    sta.baWatch.reset();
    sta.linkWatch.reset();
    sta.progressFault = 0;
    sta.logged = 0;
    fSoftc.txSourceCheck = 0;
    __atomic_store_n(&sta.wakeUs, 0, __ATOMIC_RELEASE);
    if (peer) memcpy(sta.peer, peer, sizeof(sta.peer));
    else bzero(sta.peer, sizeof(sta.peer));
    fSoftc.addbaPending = 0;
    fSoftc.txPending = 0;
    sta.queued = 0;
    ++sta.invalidations;
    __atomic_add_fetch(&sta.epoch, 1u, __ATOMIC_RELEASE);
    mwEnterpriseResetLocked(peer != NULL);
    fSoftc.link.reset(sta.session());
    bzero(&fSoftc.histogram, sizeof(fSoftc.histogram));
    fSoftc.linkPending = 0;
    fSoftc.linkLastMs = 0;
    __atomic_store_n(&fSoftc.linkEvent, 0u, __ATOMIC_RELEASE);
    IOLockUnlock(fSoftc.chPtrLock);
    if (fSoftc.attached) ifq_flush(&fSoftc.ic.ic_ac.ac_if.if_snd);

}

// The dispatcher only records asynchronous work. No nested HostCmd from
// an event arrived in the middle of another transaction.
void
Marvell8897::mwStaEvent(UInt32 eid, const UInt8 *body, UInt32 n)
{
    MwSta &sta = fSoftc.sta;
    if (eid == MwAmsduChanged) {
        if (n < 2) { ++sta.badTlv; return; }
        sta.fwLimit = mwStaLE16(body);
        fSoftc.txAmsduLimit = (sta.initMask & 4) ? sta.aggregateLimit() : 0;
        ++sta.limitEvents;
        return;
    }
    if (!fSoftc.assocAid || sta.closing) return;
    switch (eid) {
    case 0x19: case 0x1c: // sta_event.c EVENT_RSSI_LOW/HIGH
    case 0x24: case 0x26: // EVENT_DATA_RSSI_LOW/HIGH
        __atomic_store_n(&fSoftc.linkEvent, 1u, __ATOMIC_RELEASE);
        break;
    case MwWmmChanged: __atomic_store_n(&sta.pendingWmm, 1u, __ATOMIC_RELEASE); break;
    case MwTxPause:
        if (!mwStaPause(body, n, sta.peer, sta.paused)) { ++sta.badTlv; return; }
        ++sta.pauseEvents;
        if (!sta.paused) fSoftc.txPending = 1;
        break;
    case MwPortRelease:
        sta.paused = 0;
        fSoftc.txPending = 1;
        break;
    case MwChanSwitch:
        sta.pendingCsa = 1;
        break;
    case 0x037: // BA_STREAM_TIMEOUT, 11n_rxreorder.c:751
        if (n >= 8 && body[0] < 8 && !memcmp(body + 1, sta.peer, 6)) {
            sta.ba.request(body[0], body[7] != 0);
        }
        break;
    }
}

// cfg80211.c mwifiex_dump_station_info + sta_ioctl.c get_stats.
// Issue one request per service pass so RX/TX and pending work run between
// queries. Link-up, not idle RX, is the admission condition.
void
Marvell8897::mwLinkService()
{
    const UInt32 period = fSoftc.linkPeriodMs;
    if (!period || !fSoftc.assocAid || !fSoftc.enabled || !mwDataAllowed() ||
        fSoftc.sta.scan || fSoftc.sta.controlPending() || fSoftc.chipGate ||
        fSoftc.joinPending || fSoftc.assocPending || fSoftc.refreshPending ||
        fSoftc.cmdInFlight || fSoftc.hsActPending || mwFwAsleep() ||
        !fSoftc.ic.ic_bss || !fSoftc.ic.ic_bss->ni_port_valid ||
        fSoftc.ic.ic_state != IEEE80211_S_RUN) return;
    const UInt64 now = mwAbsMs();
    const bool due = !fSoftc.linkLastMs || now - fSoftc.linkLastMs >= period;
    if (!due && !fSoftc.linkPending && !__atomic_load_n(&fSoftc.linkEvent, __ATOMIC_ACQUIRE))
        return;
    if (mwCommandBusy()) return;
    const UInt32 gate = mwChipTake(&fSoftc, MW_GATE_LINK, 0, "link");
    if (!gate) return;
    const UInt32 epoch = fSoftc.sta.session();
    if (due && !fSoftc.linkPending) {
        fSoftc.linkPending = (1u << MwLinkQueries) - 1;
        fSoftc.linkLastMs = now;
    }
    if (__atomic_exchange_n(&fSoftc.linkEvent, 0u, __ATOMIC_ACQ_REL))
        fSoftc.linkPending |= 1u << MwSignalInfo;
    const unsigned q = fSoftc.linkPending ? __builtin_ctz(fSoftc.linkPending) : MwLinkQueries;
    if (q >= MwLinkQueries || !fSoftc.sta.active(epoch) || !fSoftc.assocAid || fSoftc.serviceStop) {
        mwChipPut(&fSoftc, gate);
        return;
    }
    fSoftc.linkPending &= ~(1u << q);
    const MwRssiRequest signal = mwRssiGet();
    const MwDtimRequest mib = {0, MwDtimOid, MwMibRoom, {}};
    // TX_RATE_QUERY and GET_LOG have no action prefix. The transport
    // zeroes the entire request when the body pointer is null.
    const struct Query { UInt16 cmd, length; const void *body; } request[] = {
        {MwSignalCmd, sizeof(signal), &signal}, {MwTxRateCmd, 2, NULL},
        {MwMibCmd, sizeof(mib), &mib}, {MwLogCmd, MwLogWords * sizeof(UInt32), NULL},
        {MwPowerGet, 6, NULL}
    };
    static_assert(sizeof(request)/sizeof(request[0]) == MwLinkQueries, "query table");
    const Query &r = request[q];
    MwCmdReply reply;
    UInt16 len, result;
    const bool ok = hwSendCommand(r.cmd, 0, r.length, r.body, MwCmdTimeoutMs,
                                  reply, &len, &result) && !result;
    IOLockLock(fSoftc.chPtrLock);
    MwLink &s = fSoftc.link;
    if (fSoftc.sta.active(epoch) && !fSoftc.linkLostPending && fSoftc.assocAid) {
        const bool valid = s.accept(epoch, q, ok ? reply.data() : NULL, len, mwAbsMs());
        if (valid && q == MwSignalInfo && fSoftc.ic.ic_bss)
            fSoftc.ic.ic_bss->ni_rssi = mwNormRssi(s.level(false));
    }
    IOLockUnlock(fSoftc.chPtrLock);
    mwChipPut(&fSoftc, gate);
}

// Signed dBm values use decimal strings in IORegistry (OSNumber is unsigned).
// The legacy rssi.dbm diagnostic keeps its documented magnitude convention.
void
Marvell8897::mwPublishLink()
{
    MwLink s;
    mwReadLink(s);
    auto number = [this](const char *name, UInt64 value) {
        fSoftc.dev->setProperty(name, (unsigned long long)value, 64);
    };
    auto signedValue = [this](const char *name, int value) {
        char text[16];
        snprintf(text, sizeof(text), "%d", value);
        fSoftc.dev->setProperty(name, text);
    };
    number("mw8897.link.epoch", s.epoch);
    number("mw8897.link.valid", s.valid);
    number("mw8897.link.dtim", s.has(MwDtim) ? s.dtim : 0);
    number("mw8897.link.beaconTU", s.beacon);
    number("mw8897.link.capability", s.capability);
    number("mw8897.link.txBytes", s.txBytes);
    number("mw8897.link.rxBytes", s.rxBytes);
    number("mw8897.link.txPackets", s.txPackets);
    number("mw8897.link.rxPackets", s.rxPackets);
    number("mw8897.rssi.period", fSoftc.linkPeriodMs);
    number("mw8897.rssi.updates", s.updates[MwSignalInfo]);
    number("mw8897.rssi.dbm", -s.level(false));
    signedValue("mw8897.link.rssi", s.level(false));
    signedValue("mw8897.link.noise", s.level(true));
    signedValue("mw8897.link.rxNoise", s.rxNoise);
    signedValue("mw8897.link.rxSnr", s.rxSnr);
    const char *fields[] = {"dataLast","dataNF","dataAvg","dataAvgNF",
                            "beaconLast","beaconNF","beaconAvg","beaconAvgNF"};
    char name[64];
    for (unsigned i = 0; i < 8; ++i) {
        snprintf(name, sizeof(name), "mw8897.signal.%s", fields[i]);
        signedValue(name, mwDbm(s.signal[i]));
    }
    number("mw8897.link.txPower", s.txPower);
    const char *queries[] = {"signal","rate","dtim","log","power"};
    static_assert(sizeof(queries)/sizeof(queries[0]) == MwLinkQueries, "query names");
    for (unsigned i = 0; i < MwLinkQueries; ++i) {
        snprintf(name, sizeof(name), "mw8897.link.%sUpdates", queries[i]);
        number(name, s.updates[i]);
        snprintf(name, sizeof(name), "mw8897.link.%sErrors", queries[i]);
        number(name, s.errors[i]);
    }
    for (unsigned i = 0; i < 2; ++i) {
        const MwPhyRate &rate = i ? s.rx : s.tx;
        const char *keys[] = {"halfMbps","format","mcs","nss","width","sgi","index","info"};
        const UInt32 v[] = {rate.halfMbps,rate.format,rate.mcs,rate.nss,rate.width,
                            rate.shortGi,rate.index,rate.info};
        for (unsigned j = 0; j < sizeof(v)/sizeof(v[0]); ++j) {
            snprintf(name, sizeof(name), "mw8897.%sRate.%s", i ? "rx" : "tx", keys[j]);
            number(name, v[j]);
        }
    }
    const char *counters[] = {"multicastTx","failed","retry","multiRetry","duplicate",
        "rtsOk","rtsFail","ackFail","rxFrag","multicastRx","fcs","txFrames",NULL,
        "icv0","icv1","icv2","icv3","beaconRx","beaconMiss"};
    static_assert(sizeof(counters)/sizeof(counters[0]) == MwLogWords, "GET_LOG layout");
    for (unsigned i = 0; i < MwLogWords; ++i) {
        if (!counters[i]) continue;
        snprintf(name, sizeof(name), "mw8897.log.%s", counters[i]);
        number(name, s.log[i]);
    }
    number("mw8897.mac.registry", fSoftc.registryMacReady);
    // Allocate outside the pointer lock. Never place the histogram on
    // the kernel stack or expose the mutable accumulator to user space.
    if (fSoftc.chPtrLock) {
        OSData *bins = OSData::withCapacity(sizeof(MwLinkHistogram));
        if (bins) {
            IOLockLock(fSoftc.chPtrLock);
            const bool captured = s.epoch && fSoftc.sta.active(s.epoch) &&
                bins->appendBytes(&fSoftc.histogram, sizeof(MwLinkHistogram));
            IOLockUnlock(fSoftc.chPtrLock);
            if (captured) fSoftc.dev->setProperty("mw8897.link.histogram", bins);
            else fSoftc.dev->removeProperty("mw8897.link.histogram");
            bins->release();
        }
    }
    if (getController())
        getController()->setProperty(kIOLinkSpeed, (unsigned long long)s.tx.halfMbps * 500000ULL, 64);
}

void
Marvell8897::mwStaService()
{
    MwSta &sta = fSoftc.sta;
    if (!fSoftc.assocAid || sta.closing || fSoftc.commands.fenced ||
        fSoftc.commands.stopped || fSoftc.cmdInFlight || fSoftc.resumeReinit ||
        fSoftc.linkLostPending || fSoftc.joinPending || fSoftc.assocPending) return;
    if (!sta.pendingCsa && !sta.ba.pending && !sta.pendingWmm) return;
    const UInt32 gate = mwChipTake(&fSoftc, MW_GATE_TXBA, 0, "sta-event");
    if (!gate) return;
    const UInt32 epoch = sta.session();
    if (sta.pendingCsa) {
        sta.pendingCsa = 0;
        if (mwDeauthCurrent()) fSoftc.linkLostPending = 1;
    } else if (sta.ba.ready(mwAbsMs())) {
        const int slot = sta.ba.take(mwAbsMs());
        if (slot >= 0) {
            const UInt8 tid = slot & 7;
            const UInt32 bit = 1u << tid;
            const bool tx = slot >= 8;
            const bool replace = tx && (sta.ba.replacing & bit);
            const bool ok = mwSendDelba(tid, tx, replace ? 0 : 39);
            if (sta.active(epoch)) {
                if (ok) {
                    ++sta.ba.completed;
                    if (replace) ++sta.baReplaced;
                    if (!tx) {
                        fSoftc.baFlushMask |= bit;
                        fSoftc.rxReorDelMask |= bit;
                    }
                } else if (tx ? (sta.ba.live & bit) != 0 : true) {
                    sta.ba.rejected(slot, mwAbsMs());
                }
            }
        }
    } else if (__atomic_exchange_n(&sta.pendingWmm, 0u, __ATOMIC_ACQ_REL)) {
        MwCmdReply reply;
        UInt16 size, result;
        if (hwSendCommand(MwGetWmm, 0, MwWmmStatusBytes, NULL, MwCmdTimeoutMs,
                          reply, &size, &result) && !result && sta.active(epoch)) {
            MwWmm next = fSoftc.txWmm;
            if (mwStaWmmStatus(next, reply.data(), size)) {
                IOLockLock(fSoftc.chPtrLock);
                if (sta.active(epoch)) { fSoftc.txWmm = next; ++sta.wmmUpdates; }
                IOLockUnlock(fSoftc.chPtrLock);
            } else ++sta.badTlv;
        }
    }
    mwChipPut(&fSoftc, gate);
}

void
Marvell8897::hwAssocThreadEntry(void *param, wait_result_t code)
{
    (void)code;
    Marvell8897 *self = (Marvell8897 *)param;
    if (self)
        self->hwAssocTask();
}

void
Marvell8897::hwAssocTask()
{
    struct ieee80211com *ic = &fSoftc.ic;

    /* Same preconditions as the join thread: never touch the chip before the
     * boot bring-up finished, and never overlap another user of the rings. */
    if (!fSoftc.radioUp || !fSoftc.scanDone || fSoftc.radioDegraded) {
        MWLOG("assoc-thread: refused (up=%d scanDone=%d degraded=%d)",
              (int)fSoftc.radioUp, (int)fSoftc.scanDone, (int)fSoftc.radioDegraded);
        fSoftc.assocPending = 0;
        return;
    }
    /*
     * Blocking wait, 15 s: an association outranks a scan, and a request that
     * arrived while a 4-6 s firmware scan was running used to be discarded
     * outright (`chip busy for 6 s`) with nothing left to retry it.
     */
    const UInt32 gate = mwChipTake(&fSoftc, MW_GATE_ASSOC,
                                   MW8897_ASSOC_GATE_WAIT_MS, "assoc");
    if (gate == 0) {
        MWLOG("assoc-thread: chip gate unavailable for %u ms, request dropped",
              (unsigned)MW8897_ASSOC_GATE_WAIT_MS);
        fSoftc.assocPending = 0;
        return;
    }

    const UInt32 request = fSoftc.assocGeneration;
    if (request != __atomic_load_n(&fSoftc.joinGeneration, __ATOMIC_ACQUIRE)) {
        fSoftc.assocPending = 0;
        mwChipPut(&fSoftc, gate);
        return;
    }
    const bool ok = mwAssociate();
    if (request != __atomic_load_n(&fSoftc.joinGeneration, __ATOMIC_ACQUIRE)) {
        if (ok && fSoftc.assocAid && !mwDeauthCurrent()) fSoftc.linkLostPending = 1;
        fSoftc.assocPending = 0;
        mwChipPut(&fSoftc, gate);
        return;
    }
    mwChipPut(&fSoftc, gate);

    fSoftc.assocResult = ok ? 0 : -1;
    fSoftc.assocPending = 0;
    if (ok) {
        /* Start the stalled-handshake clock (see MW8897_WPA_STALL_MS). */
        fSoftc.assocDoneMs = mwAbsMs();
        fSoftc.wpaStall = 0;
    }

    if (!ok) {
        fSoftc.assocFailCount++;
        MWLOG("assoc-thread: failed (status=%u, #%u), back to scan",
              fSoftc.assocStatus, (unsigned)fSoftc.assocFailCount);
        /*
         * Back off, and stop retrying a target this AP keeps rejecting.
         *
         * Without the sleep this path re-scans within milliseconds: measured
         * 2026-10-31 with two network changes 3 s apart, 110 scans and 110
         * declined end_scans in 7 s, and a HostCmd was still in flight when the
         * next one was issued - which froze RX (cmd.inflight=1, rx.fed static,
         * no DHCP).
         *
         * The delay grows exponentially because the AP is the one that asked
         * for it: status 18 is IEEE80211_STATUS_ASSOC_REJECTED_TEMPORARILY, and
         * the test hotspot hands it out after a burst of associations. Retrying
         * in half a second only refreshes the burst; mwifiex leaves the retry
         * to the connect state machine, which is what the 10 s case mirrors.
         */
        {
            const UInt16 st = fSoftc.assocStatus;
            UInt32 delayMs;
            if (st == 18) {
                delayMs = 10000;                 /* rejected temporarily */
            } else {
                const UInt32 n = fSoftc.assocFailCount > 4 ? 4
                                                          : fSoftc.assocFailCount;
                delayMs = 500u << (n > 0 ? n - 1 : 0);   /* .5,1,2,4,8 s */
            }
            MWLOG("assoc-thread: backing off %u ms", (unsigned)delayMs);
            IOSleep(delayMs);
        }
        if (request != __atomic_load_n(&fSoftc.joinGeneration, __ATOMIC_ACQUIRE)) return;
        if (fSoftc.assocFailCount >= 5) {
            MWLOG("assoc-thread: %u failures for \"%.*s\", dropping the target",
                  (unsigned)fSoftc.assocFailCount,
                  (int)ic->ic_des_esslen, (const char *)ic->ic_des_essid);
            ic->ic_des_esslen = 0;
            bzero(ic->ic_des_essid, sizeof(ic->ic_des_essid));
            fSoftc.assocFailCount = 0;
        }
        ieee80211_new_state(ic, IEEE80211_S_SCAN, -1);
        return;
    }
    fSoftc.assocFailCount = 0;

    /*
     * Order matters, and it is the opposite of what iwn does - because our
     * transition is AUTH -> RUN, not ASSOC -> RUN.
     *
     * ieee80211_newstate() sets LINK_STATE_DOWN unconditionally on entry
     * (ieee80211_proto.c:1333) and re-raises it only inside
     * `case IEEE80211_S_RUN: switch (ostate) { case S_SCAN: case S_ASSOC: ... }`
     * (ieee80211_proto.c:1605). The firmware performs auth+assoc in one
     * 802_11_ASSOCIATE command, so ic_state here is S_AUTH and that inner case
     * does not match: raising the link before the call was overwritten 1 ms
     * later. Measured 2026-10-29 11:26:23.781 `LINK_STATE_IS_UP` /
     * `setLinkStatus status=0x3`, 11:26:23.782 `LINK_STATE_IS_DOWN` /
     * `setLinkStatus status=0x1` - en4 stayed "inactive", the output thread never
     * started, and outputPacket() was called 0 times in the entire boot.
     *
     * Doing the transition first and raising the link afterwards is the same
     * "down on entry, up on success" ordering net80211 itself uses, just
     * performed by the driver because the successful transition does not exist
     * in its state table for this path.
     */
    // FullMAC bypasses node_join. Explicitly close the controlled port
    // even if net80211 kept RSNON and the preceding node was authorized.
    if (ic->ic_bss) {
        if (mwWpaActive()) {
            mwWpaSetPort(false);
            MWLOG("assoc-thread: WPA2 configured, port closed until 4-way completes");
        } else {
            ic->ic_bss->ni_port_valid = 1;
            ic->ic_bss->ni_rsncipher = IEEE80211_CIPHER_USEGROUP;
        }
    }
    MWLOG("assoc-thread: port_valid=%d rsn=%d cipher=%d ic_myaddr=%02x:%02x:%02x:%02x:%02x:%02x bssid=%02x:%02x:%02x:%02x:%02x:%02x",
          ic->ic_bss ? (int)ic->ic_bss->ni_port_valid : -1,
          (ic->ic_flags & IEEE80211_F_RSNON) ? 1 : 0,
          ic->ic_bss ? (int)ic->ic_bss->ni_rsncipher : -1,
          ic->ic_myaddr[0], ic->ic_myaddr[1], ic->ic_myaddr[2],
          ic->ic_myaddr[3], ic->ic_myaddr[4], ic->ic_myaddr[5],
          ic->ic_bss ? ic->ic_bss->ni_bssid[0] : 0,
          ic->ic_bss ? ic->ic_bss->ni_bssid[1] : 0,
          ic->ic_bss ? ic->ic_bss->ni_bssid[2] : 0,
          ic->ic_bss ? ic->ic_bss->ni_bssid[3] : 0,
          ic->ic_bss ? ic->ic_bss->ni_bssid[4] : 0,
          ic->ic_bss ? ic->ic_bss->ni_bssid[5] : 0);

    ieee80211_new_state(ic, IEEE80211_S_RUN, -1);
    ieee80211_set_link_state(ic, LINK_STATE_UP);
    MWLOG("assoc-thread: associated, aid=0x%04x -> S_RUN, link up", fSoftc.assocAid);

    /*
     * Tell the upper layers the network changed, so configd restarts DHCP.
     * Without this a switch completed at the 802.11 layer but left en4 with no
     * IPv4 until reboot (measured 2026-10-30 20:49).
     */
    itlwm_post_ssid_changed();
    itlwm_post_assoc_done();
    mwTrace("assoc-done posted");


}

void
Marvell8897::hwJoinThreadEntry(void *param, wait_result_t code)
{
    (void)code;
    Marvell8897 *self = (Marvell8897 *)param;
    if (self)
        self->hwJoinTask();
}

/*
 * C2a join: one firmware scan, then the stock end-of-scan path.
 *
 * ieee80211_end_scan() is the function that makes net80211 pick a BSS out of
 * ic_tree and drive S_AUTH (it is what iwn calls from iwn_scan_done,
 * ItlIwn.cpp:3115). We have to call it ourselves only because the scan is done
 * by the firmware in one command instead of net80211's channel walk.
 */
void
Marvell8897::hwJoinTask()
{
    struct ieee80211com *ic = &fSoftc.ic;

    /*
     * Snapshot the join target.
     *
     * Measured 2026-10-30 19:59 switching from a WPA2 network to an open one:
     * the join was requested with esslen=14, the firmware scan took ~4.7 s, and
     * 1.6 s in airportd issued its periodic target-less scan which cleared
     * ic_des_esslen to 0. end_scan then had no BSS to pick, the join silently
     * turned into a plain scan, and the system fell back to the preferred
     * network - the user-visible symptom is `-3905` / "could not find network"
     * while the SSID is clearly present in the scan list.
     *
     * Restoring the snapshot right before end_scan keeps the request alive
     * across that race without changing net80211 itself.
     */
    const UInt32 joinGen = fSoftc.joinGen;
    UInt8  wantSsid[IEEE80211_NWID_LEN];
    UInt32 wantLen = ic->ic_des_esslen;
    if (wantLen > sizeof(wantSsid))
        wantLen = sizeof(wantSsid);
    if (wantLen)
        memcpy(wantSsid, ic->ic_des_essid, wantLen);

    if (!fSoftc.radioUp || !fSoftc.scanDone || fSoftc.radioDegraded) {
        MWLOG("join-thread: radio not usable (up=%d scanDone=%d degraded=%d)",
              (int)fSoftc.radioUp, (int)fSoftc.scanDone, (int)fSoftc.radioDegraded);
        fSoftc.joinPending = 0;
        return;
    }
    /*
     * Blocking wait for the chip gate, 15 s (task 2).
     *
     * A firmware scan (refresh or the previous join) holds this gate for a few
     * seconds; airportd asks to join on a ~10 s timer, so a request that landed
     * in that window used to be discarded after 6 s and nothing retried it
     * until the next tick - measured at boot: `join-thread: chip busy for 6 s,
     * request dropped` 6 s after the radio thread started. A join outranks a
     * scan: a refresh that is queued but has not entered the chip yet sees
     * joinPending and steps aside (hwRefreshTask), and a refresh already inside
     * the chip finishes its bounded single command well within this wait.
     */
    MWLOG("join-thread: queued gen=%u ssid=\"%.*s\" state=%d gate=%s",
          (unsigned)joinGen, (int)wantLen, (const char *)wantSsid,
          (int)ic->ic_state, mwGateName(fSoftc.gateOwner));
    /*
     * Fast join: reuse a scan that is only a few seconds old.
     *
     * Measured 2026-11-02 (boot timeline): radio up at T+2 s, the boot scan
     * finished at T+9.7 s, airportd asked to join at T+13 s and this thread then
     * ran *another* full 38-channel sweep for 7.7 s - for an SSID the scan at
     * T+9.7 s had already reported. That second sweep was 8-10 s of the "takes
     * 20 s to connect".
     *
     * end_scan() picks from ic_tree, and ic_tree still holds the boot scan's
     * nodes, so the join only needs to know that the target is on the air. If
     * it is in the last scan and that scan is younger than
     * MW8897_JOIN_SCAN_MAX_AGE_MS, skip the sweep and the chip gate entirely;
     * if end_scan then declines, the ordinary path runs as the fallback.
     */
    bool reuseScan = false;
    /*
     * ... and it is allowed while associated too: in that case the only extra
     * step is the deauthenticate of the current AP, done below the same way
     * hwScan() does it. Skipping the *sweep* is what matters - issuing SCAN
     * immediately after DEAUTHENTICATE is the combination that timed out.
     */
    if (fSoftc.fastJoin && fSoftc.lastScanMs != 0 && wantLen > 0) {
        const UInt64 now = mwAbsMs();
        if (now >= fSoftc.lastScanMs &&
            (now - fSoftc.lastScanMs) <= MW8897_JOIN_SCAN_MAX_AGE_MS) {
            for (UInt32 i = 0; i < fSoftc.scanSsidCount; i++) {
                if (fSoftc.scanSsidLen[i] == wantLen &&
                    memcmp(fSoftc.scanSsid[i], wantSsid, wantLen) == 0) {
                    reuseScan = true;
                    break;
                }
            }
        }
    }
    /*
     * Publish the decision to the ioreg trace as well: the unified log loses
     * whole boots on this machine, and this is the one number that explains the
     * connection time.
     */
    {
        char why[96];
        const UInt64 now2 = mwAbsMs();
        snprintf(why, sizeof(why), "join fast=%d age=%u ssids=%u hit=%d",
                 fSoftc.fastJoin ? 1 : 0,
                 (unsigned)((fSoftc.lastScanMs && now2 >= fSoftc.lastScanMs)
                                ? (now2 - fSoftc.lastScanMs) : 0),
                 (unsigned)fSoftc.scanSsidCount, reuseScan ? 1 : 0);
        mwTrace(why);
    }
    if (reuseScan) {
        MWLOG("join-thread: reusing the scan from %llu ms ago (target \"%.*s\" "
              "already there), skipping the rescan",
              (unsigned long long)(mwAbsMs() - fSoftc.lastScanMs),
              (int)wantLen, (const char *)wantSsid);
        fSoftc.joinsReused++;
        if (fSoftc.assocAid != 0) {
            /*
             * Reusing a scan means skipping hwScan(), and hwScan() is where the
             * deauthenticate lives. Switching networks while associated still
             * has to take the firmware off the current AP, otherwise the new
             * association cannot take - but only the deauth, no scan behind it:
             * a SCAN issued straight after a DEAUTHENTICATE (or right after the
             * sweep that just finished) is exactly the command that timed out
             * after 15 s on 2026-11-05 18:01 and left every switch failing with
             * -3905.
             */
            const UInt32 dgate = mwChipTake(&fSoftc, MW_GATE_JOIN,
                                            MW8897_JOIN_GATE_WAIT_MS, "join-deauth");
            if (dgate == 0) {
                MWLOG("join-thread: gate unavailable for the switch deauth");
                fSoftc.joinPending = 0;
                return;
            }
            const bool dok = mwDeauthCurrent();
            mwChipPut(&fSoftc, dgate);
            if (!dok) {
                /*
                 * Keep going instead of giving up (2026-11-06).
                 *
                 * A failed DEAUTHENTICATE used to abort the whole switch: the
                 * UI showed -3912 ("connection failed") while the old link was
                 * still up and perfectly usable, and nothing retried until
                 * airportd's next poll. The firmware replaces the station entry
                 * when HostCmd 0x0012 names a different BSSID, so the honest
                 * fallback is to try the association anyway - if the stale
                 * association really blocks it, mwAssociate() returns the AP's
                 * status and the normal retry/backoff path runs.
                 */
                mwTrace("switch refused: old association live");
                fSoftc.joinPending = 0;
                return;
            }
        }
        fSoftc.joinPending = 0;
    } else {    const UInt32 gate = mwChipTake(&fSoftc, MW_GATE_JOIN,
                                   MW8897_JOIN_GATE_WAIT_MS, "join");
    if (gate == 0) {
        MWLOG("join-thread: chip gate unavailable for 15 s, request dropped");
        fSoftc.joinPending = 0;
        return;
    }
    if (!hwScan(false)) {
        MWLOG("join-thread: scan failed");
        mwChipPut(&fSoftc, gate);
        fSoftc.joinPending = 0;
        return;
    }
    MWLOG("join-thread: scan done (aps=%u)", fSoftc.scanAps);
    /*
     * Chip work is over: release before end_scan, because end_scan can drive
     * net80211 into S_AUTH and that spawns the association thread, which needs
     * the gate.
     */
    mwChipPut(&fSoftc, gate);
    fSoftc.joinPending = 0;
    }

    /*
     * A newer request arrived while this scan was running (fast switching, or
     * airportd overwriting the target). The scan we just did was for the old
     * target, so starting from it would associate to the wrong network - that
     * spin produced 110 declined end_scans in 7 s on 2026-10-31. Re-run for
     * the current target instead; each request bumps joinGen, so this cannot
     * repeat for the same request.
     */
    if (fSoftc.joinGen != joinGen) {
        MWLOG("join-thread: superseded by a newer request, rescanning");
        hwStartJoinThread();
        return;
    }

    /*
     * end_scan dereferences ic_bss / ic_media.ifm_cur and walks ic_tree, so it
     * must not run on a half-initialised interface.
     */
    if (ic->ic_bss == NULL || ic->ic_media.ifm_cur == NULL || RB_EMPTY(&ic->ic_tree)) {
        MWLOG("join-thread: end_scan skipped (bss=%p media=%p empty=%d)",
              (void *)ic->ic_bss, (void *)ic->ic_media.ifm_cur,
              RB_EMPTY(&ic->ic_tree) ? 1 : 0);
        return;
    }
    /*
     * The desired SSID can be cleared while the firmware scan runs (see the
     * snapshot at the top). Put it back so end_scan still picks the network the
     * user asked for instead of degenerating into a plain scan.
     */
    /*
     * Restore whenever the current target differs - not only when it is empty.
     *
     * Measured 2026-10-30 20:15: joining test started at :11, the firmware scan
     * finished at :15.8, and by then airportd had already overwritten
     * ic_des_essid with the preferred WPA2 network: end_scan therefore
     * associated to test AP and networksetup reported -3905 even though the user
     * asked for test and test was in the scan list.
     *
     * This thread exists only to serve the join that requested it; if a newer
     * request arrives later, airportd re-issues it on its own timer.
     */
    if (wantLen != 0 &&
        (ic->ic_des_esslen != wantLen ||
         memcmp(ic->ic_des_essid, wantSsid, wantLen) != 0)) {
        MWLOG("join-thread: target changed to \"%.*s\" during the scan; "
              "restoring \"%.*s\"",
              (int)ic->ic_des_esslen, (const char *)ic->ic_des_essid,
              (int)wantLen, wantSsid);
        memcpy(ic->ic_des_essid, wantSsid, wantLen);
        ic->ic_des_esslen = (u_int)wantLen;
    }

    MWLOG("join-thread: calling ieee80211_end_scan()");
    ieee80211_end_scan(&ic->ic_ac.ac_if);
    /*
     * Re-arm the scan-cache guard that end_scan() just cleared (2026-11-06).
     *
     * ieee80211_end_scan() does `if (ic->ic_scan_count) ic->ic_flags &=
     * ~IEEE80211_F_ASCAN;` (node.c:1416), and from that moment on airportd's
     * periodic setSCANCACHE_CLEAR (AirportSTAIOCTL.cpp:1178) sees neither ASCAN
     * nor BGSCAN and runs ieee80211_free_allnodes(ic, 0) - which keeps only
     * ic_bss, i.e. exactly the AP we are associated to. That is the whole of
     * "除了已连接的 AP 其余 AP 都搜不到": measured 2026-11-06 21:0x, right after
     * boot `airport -s` listed 6 APs, and after one join+end_scan it listed
     * only the connected one.
     *
     * Keeping ASCAN set is safe in this stack while associated: besides this
     * guard, net80211 only consults it in ieee80211_next_scan() and in the
     * S_SCAN probe-request path (ieee80211_proto.c:1445), neither of which runs
     * here. The cache is not immortal either - mwPruneScanNodes() deletes every
     * node the newest sweep did not see.
     */
    ic->ic_flags |= IEEE80211_F_ASCAN;
    if (ic->ic_state != IEEE80211_S_SCAN) {
        fSoftc.swEndSelected++;
        mwTrace("endscan selected");
        MWLOG("join-thread: end_scan selected a BSS, state=%d", (int)ic->ic_state);
    } else {
        fSoftc.swEndDeclined++;
        fSoftc.joinDeclinedAt = mwAbsMs();
        mwTrace("endscan declined");
        /*
         * Task 1: the driver no longer picks an AP on its own.
         *
         * end_scan is net80211's own selection and the only path that drives
         * S_AUTH here; when it declines, the BSS it refused is reported with
         * the exact reason (ieee80211_match_bss() bits) and the request stops.
         * airportd re-issues the join on its own timer, and mwNewState()
         * refuses to rescan from inside end_scan for MW8897_DECLINE_BACKOFF_MS,
         * so a decline cannot spin the join thread through firmware scans.
         */
        mwLogJoinCandidates(wantSsid, wantLen);
    }
    mwPublishStatus();
}

/*
 * Why ieee80211_end_scan() refused to pick a BSS.
 *
 * The bits are ieee80211_node.h:453-460 (IEEE80211_NODE_ASSOCFAIL_*). Calling
 * ieee80211_match_bss() here is a diagnostic, not a decision: it is the same
 * function end_scan ran a moment ago, and it also records ni_assoc_fail, which
 * is what net80211 itself keeps for the UI.
 */
void
Marvell8897::mwLogJoinCandidates(const UInt8 *wantSsid, UInt32 wantLen)
{
    struct ieee80211com *ic = &fSoftc.ic;

    MWLOG("join: declined - state=%d flags=0x%x curmode=%d des_esslen=%u "
          "des_bssid=%d rsnon=%d protos=0x%x akms=0x%x ciphers=0x%x",
          (int)ic->ic_state, (unsigned)ic->ic_flags, (int)ic->ic_curmode,
          (unsigned)ic->ic_des_esslen,
          (ic->ic_flags & IEEE80211_F_DESBSSID) ? 1 : 0,
          (ic->ic_flags & IEEE80211_F_RSNON) ? 1 : 0,
          (unsigned)ic->ic_rsnprotos, (unsigned)ic->ic_rsnakms,
          (unsigned)ic->ic_rsnciphers);

    struct ieee80211_node *ni = NULL;
    UInt32 n = 0, matched = 0;
    RB_FOREACH(ni, ieee80211_tree, &ic->ic_tree) {
        if (n >= 8)
            break;
        const int fail = ieee80211_match_bss(ic, ni, 0);
        const bool isTarget = (wantLen != 0 && ni->ni_esslen == wantLen &&
                               memcmp(ni->ni_essid, wantSsid, wantLen) == 0);
        if (isTarget)
            matched++;
        MWLOG("join: node%u \"%.*s\" chan=%u flags=0x%x cap=0x%04x rssi=%d "
              "esslen=%u fail=0x%x%s",
              n, (int)ni->ni_esslen, (const char *)ni->ni_essid,
              ieee80211_chan2ieee(ic, ni->ni_chan),
              (ni->ni_chan != NULL && ni->ni_chan != IEEE80211_CHAN_ANYC)
                  ? (unsigned)ni->ni_chan->ic_flags : 0xffffffffu,
              (unsigned)ni->ni_capinfo, (int)ni->ni_rssi,
              (unsigned)ni->ni_esslen, (unsigned)fail,
              isTarget ? " <target>" : "");
        n++;
    }
    MWLOG("join: declined - nodes=%u matching=\"%.*s\"=%u "
          "(fail bits: 1=chan 2=ibss 4=privacy 8=basicrate 10=essid "
          "20=bssid 40=wpa-proto)", n, (int)wantLen, (const char *)wantSsid,
          matched);
}

bool
Marvell8897::hwStartJoinThread()
{
    const UInt32 expired = __atomic_load_n(&fSoftc.expiredJoin, __ATOMIC_ACQUIRE);
    if (expired && expired == __atomic_load_n(&fSoftc.joinGeneration, __ATOMIC_ACQUIRE))
        return false; // only a new profile request may restart a silent supplicant
    /*
     * Hard precondition, added after the boot panic: the boot radio thread owns
     * the chip until it has finished bring-up + first scan and set scanDone. A
     * join that started earlier would re-enter hwScan() concurrently.
     */
    if (fSoftc.joinHoldUntil != 0) {
        const UInt64 nowh = mwAbsMs();
        if (nowh < fSoftc.joinHoldUntil) {
            MWLOG("join-thread: held for another %u ms (the AP stopped answering "
                  "our handshakes; see the loop breaker)",
                  (unsigned)(fSoftc.joinHoldUntil - nowh));
            return false;
        }
        fSoftc.joinHoldUntil = 0;
    }
    if (!fSoftc.radioUp || !fSoftc.scanDone || fSoftc.radioDegraded) {
        MWLOG("join-thread: refused (up=%d scanDone=%d degraded=%d)",
              (int)fSoftc.radioUp, (int)fSoftc.scanDone, (int)fSoftc.radioDegraded);
        return false;
    }
    /*
     * Every request supersedes the one in flight (fast switching).
     *
     * Measured 2026-10-31 with two network changes 3 s apart: this function
     * returned true without doing anything because a join was already pending,
     * so the second request was silently swallowed while the first thread kept
     * working on the OLD target - scan, end_scan, self-select and a rejected
     * association, 110 times in 7 s, with a command left in flight that stopped
     * RX (endscan.declined=110, scan.count=116, assoc.status=18,
     * cmd.inflight=1). The generation counter lets the running thread notice
     * that a newer target exists and re-scan for it instead of finishing the
     * stale one.
     */
    fSoftc.joinGen++;
    if (fSoftc.joinPending)
        return true;

    fSoftc.joinPending = 1;
    thread_t th = NULL;
    const kern_return_t kr =
        kernel_thread_start(&Marvell8897::hwJoinThreadEntry, this, &th);
    if (kr != KERN_SUCCESS) {
        fSoftc.joinPending = 0;
        MWLOG("join-thread: start failed 0x%x", kr);
        return false;
    }
    thread_deallocate(th);
    return true;
}

void
Marvell8897::hwScanThreadEntry(void *param, wait_result_t code)
{
    (void)code;
    Marvell8897 *self = (Marvell8897 *)param;
    if (self) {
        self->hwScanTask();
        __atomic_store_n(&self->fSoftc.scanExited, true, __ATOMIC_RELEASE);
        self->getController()->release();
        self->release();
    }
}

/*
 * Radio restart: re-initialise the chip after the firmware stopped delivering.
 *
 * Measured 2026-10-31 23:47 on test: TX still left the interface (tx.sent moved
 * with each ping, tx.dropped 0) but rx.wr had not advanced for minutes, the
 * gateway never answered ARP, a scan returned only the associated BSS and even
 * a forced re-association left port.open at 0. Only a reboot recovered it, so
 * the recovery here is the same sequence a reboot performs: download the
 * firmware again, re-init the rings, re-enable the data path, rescan, rejoin.
 *
 * Runs on its own thread because it has to stop the service thread, which owns
 * the rings. Bounded to MW8897_MAX_RESTARTS per boot; every step is one of the
 * calls the boot path already uses.
 */
/*
 * Chip hard reset.
 *
 * History that leads here: a bus-master/memory toggle does not reach the
 * firmware CPU (2026-11-01 00:0x, bring-up failed in 0.7 s after it), and the
 * D3 route is a dead end on this host - setPowerState(0) returns success but
 * only takes the device to D3hot, so SCRATCH_3 still read the 0xfedcba00 we
 * write at init and the re-download failed the same way.
 *
 * What is left is the firmware's own reset doorbell plus, as a fallback, a
 * secondary bus reset on the parent port:
 *   1. quiesce: mask host interrupts, clear the doorbell, drop bus mastering
 *      and memory decoding;
 *   2. pulse the reset bit in CPU_INT_EVENT (0x1) for 10 ms, then clear it and
 *      give the firmware 200 ms to come up;
 *   3. re-enable memory/bus mastering and verify BAR2 still answers;
 *   4. poll SCRATCH_3 until it stops reading all-ones (bootrom up) and return
 *      an IOReturn: kIOReturnSuccess, or the failure that was seen.
 *
 * SBR (mwSbrReset) is used by the caller once this has failed twice in a row.
 */
IOReturn
Marvell8897::mwPcieHardReset()
{
    if (fSoftc.dev == NULL || fSoftc.regs == NULL)
        return kIOReturnNotReady;

    const UInt32 scr3Before = hwRead(MW8897_SCRATCH_3);
    MWLOG("reset: CPU_INTR_RESET start (scr3 before=0x%08x)", scr3Before);

    /* --- 1. quiesce ------------------------------------------------------ */
    hwWrite(MW8897_HOST_INT_MASK, 0);
    hwWrite(MW8897_CPU_INT_EVENT, 0);
    fSoftc.dev->setBusMasterEnable(false);
    fSoftc.dev->setMemoryEnable(false);
    IOSleep(20);

    /* --- 2. pulse the reset bit ----------------------------------------- */
    hwWrite(MW8897_CPU_INT_EVENT, MW8897_CPU_INTR_RESET_PULSE);
    IOSleep(10);
    hwWrite(MW8897_CPU_INT_EVENT, 0);
    IOSleep(200);

    /* --- 3. bus back on, BAR2 must still answer ------------------------- */
    fSoftc.dev->setMemoryEnable(true);
    fSoftc.dev->setBusMasterEnable(true);
    IOSleep(20);
    hwWrite(MW8897_HOST_INT_MASK, MW8897_HOST_INTR_MASK);

    const UInt32 probe = hwRead(MW8897_SCRATCH_3);
    if (probe == 0xFFFFFFFFu) {
        MWLOG("reset: CPU_INTR_RESET failed (scr3=0x%08x, BAR dead)", probe);
        return kIOReturnNoDevice;
    }

    /* --- 4. wait for the bootrom ---------------------------------------- */
    UInt32 st = probe;
    for (UInt32 i = 0; i < 40; i++) {
        st = hwRead(MW8897_SCRATCH_3);
        if (st != 0xFFFFFFFFu && st != scr3Before)
            break;
        IOSleep(50);
    }
    MWLOG("reset: CPU_INTR_RESET done (scr3 before=0x%08x after=0x%08x, scr2=0x%08x)",
          scr3Before, st, hwRead(MW8897_SCRATCH_2));

    hwWrite(MW8897_HOST_INT_STATUS_MASK, MW8897_HOST_INTR_MASK);
    /*
     * The pulse only counts if the firmware state actually moved.
     *
     * Measured 2026-11-01 01:5x: SCRATCH_3 read 0xfedcba00 before and after the
     * pulse, i.e. nothing was reset, and the follow-up bring-up failed in 0.7 s.
     * Reporting that as success also kept the SBR fallback from ever running,
     * so an unchanged value is a failure.
     */
    if (st == scr3Before) {
        MWLOG("reset: CPU_INTR_RESET had no effect (scr3 unchanged)");
        return kIOReturnTimeout;
    }
    return kIOReturnSuccess;
}

/*
 * Secondary bus reset on the parent port.
 *
 * Fallback for the case the CPU reset cannot clear: toggling the bridge's
 * Secondary Bus Reset bit resets every device below the port, which includes
 * this chip's firmware CPU. The bridge is the IOPCIDevice above ours; its
 * config space is reachable without ACPI. After the reset the BAR decode may
 * have been re-arbitrated, so BAR2 is re-read and re-mapped when the address
 * changed before the caller is told the reset worked.
 */
IOReturn
Marvell8897::mwSbrReset()
{
    if (fSoftc.dev == NULL)
        return kIOReturnNotReady;

    /*
     * The device tree is  rootport(IOPCIDevice) -> IOPCIBridge -> our device,
     * so the bridge control register lives one or two levels up, not in the
     * immediate parent (which is the bus provider). Walk up until an
     * IOPCIDevice that is not us shows up.
     */
    IOPCIDevice *bridge = NULL;
    IORegistryEntry *p = fSoftc.dev->getParentEntry(gIOServicePlane);
    for (int i = 0; i < 4 && p != NULL; i++) {
        IOPCIDevice *cand = OSDynamicCast(IOPCIDevice, p);
        if (cand != NULL && cand != fSoftc.dev) {
            bridge = cand;
            break;
        }
        p = p->getParentEntry(gIOServicePlane);
    }
    if (bridge == NULL) {
        MWLOG("reset: SBR unavailable (no IOPCIDevice above us)");
        return kIOReturnUnsupported;
    }

    const UInt32 bar2Before = fSoftc.dev->configRead32(kIOPCIConfigBaseAddress2);
    const UInt32 scr3Before = hwRead(MW8897_SCRATCH_3);
    MWLOG("reset: SBR start (scr3 before=0x%08x bar2=0x%08x)", scr3Before, bar2Before);

    hwWrite(MW8897_HOST_INT_MASK, 0);
    fSoftc.dev->setBusMasterEnable(false);
    fSoftc.dev->setMemoryEnable(false);
    IOSleep(20);

    UInt16 brc = bridge->configRead16(kPCI2PCIBridgeControl);
    bridge->configWrite16(kPCI2PCIBridgeControl, (UInt16)(brc | 0x0040));
    IOSleep(200);
    bridge->configWrite16(kPCI2PCIBridgeControl, brc);
    IOSleep(200);

    const UInt32 bar2After = fSoftc.dev->configRead32(kIOPCIConfigBaseAddress2);
    if (bar2After != bar2Before) {
        /*
         * SBR resets the whole secondary bus, and the BAR decode does not come
         * back on its own: measured 2026-11-01 02:1x, BAR2 read 0x9150000c
         * before and 0x0000000c after, so the remap had no address to map.
         * The bridge window is unchanged, so writing the saved address back is
         * the same assignment PCI enumeration would have made.
         */
        MWLOG("reset: SBR moved BAR2 (0x%08x -> 0x%08x), restoring",
              bar2Before, bar2After);
        fSoftc.dev->configWrite32(kIOPCIConfigBaseAddress2, bar2Before);
        IOSleep(20);
        if (fSoftc.bar2Map != NULL) {
            fSoftc.bar2Map->release();
            fSoftc.bar2Map = NULL;
            fSoftc.regs = NULL;
        }
        if (!hwBringUp(fSoftc.dev)) {
            MWLOG("reset: SBR remap failed");
            return kIOReturnNoDevice;
        }
        MWLOG("reset: SBR BAR2 restored (0x%08x)",
              fSoftc.dev->configRead32(kIOPCIConfigBaseAddress2));
    } else {
        fSoftc.dev->setMemoryEnable(true);
        fSoftc.dev->setBusMasterEnable(true);
        IOSleep(20);
        hwWrite(MW8897_HOST_INT_MASK, MW8897_HOST_INTR_MASK);
    }

    /*
     * Give the bootrom time to answer again.
     *
     * Measured 2026-11-01 02:2x: the BAR was restored correctly but the very
     * next read returned 0xffffffff, i.e. the device was still coming out of
     * reset. 2 s, the same budget the CPU path uses, before calling it failed.
     */
    UInt32 st = 0xFFFFFFFFu;
    for (UInt32 i = 0; i < 40; i++) {
        st = hwRead(MW8897_SCRATCH_3);
        if (st != 0xFFFFFFFFu)
            break;
        IOSleep(50);
    }
    MWLOG("reset: SBR done (scr3 before=0x%08x after=0x%08x)",
          scr3Before, st);
    if (st == 0xFFFFFFFFu)
        return kIOReturnNoDevice;
    hwWrite(MW8897_HOST_INT_STATUS_MASK, MW8897_HOST_INTR_MASK);
    return kIOReturnSuccess;
}

/*
 * PMCSR power cycle: upstream's Surface Pro 4 ladder (2026-11-11).
 *
 * mwifiex carries a DMI quirk whose first table entry is this exact machine
 * (pcie_quirks.c:8-16, "Surface Pro 4" -> QUIRK_FW_RST_D3COLD) and whose
 * comment says why: "On MS Surface gen4+ devices FLR isn't effective to
 * recover from hangups, so we power-cycle the card instead." The
 * implementation (pcie_quirks.c:121) puts the endpoint AND its upstream
 * bridge through D3cold and back, then re-downloads the firmware.
 *
 * macOS has no pci_set_power_state(), so the portable lever is the PM
 * capability's PMCSR. That reaches D3hot, not D3cold, and whether D3hot is
 * enough on this platform is exactly what resetmode=2/3 measures. Success is
 * judged the way mwPcieHardReset() judges it: the chip must stop reporting
 * SCRATCH_3 = FIRMWARE_READY, because a real power cycle leaves it without a
 * firmware until hwRadioBringUp() downloads one again. If it still reads
 * READY afterwards, nothing was reset and that is reported as a failure
 * instead of being papered over.
 */
/* MW_PCI_STATUS_REG / MW_PCI_CAP_PTR are defined once, above mwAspmSurvey(). */
#define MW_PCI_PM_CAP_ID    0x01
#define MW_PCI_PMCSR_REG    0x04        /* relative to the PM capability */
#define MW_PCI_PM_D0        0x00u
#define MW_PCI_PM_D3HOT     0x03u

UInt8
Marvell8897::mwPciPmCap(IOPCIDevice *dev)
{
    if (dev == NULL)
        return 0;
    if ((dev->configRead16(MW_PCI_STATUS_REG) & 0x0010) == 0)
        return 0;                       /* no capability list */
    UInt8 cap = (UInt8)(dev->configRead8(MW_PCI_CAP_PTR) & 0xFC);
    for (int i = 0; cap != 0 && i < 48; i++) {
        const UInt8 id = dev->configRead8(cap);
        if (id == MW_PCI_PM_CAP_ID)
            return cap;
        if (id == 0xFF)                 /* unpopulated config space */
            break;
        cap = (UInt8)(dev->configRead8(cap + 1) & 0xFC);
    }
    return 0;
}

bool
Marvell8897::mwSetPmState(IOPCIDevice *dev, UInt16 state, const char *who)
{
    const UInt8 cap = mwPciPmCap(dev);
    if (cap == 0) {
        MWLOG("reset: %s has no PM capability, cannot request D%u", who,
              (unsigned)(state == MW_PCI_PM_D3HOT ? 3 : 0));
        return false;
    }
    const UInt16 csr = dev->configRead16(cap + MW_PCI_PMCSR_REG);
    const UInt16 before = (UInt16)(csr & 0x3u);
    if (before != state) {
        dev->configWrite16(cap + MW_PCI_PMCSR_REG,
                           (UInt16)((csr & ~0x3u) | state));
        IOSleep(50);
    }
    const UInt16 after = (UInt16)(dev->configRead16(cap + MW_PCI_PMCSR_REG) & 0x3u);
    MWLOG("reset: %s PMCSR@0x%02x D%u -> D%u (readback D%u)", who,
          (unsigned)cap, (unsigned)before,
          (unsigned)(state == MW_PCI_PM_D3HOT ? 3 : 0), (unsigned)after);
    return after == state;
}

/*
 * Ask the firmware to stop before the reset pulls the power (2026-11-11).
 *
 * Every upstream implementation does this and we did not: mwifiex's
 * mwifiex_shutdown_sw() waits for fw_done, deauthenticates, sends
 * mwifiex_init_shutdown_fw(priv, MWIFIEX_FUNC_SHUTDOWN) - HostCmd 0x00AA with
 * an empty body - and only then tears the driver down (main.c:1500-1524).
 * mwifiex_pcie_remove()/reset_prepare() repeat the same order before the
 * hardware reset (pcie.c:446-460). Our ladder went straight from "data path
 * declared lost" to CPU_INTR_RESET / SBR / PMCSR, i.e. it reset a firmware
 * that was never asked to stop.
 *
 * The body is empty on purpose: FUNC_INIT is sent the same way at bring-up
 * (hwSendCommand(HOSTCMD_FUNC_INIT, 1, 0, NULL, 500, ...)), and sta_cmd.c
 * gives FUNC_SHUTDOWN nothing to fill in.
 *
 * Bounded: mwDeauthCurrent() is bounded at 2 s, the shutdown itself 500 ms.
 * A failure is logged and does NOT abort the reset - the command channel is
 * alive at this wedge by definition of the trigger, so a timeout here is a
 * finding of its own.
 *
 * This is only safe when the chosen reset can re-download firmware. With the
 * historical ladder (resetMode 1) it cannot: CPU_INTR_RESET is not a reset
 * command and SBR never brought the chip back, so a halted firmware would stay
 * halted until reboot - and the 0x0086 probe would lose its channel too. The
 * caller only reaches this with fwShutdownOn set, which defaults to 0 except
 * for resetMode 3.
 */
#define MW_FWSHUTDOWN_CMD_MS  500u

void
Marvell8897::mwFwShutdown(const char *why)
{
    if (fSoftc.fwShutdownOn == 0)
        return;
    if (fSoftc.cmdDma == NULL || fSoftc.rspDma == NULL)
        return;
    /*
     * radioDegraded would make hwRead/hwWrite inert, so the command could not
     * be delivered at all. It is also the one state where the chip has already
     * missed three commands: sending a fourth teaches nobody anything, and the
     * reset below is the right move.
     */
    if (fSoftc.radioDegraded) {
        MWLOG("shutdown: radio degraded, skipping FUNC_SHUTDOWN before the reset");
        return;
    }

    if (fSoftc.resetMode != 3)
        MWLOG("shutdown: resetmode=%u cannot re-download firmware - the chip "
              "will stay halted until reboot if 0x00AA is accepted",
              (unsigned)fSoftc.resetMode);

    /* ① leave the AP first (HostCmd 0x0024), as mwifiex_shutdown_sw does. */
    const UInt32 scr3Before = hwRead(MW8897_SCRATCH_3);
    const bool deauthed = mwDeauthCurrent();

    /* ② stop the firmware itself (HostCmd 0x00AA, empty body). */
    MwCmdReply resp;
    UInt16 size = 0, result = 0;
    const bool ok = hwSendCommand(HOSTCMD_FUNC_SHUTDOWN, 1, 0, NULL,
                                  MW_FWSHUTDOWN_CMD_MS, resp, &size, &result);
    if (!ok) {

        fSoftc.fwShutdownFails++;
    } else if (result != 0) {
        fSoftc.fwShutdownFails++;
    } else {
        fSoftc.fwShutdowns++;
    }
    /*
     * SCRATCH_3 is the only firmware-state register we can read, and the reset
     * below judges success by whether it still reads FIRMWARE_READY. Record it
     * before and after, so "the shutdown changed nothing" and "the shutdown
     * already took the chip down" cannot be confused with a failed reset.
     * SCRATCH_2 is the download handshake (the boot ROM writes the next block
     * length there), so its value after the shutdown says whether a re-download
     * can even start - which is exactly what resetmode=4 tests.
     */
    MWLOG("shutdown: %s deauth=%s func_shutdown=%s result=0x%04x rsp=%u "
          "scr3 0x%08x -> 0x%08x scr2=0x%08x",
          (why != NULL) ? why : "?", deauthed ? "ok" : "FAILED",
          !ok ? "timeout" : "ok", result, (unsigned)size, scr3Before,
          hwRead(MW8897_SCRATCH_3), hwRead(MW8897_SCRATCH_2));
    mwTrace(ok ? "fw shutdown" : "fw shutdown FAIL");
}

/*
 * Is this PCI-to-PCI bridge a root port?
 *
 * Structural test, not a name lookup: walk up from the bridge and see whether
 * another IOPCIDevice sits above it. A switch port always has one (the
 * upstream port or the host bridge); a root port has only non-PCI parents
 * (the ACPI/platform plane). It matters because a root port is where a raw
 * PMCSR D3hot write stops being a local device reset and becomes a change to
 * the platform's PCIe topology - see the guard in mwPmCycle().
 */
static bool
mwIsRootPort(IOPCIDevice *bridge)
{
    IORegistryEntry *p = bridge->getParentEntry(gIOServicePlane);
    for (int i = 0; i < 8 && p != NULL; i++) {
        if (OSDynamicCast(IOPCIDevice, p) != NULL)
            return false;               /* a switch port: a PCI parent exists */
        p = p->getParentEntry(gIOServicePlane);
    }
    return true;
}

IOReturn
Marvell8897::mwPmCycle(bool includeDevice)
{
    if (fSoftc.dev == NULL)
        return kIOReturnNotReady;

    /* Same upstream-bridge hunt as mwSbrReset(): the bridge control register
     * lives one or two levels up, not in the immediate parent. */
    IOPCIDevice *bridge = NULL;
    IORegistryEntry *p = fSoftc.dev->getParentEntry(gIOServicePlane);
    for (int i = 0; i < 4 && p != NULL; i++) {
        IOPCIDevice *cand = OSDynamicCast(IOPCIDevice, p);
        if (cand != NULL && cand != fSoftc.dev) {
            bridge = cand;
            break;
        }
        p = p->getParentEntry(gIOServicePlane);
    }
    if (bridge == NULL) {
        MWLOG("reset: no upstream IOPCIDevice above us, PM cycle unavailable");
        return kIOReturnUnsupported;
    }

    /*
     * Root-port guard (2026-11-11, after a machine-wide freeze).
     *
     * Measured that day: with resetmode=3 the box froze hard - no panic, no
     * hang report, the unified log of that boot never reached the disk - inside
     * the window where the ladder could first have run. The ladder never
     * declared itself in that boot (no snapshot, datalost 0), so the freeze is
     * not proven to be ours; but writing PMCSR directly on a ROOT PORT is the
     * one platform-level operation this driver has ever performed, it bypasses
     * IOPCIBridge's own power management, and that is a well-known way to hang
     * a machine. So: a root port is refused unless the operator says
     * `pmcsrforce=1` explicitly. Mode 4 exists so the recovery can be tested
     * without touching this path at all.
     */
    const bool rootPort = mwIsRootPort(bridge);
    const UInt32 cls = bridge->configRead32(0x08) >> 8;   /* class+subclass */
    MWLOG("reset: PM bridge %s class=0x%06x rootport=%d pmcsrforce=%d",
          "upstream", (unsigned)cls, (int)rootPort, (int)fSoftc.pmcsrForce);
    if (rootPort && !fSoftc.pmcsrForce) {
        MWLOG("reset: refusing PMCSR D3 on a root port (would touch the platform, "
              "not just the card); pmcsrforce=1 overrides, resetmode=4 avoids it");
        return kIOReturnUnsupported;
    }

    const UInt32 scr3Before = (fSoftc.regs != NULL) ? hwRead(MW8897_SCRATCH_3)
                                                   : 0;
    const UInt32 bar2Before = fSoftc.dev->configRead32(kIOPCIConfigBaseAddress2);
    MWLOG("reset: PM cycle start (%s, scr3=0x%08x bar2=0x%08x)",
          includeDevice ? "device+bridge" : "bridge only", scr3Before, bar2Before);

    fSoftc.pmCycles++;
    /*
     * Quiesce first. Behind a bridge in D3 every BAR access returns all ones,
     * and leaving DMA enabled across a link-down is how a reset turns into a
     * machine-wide PCIe error instead of a recovery.
     */
    if (fSoftc.regs != NULL) {
        hwWrite(MW8897_HOST_INT_MASK, 0);
        hwWrite(MW8897_CPU_INT_EVENT, 0);
    }
    fSoftc.dev->setBusMasterEnable(false);
    fSoftc.dev->setMemoryEnable(false);
    IOSleep(20);

    bool ok = true;
    if (includeDevice)
        ok = mwSetPmState(fSoftc.dev, (UInt16)MW_PCI_PM_D3HOT, "wifi") && ok;
    ok = mwSetPmState(bridge, (UInt16)MW_PCI_PM_D3HOT, "bridge") && ok;
    IOSleep(100);
    ok = mwSetPmState(bridge, (UInt16)MW_PCI_PM_D0, "bridge") && ok;
    IOSleep(50);
    if (includeDevice) {
        ok = mwSetPmState(fSoftc.dev, (UInt16)MW_PCI_PM_D0, "wifi") && ok;
        IOSleep(50);
    }

    /* BAR2 has to decode again before anything reads the chip. */
    fSoftc.dev->setMemoryEnable(true);
    fSoftc.dev->setBusMasterEnable(true);
    IOSleep(20);
    const UInt32 bar2After = fSoftc.dev->configRead32(kIOPCIConfigBaseAddress2);
    if (bar2After != bar2Before) {
        MWLOG("reset: PM cycle moved BAR2 (0x%08x -> 0x%08x), restoring",
              bar2Before, bar2After);
        fSoftc.dev->configWrite32(kIOPCIConfigBaseAddress2, bar2Before);
        IOSleep(20);
    }
    if (fSoftc.bar2Map != NULL) {
        fSoftc.bar2Map->release();
        fSoftc.bar2Map = NULL;
        fSoftc.regs = NULL;
    }
    if (!hwBringUp(fSoftc.dev)) {
        MWLOG("reset: PM cycle BAR2 remap failed");
        return kIOReturnNoDevice;
    }

    UInt32 st = 0xFFFFFFFFu;
    for (UInt32 i = 0; i < 40; i++) {
        st = hwRead(MW8897_SCRATCH_3);
        if (st != 0xFFFFFFFFu)
            break;
        IOSleep(50);
    }
    MWLOG("reset: PM cycle done (scr3 before=0x%08x after=0x%08x, pm=%s)",
          scr3Before, st, ok ? "ok" : "partial");
    if (st == 0xFFFFFFFFu)
        return kIOReturnNoDevice;
    if (st == MW8897_FIRMWARE_READY) {
        MWLOG("reset: PM cycle left the firmware READY - the chip was not reset");
        return kIOReturnTimeout;
    }
    return kIOReturnSuccess;
}

/* ------------------------------------------------------------------ */
/* Recovery pipeline (2026-11-20): the upstream template, by name      */
/* ------------------------------------------------------------------ */

/*
 * Stage identifiers, named after the mwifiex functions they stand for. The
 * point is that a boot log can be read against drivers/net/wireless/marvell/
 * mwifiex without a translation table:
 *
 *   QUIESCE   mwifiex_uninit_sw()/down_dev()      stop the service thread
 *   STOP_FW   mwifiex_shutdown_sw()               deauth + HostCmd 0x00AA
 *   RESET     pci_try_reset_function() (+ Surface D3cold quirk)
 *   DOWNLOAD  mwifiex_reinit_sw()                 firmware + rings + HW spec
 *   DATA_PATH init_fw_port() / enable data path   MAC_CONTROL
 *   MLME      ieee80211_restart_hw()              scan + re-associate
 */
enum {
    MW_RST_STAGE_IDLE = 0,
    MW_RST_STAGE_QUIESCE,
    MW_RST_STAGE_STOP_FW,
    MW_RST_STAGE_RESET,
    MW_RST_STAGE_DOWNLOAD,
    MW_RST_STAGE_DATA_PATH,
    MW_RST_STAGE_MLME,
    MW_RST_STAGE_DONE,
    MW_RST_STAGE_FAILED
};

/*
 * Why a restart was started. Upstream has exactly three triggers
 * (cmdevt.c:935 command timeout, main.c:1042 TX timeout, init.c:51 wakeup
 * failure); ours are the data-path ladder it cannot see, plus those two.
 */
enum {
    MW_RST_TRIG_WATCHDOG = 0,   /* 30 s of "TX out, nothing in"   */
    MW_RST_TRIG_DATALOSS = 1,   /* second declared loss, same rxWr */
    MW_RST_TRIG_CMD_TIMEOUT = 2,/* unretired command at firmware deadline */
    MW_RST_TRIG_WAKE = 3,       /* firmware stopped answering wakeups */
    MW_RST_TRIG_OTHER = 4
};

/* Consecutive wakeup failures that mean the firmware is not coming back. */

static const char *
mwRstStageName(UInt32 s)
{
    switch (s) {
    case MW_RST_STAGE_QUIESCE:   return "quiesce";
    case MW_RST_STAGE_STOP_FW:   return "stop-fw";
    case MW_RST_STAGE_RESET:     return "reset";
    case MW_RST_STAGE_DOWNLOAD:  return "download";
    case MW_RST_STAGE_DATA_PATH: return "data-path";
    case MW_RST_STAGE_MLME:      return "mlme";
    case MW_RST_STAGE_DONE:      return "done";
    case MW_RST_STAGE_FAILED:    return "failed";
    default:                     return "idle";
    }
}

static const char *
mwRstTrigName(UInt32 t)
{
    switch (t) {
    case MW_RST_TRIG_DATALOSS:    return "data-loss";
    case MW_RST_TRIG_CMD_TIMEOUT: return "cmd-timeout";
    case MW_RST_TRIG_WAKE:        return "wake-fail";
    case MW_RST_TRIG_OTHER:       return "other";
    default:                      return "watchdog";
    }
}

void
Marvell8897::mwRestartStage(UInt32 stage, IOReturn rc)
{
    fSoftc.restartStage = stage;
    fSoftc.restartRc = (UInt32)rc;
    fSoftc.restartStageMs = (fSoftc.restartStartMs != 0)
        ? (UInt32)(mwAbsMs() - fSoftc.restartStartMs) : 0;
    /*
     * One line per stage. The pipeline is the only thing that can bring a
     * wedged chip back, so its trace is worth more than any other log line in
     * this driver - but it is also bounded: at most eight per attempt, at most
     * MW8897_MAX_RESTARTS attempts per boot.
     */
    MWLOG("restart: stage=%s rc=0x%08x t+%u ms (trigger=%s)",
          mwRstStageName(stage), (unsigned)rc,
          (unsigned)fSoftc.restartStageMs, mwRstTrigName(fSoftc.restartTrig));
    /*
     * Publish here, not only from mwPublishStatus(). The pipeline stops the
     * service thread - the only caller of mwPublishStatus - so a pipeline that
     * hangs (measured 2026-11-21 13:09: a hard freeze during the firmware
     * re-download) left no stage at all in ioreg, and the crash could not be
     * attributed to a step.
     */
    if (fSoftc.dev != NULL) {
        fSoftc.dev->setProperty("mw8897.restart.stage",
                                (unsigned long long)stage, 32);
        fSoftc.dev->setProperty("mw8897.restart.stage.name",
                                mwRstStageName(stage));
        fSoftc.dev->setProperty("mw8897.restart.stage.rc",
                                (unsigned long long)(UInt32)rc, 32);
        fSoftc.dev->setProperty("mw8897.restart.stage.ms",
                                (unsigned long long)fSoftc.restartStageMs, 32);
        fSoftc.dev->setProperty("mw8897.restart.trigger",
                                mwRstTrigName(fSoftc.restartTrig));
    }
}

/*
 * Start the pipeline on its own thread. Every trigger goes through here:
 * mwRadioRestart() waits for the service thread to exit and takes the chip
 * gate, so it can never run on the service thread itself.
 */
void
Marvell8897::mwStartRestart(UInt32 trig, const char *why)
{
    if (fSoftc.restartPending != 0)
        return;
    if (fSoftc.restarts >= MW8897_MAX_RESTARTS)
        return;
    if (fSoftc.restartEnabled == 0) {
        /* Detection stays on, recovery is opt-in (mw8897.restart=1). */
        return;
    }
    /*
     * resetmode=4 means "keep the link, do not touch the hardware, just
     * re-download the firmware". Measured 2026-11-21 13:09: with it armed, a
     * load-induced RX stall triggered the pipeline and the machine hard-froze
     * during that re-download; the same stall with restart=0 left the machine
     * alive and even tolerated two full capture passes. A mode that cannot
     * reset the chip must therefore never be selected automatically - it stays
     * reachable only by hand, with the owner present.
     */
    if (fSoftc.resetMode == 4) {
        MWLOG("restart: not scheduling (%s) - resetmode=4 cannot recover a dead "
              "chip and must not run unattended", (why != NULL) ? why : "?");
        return;
    }
    fSoftc.restartTrig = trig;
    fSoftc.restartPending = 1;
    MWLOG("restart: scheduling (%s, trigger=%s, attempt #%u)",
          (why != NULL) ? why : "?", mwRstTrigName(trig),
          (unsigned)fSoftc.restarts + 1);
    thread_t th = NULL;
    if (kernel_thread_start(&Marvell8897::hwRestartThreadEntry, this, &th)
            == KERN_SUCCESS && th != NULL) {
        thread_deallocate(th);
    } else {
        MWLOG("restart: kernel_thread_start failed");
        fSoftc.restartPending = 0;
    }
}

void
Marvell8897::mwRadioRestart()
{
    if (fSoftc.restarts >= MW8897_MAX_RESTARTS) {
        MWLOG("restart: already restarted %u times, giving up",
              (unsigned)fSoftc.restarts);
        fSoftc.restartPending = 0;
        return;
    }
    /*
     * Entry line. The stage lines that follow carry the per-step result; this
     * one names the trigger, because the same pipeline runs for all of them
     * and a wedged boot has to say which detector fired.
     */
    MWLOG("restart: pipeline start (trigger=%s, rx.wr=0x%x tx=%u, rx.frames=%u, "
          "cmd.timeouts=%u, attempt #%u)",
          mwRstTrigName(fSoftc.restartTrig), fSoftc.rxWr, (unsigned)fSoftc.txSent,
          (unsigned)fSoftc.rxFrames, (unsigned)fSoftc.cmdTimeouts,
          (unsigned)fSoftc.restarts + 1);
    mwTrace("radio restart");
    fSoftc.restartStartMs = mwAbsMs();
    fSoftc.restartStage = MW_RST_STAGE_IDLE;

    struct ieee80211com *ic = &fSoftc.ic;

    /*
     * The service thread polls the chip every millisecond, so it has to be out
     * of the way before the power state changes - but stopping it must not
     * touch the interface: if the reset fails the link is left exactly as it
     * was (port open, association intact) instead of degrading to closed.
     */
    if (!hwStopServiceThread()) {
        mwRestartStage(MW_RST_STAGE_FAILED, kIOReturnBusy);
        fSoftc.restartPending = 0;
        return;
    }
    mwRestartStage(MW_RST_STAGE_QUIESCE, kIOReturnSuccess);

    /*
     * The restart owns the chip from here to the end of the function: it
     * re-downloads firmware and reprograms every ring, so a join or refresh
     * that slipped in would corrupt the bring-up. Waits like a join does.
     */
    const UInt32 rgate = mwChipTake(&fSoftc, MW_GATE_RESTART,
                                    MW8897_JOIN_GATE_WAIT_MS, "restart");
    if (rgate == 0) {
        MWLOG("restart: chip gate unavailable, abandoning this attempt");
        mwRestartStage(MW_RST_STAGE_FAILED, kIOReturnBusy);
        fSoftc.restartPending = 0;
        hwStartServiceThread();
        return;
    }
    /*
     * A command-timeout trigger arrives with radioDegraded set, and hwRead()/
     * hwWrite() refuse to touch the chip while it is set - which would make
     * every reset method a no-op. Upstream has the same situation and simply
     * resets the card (pci_try_reset_function), so clear the flag for the
     * duration of the pipeline and put it back if the pipeline fails. With
     * resetmode=4 there is no hardware reset to justify this, so that
     * combination is left alone.
     */
    const bool wasDegraded = (fSoftc.radioDegraded != 0);
    if (wasDegraded && fSoftc.resetMode != 4) {
        fSoftc.radioDegraded = false;
        MWLOG("restart: radio was degraded (trigger=%s), clearing it for the reset",
              mwRstTrigName(fSoftc.restartTrig));
    }

    /*
     * Orderly stop first (2026-11-11): deauth -> HostCmd 0x00AA -> the reset
     * below -> firmware re-download, i.e. mwifiex_shutdown_sw() followed by
     * reset_prepare(). Opt-in through the tune key `fwshutdown`; off by
     * default, and defaults to on only for resetMode 3, the one rung that can
     * actually bring the chip back. See mwFwShutdown().
     */
    {
        const UInt32 shutOk0 = fSoftc.fwShutdowns;
        const UInt32 shutFail0 = fSoftc.fwShutdownFails;
        IOReturn stopRc = kIOReturnUnsupported;   /* fwshutdown=0: not attempted */
        mwFwShutdown("restart");
        if (fSoftc.fwShutdowns != shutOk0)
            stopRc = kIOReturnSuccess;
        else if (fSoftc.fwShutdownFails != shutFail0)
            stopRc = kIOReturnError;
        mwRestartStage(MW_RST_STAGE_STOP_FW, stopRc);
    }

    if (!mwQuiesceCommands()) {
        mwRestartStage(MW_RST_STAGE_FAILED, kIOReturnBusy);
        fSoftc.radioDegraded = wasDegraded;
        fSoftc.restartPending = 0;
        mwChipPut(&fSoftc, rgate);
        hwStartServiceThread();
        return;
    }
    /*
     * --- reset: the method is selected by resetmode (2026-11-11) ----------
     *
     * 1 (default) = the historical ladder: pulse CPU_INTR_RESET, then a
     * secondary bus reset. Both were measured to fail here, and the upstream
     * reason is now known: CPU_INTR_RESET (bit 3) is defined in mwifiex's
     * pcie.h and written by no code path at all, so it is not a reset
     * command; SBR resets bus logic without removing power, and mwifiex's
     * Surface Pro 4 quirk exists precisely because FLR-style resets are not
     * effective on this platform.
     * 2 = bridge PMCSR D3 -> D0 only: the single-variable probe that answers
     * whether the bridge transition alone moves the card.
     * 3 = device and bridge PMCSR D3 -> D0, i.e. upstream's ladder as far as
     * config space can take it, followed by the firmware re-download below.
     * 4 = NO hardware reset at all (2026-11-11): the 0x00AA FUNC_SHUTDOWN above
     * is the only stop, and the firmware is re-downloaded over the still-live
     * PCIe link. This is the safe rung: it never touches PMCSR, a bridge or a
     * bus, so it cannot move the platform's topology - and it is exactly the
     * question worth answering, because a firmware that halted itself on
     * command may be replaceable without cutting power (mwifiex's reinit_sw
     * does that after its reset; we are testing whether the reset is needed at
     * all). Requires `fwshutdown` on, which is the default for this mode.
     */
    IOReturn resetRc = kIOReturnError;
    const char *resetType = "cpu";
    if (fSoftc.flr) {
        resetType = "flr";
        resetRc = mwFlrReset() ? kIOReturnSuccess : kIOReturnError;
        fSoftc.cpuResetFails = 0;
    } else if (fSoftc.resetMode == 5) {
        resetType = "gpio rail";
        resetRc = mwGpioRailCycle() ? kIOReturnSuccess : kIOReturnError;
        /* The chip lost power: everything below is rebuilt from scratch. */
        fSoftc.cpuResetFails = 0;
    } else if (fSoftc.resetMode == 4) {
        resetType = "firmware only";
        resetRc = kIOReturnSuccess;
        MWLOG("restart: resetmode=4 - no hardware reset, relying on FUNC_SHUTDOWN "
              "and the firmware re-download");
    } else if (fSoftc.resetMode == 2 || fSoftc.resetMode == 3) {
        const bool withDev = (fSoftc.resetMode == 3);
        resetType = withDev ? "pm dev+bridge" : "pm bridge";
        resetRc = mwPmCycle(withDev);
    } else {
        if (fSoftc.cpuResetFails < MW8897_CPU_RESET_MAX_FAILS) {
            resetRc = mwPcieHardReset();
            if (resetRc != kIOReturnSuccess)
                fSoftc.cpuResetFails++;
        }
        if (resetRc != kIOReturnSuccess &&
            fSoftc.cpuResetFails >= MW8897_CPU_RESET_MAX_FAILS) {
            resetType = "sbr";
            resetRc = mwSbrReset();
        }
    }
    const bool resetOk = (resetRc == kIOReturnSuccess);
    MWLOG("restart: %s reset -> 0x%08x", resetType, resetRc);
    mwRestartStage(MW_RST_STAGE_RESET, resetRc);
    if (!resetOk) {
        mwResumeCommands(false);
        if (wasDegraded)
            fSoftc.radioDegraded = true;    /* the chip is still not answering */
        fSoftc.resetFails++;
        MWLOG("restart: power reset FAILED (#%u of %u), interface left as it was",
              (unsigned)fSoftc.resetFails, (unsigned)MW8897_RESET_MAX_FAILS);
        if (fSoftc.resetFails >= MW8897_RESET_MAX_FAILS) {
            fSoftc.restartEnabled = false;
            MWLOG("restart: %u consecutive reset failures, giving up for this boot",
                  (unsigned)fSoftc.resetFails);
        }
        hwStartServiceThread();
        fSoftc.restartPending = 0;
        mwChipPut(&fSoftc, rgate);
        mwPublishStatus();
        return;
    }
    /*
     * Single recovery entry point: transport, then the firmware cookie,
     * then a full cold init or the "firmware alive" path.  This replaces
     * the old local reset of rx/tx phases, which was wrong for the
     * resetmode=4 case (FUNC_SHUTDOWN but no power cycle).
     */
    const bool ok = mwRecover(MW_REC_T_RESTART);
    MWLOG("restart: recover=%s state=%s", ok ? "ok" : "FAILED",
          mwRecName(fSoftc.recoveryState));
    mwRestartStage(MW_RST_STAGE_DOWNLOAD,
                   ok ? kIOReturnSuccess : kIOReturnNoDevice);
    if (!ok) {
        if (wasDegraded)
            fSoftc.radioDegraded = true;
        /*
         * The chip did not come back. Leave net80211 exactly where it was -
         * the association and the port stay as they were instead of degrading
         * to "closed" - and count this as a failed attempt so three of them
         * in a row stop the recovery for the rest of the boot.
         */
        fSoftc.resetFails++;
        if (fSoftc.resetFails >= MW8897_RESET_MAX_FAILS) {
            fSoftc.restartEnabled = false;
            MWLOG("restart: %u attempts failed, giving up for this boot",
                  (unsigned)fSoftc.resetFails);
        }
        hwStartServiceThread();
        /*
         * Restart the 30 s window, otherwise the watchdog fires again on the
         * next service tick (measured 2026-11-01 01:5x: three attempts within
         * two seconds, which can never succeed).
         */
        fSoftc.rxProgressMs = fSoftc.msNow;
        fSoftc.rxDeadS = 0;
        fSoftc.restartPending = 0;
        mwChipPut(&fSoftc, rgate);
        mwPublishStatus();
        return;
    }
    fSoftc.resetFails = 0;
    fSoftc.cpuResetFails = 0;
    fSoftc.wakeFails = 0;       /* the wake trigger is irrelevant now */
    fSoftc.restarts++;

    /* --- the chip is back: rebuild the link ------------------------------- */
    mwRestartStage(MW_RST_STAGE_DATA_PATH, kIOReturnSuccess);
    mwRestartStage(MW_RST_STAGE_MLME,
                   (fSoftc.scanAps != 0) ? kIOReturnSuccess
                                         : kIOReturnNoResources);
    MWLOG("restart: bring-up done (rx.wr=0x%x state=%s aps=%u)",
          fSoftc.rxWr, mwRecName(fSoftc.recoveryState), fSoftc.scanAps);

    fSoftc.scanDone = true;
    hwStartServiceThread();
    if (ok && ic->ic_des_esslen > 0)
        hwStartJoinThread();

    fSoftc.rxProgressMs = fSoftc.msNow;
    fSoftc.rxDeadS = 0;
    fSoftc.restartPending = 0;
    mwRestartStage(MW_RST_STAGE_DONE, ok ? kIOReturnSuccess : kIOReturnError);
    mwChipPut(&fSoftc, rgate);
    mwPublishStatus();
}

void
Marvell8897::hwRestartThreadEntry(void *param, wait_result_t code)
{
    (void)code;
    Marvell8897 *self = (Marvell8897 *)param;
    if (self)
        self->mwRadioRestart();
}

// Reuse OC38's bounded worker wait for each startup dependency.
enum { MwBootPasses = 1200, MwBootInterval = 50 };

void
Marvell8897::hwScanTask()
{
    // OpenCore can start before BSD and the data volume. The interface
    // cannot be the readiness condition: it needs GET_HW_SPEC first.
    bool ready = false;
    for (unsigned i = 0; i < MwBootPasses && !fSoftc.scanStop; ++i) {
        IOService *resources = IOService::getResourceService();
        if (resources && resources->getProperty("IOBSD")) {
            vnode_t dir = NULL;
            if (!vnode_lookup("/Library/Preferences", 0, &dir, vfs_context_current())) {
                vnode_put(dir);
                ready = true;
                break;
            }
        }
        IOSleep(MwBootInterval);
        fSoftc.bootIfWaitMs += MwBootInterval;
    }
    if (!ready || fSoftc.scanStop) {
        MWLOG("radio-thread: BSD or preferences volume unavailable");
        fSoftc.scanDone = true;
        return;
    }
    /*
     * ENTIRE radio bring-up lives here, not in attach(). Reason, measured twice
     * (2026-10-28 23:43 and 23:57): anything that blocks on the chip while the
     * kext-loading thread is waiting hangs the boot. Off-loading everything
     * means the worst case is a stuck thread plus a log line - the machine still
     * boots, the interface still appears, SSH survives.
     *
     * Order is P3's runBringUp, not a re-invention:
     *   fw -> ready -> rings/DESC_DETAILS -> GET_HW_SPEC -> FUNC_INIT ->
     *   MAC_ADDRESS -> RECONF_TX_BUFF -> MAC_CONTROL -> scan.
     */
    /*
     * Boot bring-up is not abortable and not stealable: it owns the chip from
     * firmware download to the first scan. It takes the gate without waiting
     * because it is the first user, and the watchdog exemption is implicit -
     * a holder that long would mean the chip is gone, and stealing the gate
     * from a live bring-up would put two threads inside the rings.
     */
    const UInt32 gate = mwChipTake(&fSoftc, MW_GATE_BOOT, 0, "boot");
    if (gate == 0) {
        MWLOG("radio-thread: chip gate busy at bring-up, staying off the air");
        fSoftc.scanDone = true;
        return;
    }
    if (!hwRadioBringUp() || fSoftc.scanStop) {
        MWLOG("radio-thread: bring-up failed, staying off the air");
        fSoftc.scanDone = true;
        mwChipPut(&fSoftc, gate);
        return;
    }
    /*
     * Drain between steps, as P3's poll thread does continuously
     * (Marvell8897.cpp:1262-1266: pollRx, pollEvents, drainTx, updateLink every
     * tick). A command path that never acknowledges the event ring leaves the
     * firmware waiting, and that is exactly the state we must not enter.
     */
    mwServicePcie();
    if (!hwEnableDataPath()) {
        MWLOG("radio-thread: data path not enabled, skipping scan");
        mwServicePcie();
        fSoftc.scanDone = true;
        mwChipPut(&fSoftc, gate);
        return;
    }
    mwServicePcie();

    mwServicePcie();
    bool ok = hwScan();
    MWLOG("radio-thread: scan=%s aps=%u", ok ? "ok" : "none/empty", fSoftc.scanAps);

    /* Drain only when the scan actually answered: poking the rings while an
     * abandoned command is in flight is what the C1a boot hang did. */
    if (ok && !fSoftc.radioDegraded) {
        for (int i = 0; i < 20 && !fSoftc.scanStop; i++) {
            IOSleep(50);
            if (fSoftc.radioDegraded)
                break;
            mwServicePcie();
            /*
             * Deliberately NOT hwPollRx() here any more.
             *
             * Frame delivery ends in if_input(), which runs on itl80211's global
             * command gate. During boot the IO80211 subsystem is still bringing
             * itself up while holding that gate; doing delivery from this thread
             * is what hung the machine at "Creating all peerManager reporters"
             * on 2026-10-29 19:51. The service thread starts a few lines below
             * and does the same work from its own context, so nothing is lost.
             */
        }
    }
    MWLOG("radio-thread: summary events=%u rxFrames=%u aps=%u degraded=%d",
          fSoftc.evtCount, fSoftc.rxFrames, fSoftc.scanAps,
          fSoftc.radioDegraded ? 1 : 0);
    fSoftc.scanDone = true;
    /*
     * C3b: hand the rings to the service thread. Started even when the scan
     * failed - the loop checks radioUp/radioDegraded itself, and the previous
     * code left the RX ring with no consumer at all once this thread exited,
     * which is why no frame was ever delivered to net80211.
     */
    hwStartServiceThread();
    if (fSoftc.flrTest && !fSoftc.flrTestDone) {
        fSoftc.flrTestDone = 1;
        if (fSoftc.restartEnabled) {
            MWLOG("flr: scheduling one-shot FLR test");
            mwStartRestart(MW_RST_TRIG_OTHER, "flr test");
        } else {
            MWLOG("flr: flr_test ignored (restart=0; set restart=1)");
        }
    }
    /* Release last: everything above touches the rings. */
    mwChipPut(&fSoftc, gate);
}

bool
Marvell8897::hwStartScanThread()
{
    if (fSoftc.scanThread != NULL)
        return true;
    fSoftc.scanStop = false;
    fSoftc.scanExited = false;
    fSoftc.scanDone = false;
    fSoftc.radioDegraded = false;
    /*
     * P3's ring initialisation (Marvell8897.cpp:778-779): the event read
     * pointer starts at 0x80, not 0, because the ring index carries a phase bit
     * that the firmware flips when it wraps. Starting at 0 makes
     * hwPollEventsOwned()'s phase comparison report "no events" forever, so the
     * firmware never gets an event-ring acknowledgement - which is a plausible
     * cause of the abnormal firmware path seen on 2026-10-28 23:57.
     */
    fSoftc.evtRd = 0x80;
    /*
     * Same idea for the RX read pointer, straight from mwifiex
     * (pcie.c:1061/1112 `card->rxbd_rdptr = 0 | reg->rx_rollover_ind`): the
     * 8897 encoding is index in bits 0..9 plus a wrap marker in bit 10, and the
     * host starts with the marker SET so an empty ring ("same index, different
     * marker") is not mistaken for a full one.
     */
    fSoftc.rxRd  = MW8897_RX_WRAP_BIT;
    /*
     * C3a: the TX write pointer is the packed mwifiex value, not a slot index
     * (P3 fTxWr = 0, TxRingArith.h). The submission credit is renewed here, at
     * the same point the ring pointers are, so a re-attach gets a fresh one.
     * txRd starts at 0 because that is what the firmware reports for an empty
     * TX ring before it consumes anything (mwifiex txbd_rdptr = 0).
     */
    fSoftc.txWr        = 0;
    fSoftc.txRd        = 0;
    fSoftc.txBatchOpen = false;
    fSoftc.txStalled   = false;
    fSoftc.txPending   = 0;
    fSoftc.txStallTicks = 0;
    fSoftc.txBudget    = MW8897_TX_BUDGET;
    fSoftc.eapolBudget = MW8897_EAPOL_BUDGET;

    thread_t th = NULL;
    retain();
    getController()->retain();
    kern_return_t kr = kernel_thread_start(&Marvell8897::hwScanThreadEntry, this, &th);
    if (kr != KERN_SUCCESS || th == NULL) {
        getController()->release();
        release();
        MWLOG("radio-thread: kernel_thread_start failed 0x%x", kr);
        fSoftc.scanDone = true;
        return false;
    }
    fSoftc.scanThread = th;
    MWLOG("radio-thread: started (evtRd=0x80, rxRd=0x400)");
    return true;
}

/* ------------------------------------------------------------------ */
/* stage C3b: runtime RX service thread                               */
/* ------------------------------------------------------------------ */

void
Marvell8897::hwServiceThreadEntry(void *param, wait_result_t code)
{
    (void)code;
    Marvell8897 *self = (Marvell8897 *)param;
    if (self)
        self->hwServiceLoop();
}

bool
Marvell8897::mwDataAllowed()
{
    return fSoftc.radioUp && !fSoftc.radioDegraded && !fSoftc.resumeReinit &&
        !fSoftc.serviceStop && !fSoftc.restartPending && !fSoftc.linkLostPending &&
        !fSoftc.commands.stopped && !fSoftc.commands.fenced &&
        fSoftc.psState != MW_PS_SLEEP_CONFIRM && fSoftc.psState != MW_PS_WAKE_PENDING &&
        fSoftc.psState != MW_PS_RECOVERY_REQUIRED && !mwEnterpriseBlocked() && fSoftc.sta.dataAllowed();
}

bool
Marvell8897::mwSleepAllowed()
{
    return !mwEnterpriseBlocked() && !fSoftc.joinPending && !fSoftc.assocPending && !fSoftc.addbaPending &&
        !fSoftc.linkLostPending && !fSoftc.hsActPending && !fSoftc.chipGate &&
        fSoftc.sta.sleepAllowed(mwCommandBusy(), fSoftc.irq.pending() != 0, fSoftc.txPending != 0,
            fSoftc.refreshWanted || fSoftc.scanWanted || fSoftc.refreshPending ||
            (fSoftc.ic.ic_flags & IEEE80211_F_BGSCAN));
}

// main.c:248-478. One worker owns normal command dispatch, events, power
// and queue selection. Drop every transport lock before entering the stack.
UInt32
Marvell8897::mwMainProcess()
{
    if (!fSoftc.radioUp || fSoftc.radioDegraded || fSoftc.resumeReinit ||
        fSoftc.commands.stopped || fSoftc.serviceStop || fSoftc.restartPending) return 0;
    UInt32 drained = 0;
    const UInt32 nobuf = fSoftc.rxNoBuf;
    for (unsigned round = 0; round < MW8897_RX_ROUNDS; ++round) {
        mwServicePcie();
        if (fSoftc.resumeReinit || fSoftc.commands.stopped || fSoftc.serviceStop ||
            fSoftc.linkLostPending || fSoftc.radioDegraded) break;
        const UInt32 n = hwPollRx();
        drained += n;
        if (mwEnterpriseActive()) mwServiceEnterprise();
        mwRunTx();
        if (fSoftc.rxNoBuf != nobuf || n < MW8897_MAX_TXRX_BD) break;
    }
    if (fSoftc.resumeReinit || fSoftc.commands.stopped || fSoftc.serviceStop ||
        fSoftc.radioDegraded || fSoftc.restartPending) return drained;
    if (fSoftc.linkLostPending) {
        if (!fSoftc.cmdInFlight) mwHandleLinkLost();
        return drained;
    }
    const UInt32 retire = __atomic_load_n(&fSoftc.retireEpoch, __ATOMIC_ACQUIRE);
    if (retire && !fSoftc.cmdInFlight && !fSoftc.commands.fenced) {
        const UInt32 gate = mwChipTake(&fSoftc, MW_GATE_ASSOC, 0, "cancel-assoc");
        if (gate) {
            UInt32 expected = retire;
            if (__atomic_compare_exchange_n(&fSoftc.retireEpoch, &expected, 0u, false,
                                             __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE) &&
                fSoftc.sta.active(retire) && fSoftc.assocAid) {
                mwWpaSetPort(false);
                if (mwDeauthCurrent()) ++fSoftc.retireCount;
                else ++fSoftc.retireErrors;
            }
            mwChipPut(&fSoftc, gate);
        }
    }
    if (!fSoftc.sta.closing && fSoftc.sta.rxEpoch == fSoftc.sta.session())
        mwRxReorService();
    // New commands, link changes and pending STA events outrank scanning
    // and sleep confirmation. Do not wait on a chip gate owned by a caller.
    if (mwCommandBusy()) return drained;
    if (fSoftc.sta.controlPending()) mwStaService();
    if (fSoftc.addbaPending && fSoftc.assocAid && !fSoftc.cmdInFlight &&
        !fSoftc.resumeReinit && !fSoftc.linkLostPending) mwHandleAddba();
    if (fSoftc.txBaOn && fSoftc.txHt && fSoftc.assocAid && !fSoftc.cmdInFlight &&
        !fSoftc.sta.ba.pending && !fSoftc.txBaDead && !fSoftc.resumeReinit && !fSoftc.linkLostPending &&
        !fSoftc.chipGate && !fSoftc.bgScanActive && !fSoftc.extScanRunning &&
        !fSoftc.joinPending && !fSoftc.assocPending && !fSoftc.addbaPending) {
        const UInt32 want = mwTxBaCandidates(fSoftc.sta.ba.seen, fSoftc.sta.ba.done,
                                              fSoftc.sta.ba.unavailable(mwAbsMs()));
        UInt8 victim;
        const UInt32 admitted = want & fSoftc.sta.ba.admitted;
        const UInt8 next = mwBaPlan(fSoftc.txWmm, admitted ? admitted : want, fSoftc.sta.ba.live,
                                    fSoftc.sta.streamLimit(), victim);
        if (next < 8) {
            const UInt32 token = mwChipTake(&fSoftc, MW_GATE_TXBA, 0, "txba");
            if (token) {
                MwBaSession &ba = fSoftc.sta.ba;
                if (victim == 8) mwSendTxAddba(next);
                else if (ba.failed & (1u << (victim + 8))) {
                    // Old stream still owns capacity. Keep the candidate
                    // eligible when a peer DELBA frees that capacity.
                    ++ba.conflicts;
                    ba.retryAfter[next] = mwAbsMs() + 2000;
                } else {
                    ba.replacement[victim] = next;
                    ba.replacing |= 1u << victim;
                    ba.request(victim, true);
                }
                mwChipPut(&fSoftc, token);
            }
        }
    }
    // Observe this tick's RX before acting on the previous timestamp.
    if (!fSoftc.linkLostPending && !fSoftc.resumeReinit && !mwCommandBusy()) {
        mwScheduleScan();
        mwPsTick();
    }
    return drained;
}

/*
 * Drain the RX and event rings for the lifetime of the driver.
 *
 * Why a thread and not an IOTimerEventSource: the collected frame goes through
 * ieee80211_input() -> if_input() -> DLIL, which may sleep, and the workloop
 * must never be blocked on that. iwn runs its RX in thread context too.
 *
 * Each pass is bounded to 32 RX descriptors. Every iteration yields via
 * IOSleep or a private timed sleep, including under sustained traffic.
 */
void
Marvell8897::hwServiceLoop()
{
    MWLOG("service: thread started (tick=%u ms)", (unsigned)MW8897_RX_TICK_MS);
    fSoftc.serviceStartMs = mwAbsMs();

    while (!fSoftc.serviceStop) {
        const UInt32 submitted = fSoftc.txSent;
        const UInt32 drained = mwMainProcess();
        const bool bulkRx = drained >= 2;
        fSoftc.rxIdleTicks = drained ? 0 : fSoftc.rxIdleTicks + 1;
        if (fSoftc.radioUp && !fSoftc.radioDegraded && !fSoftc.cmdInFlight) {
            /*
             * Periodic healthy-state probe (mw8897.frzprobe=<ms>, 2026-11-10).
             *
             * Every freeze snapshot was taken on a link that had already
             * stalled and showed both pointer registers bit-equal; a healthy
             * sample proved that equality is simply the drained state, so the
             * pointer face cannot diagnose the wedge at all.
             *
             * What is left is time itself: the freeze arrives after ~100 s with
             * aggregation and after ~45 min without it, which looks like
             * something accumulating inside the firmware. This probe now repeats
             * every <ms> (up to the snapshot ring's 8 slots per boot) so the
             * register set can be read as a time series - 0xCF8 in particular,
             * which differs in every snapshot (0x007B0072 healthy vs
             * 0x00AB00A5 / 0x00CC0093 / 0x005100DD frozen), while 0xCFC stays
             * constant. A monotonic drift there would be the first host-visible
             * sign of what runs out.
             *
             * Only fires once frames have actually arrived, and the first one has
             * an overdue fallback so a link that never associates still yields a
             * sample.
             */
            if (fSoftc.frzProbeMs != 0 && fSoftc.frzProbeN < 8 &&
                !fSoftc.resumeReinit &&
                fSoftc.serviceStartMs != 0) {
                if (fSoftc.frzProbeNextMs == 0)
                    fSoftc.frzProbeNextMs = fSoftc.serviceStartMs +
                                            (UInt64)fSoftc.frzProbeMs;
                const UInt64 nowMs = mwAbsMs();
                if (nowMs >= fSoftc.frzProbeNextMs) {
                    const bool moving = fSoftc.assocAid != 0 && fSoftc.rxFrames > 0;
                    const bool overdue = fSoftc.frzProbeN == 0 &&
                        nowMs >= fSoftc.serviceStartMs +
                                  (UInt64)fSoftc.frzProbeMs * 3u;
                    if (moving || overdue) {
                        fSoftc.frzProbeN++;
                        fSoftc.frzProbeNextMs = nowMs +
                                                (UInt64)fSoftc.frzProbeMs;
                        mwFreezeCapture(moving ? "probe (healthy, moving data)"
                                               : "probe (timeout, no traffic)");
                    }
                }
            }
            /*
             * fwdumptest=<ms>: run the firmware dump once on a HEALTHY chip, N ms
             * after the service thread starts. The point is to prove the protocol
             * plumbing (byte window, handshake, publishing, file) before it is
             * needed on a wedged chip, where a mistake would be indistinguishable
             * from the wedge itself.
             */
            if (fSoftc.fwDumpTestMs != 0 && !fSoftc.fwDumpTestDone &&
                !fSoftc.resumeReinit &&
                fSoftc.serviceStartMs != 0 &&
                mwAbsMs() - fSoftc.serviceStartMs >= (UInt64)fSoftc.fwDumpTestMs) {
                fSoftc.fwDumpTestDone = true;
                mwFwDumpCapture("fwdumptest (healthy)");
            }
            /*
             * memprobetest=<ms>: run the 0x0086 probe once on a HEALTHY chip.
             *
             * Same reasoning as fwdumptest: prove the command, the payload and
             * the address table while everything still works, so that a wedged
             * capture cannot be mistaken for a broken probe. Healthy, [0] must
             * read 0xE59FF01C (the vector instruction 1c f0 9f e5).
             */
            if (fSoftc.memProbeTestMs != 0 && !fSoftc.memProbeTestDone &&
                !fSoftc.resumeReinit &&
                fSoftc.serviceStartMs != 0 &&
                mwAbsMs() - fSoftc.serviceStartMs >=
                    (UInt64)fSoftc.memProbeTestMs) {
                fSoftc.memProbeTestDone = true;
                mwMemProbe("memprobetest (healthy)", true);
            }
            /*
             * frzstall=<s>: the capture trigger that does not depend on traffic.
             *
             * The production rungs all need submissions to notice a dead link,
             * and a wedged RX also stops TX (the stack has nothing to send once
             * nothing is acked), so the wedge can sit there with
             * link.datalost=0 and never be captured - measured 2026-11-10 22:14,
             * rx.frames and tx.sent both pinned while datalost stayed 0.
             *
             * "RX has not advanced for N seconds, and this link has carried
             * frames before" is the honest diagnostic condition. Twice per boot,
             * so a transient stall is not multiplied into a pile of dumps.
             */
            if (fSoftc.frzStallSec != 0 && fSoftc.frzStallN < 2 &&
                !fSoftc.resumeReinit &&
                fSoftc.assocAid != 0 && fSoftc.rxFrames > 0 &&
                fSoftc.rxProgressAbsMs != 0) {
                const UInt64 stalledFor = mwAbsMs() - fSoftc.rxProgressAbsMs;
                if (fSoftc.frzStallNextMs == 0 &&
                    stalledFor >= (UInt64)fSoftc.frzStallSec * 1000u)
                    fSoftc.frzStallNextMs = mwAbsMs();
                /*
                 * Spaced, not back-to-back: two captures in the same tick say
                 * nothing about whether a wedged firmware hands out a stable
                 * image. Taking them N seconds apart does - identical bytes
                 * would mean the read is a real snapshot of stuck memory.
                 */
                if (fSoftc.frzStallNextMs != 0 && mwAbsMs() >= fSoftc.frzStallNextMs) {
                    fSoftc.frzStallN++;
                    fSoftc.frzStallNextMs = mwAbsMs() +
                                            (UInt64)fSoftc.frzStallSec * 1000u;
                    MWLOG("rx: no progress for %u s - diagnostic capture #%u",
                          (unsigned)(stalledFor / 1000u),
                          (unsigned)fSoftc.frzStallN);
                    mwFreezeCapture("RX stalled (diagnostic)");
                }
            }
            /*
             * Deferred resume re-init (see hwResumeInit).
             *
             * Upstream mwifiex_reinit_sw(): firmware -> PCIE_DESC_DETAILS ->
             * GET_HW_SPEC -> MAC_CONTROL. hwRadioBringUp() is that whole
             * sequence (the restart pipeline already uses it); the old wake
             * path stopped after hwEnableDataPath(), so a re-downloaded
             * firmware never received the ring base addresses. The first
             * scan/assoc then made it DMA into a zero ring base and the
             * machine hard-froze at "connecting to AP" (2026-11-22 23:21).
             *
             * The gate keeps the join/assoc/scan/refresh/probe threads off the
             * chip; resumeInitActive lets this thread's own HostCmds through
             * the resumeReinit guard. Everything else stays blocked.
             */
            if (fSoftc.resumeReinit &&
                ((UInt32)mwAbsMs() - fSoftc.resumeAtMs) > 5000u) {
                const UInt32 rgate = mwChipTake(&fSoftc, MW_GATE_BOOT, 2000,
                                                "resume");
                if (rgate == 0) {
                    MWLOG("pm: resume init waiting for the chip gate (held by %s)",
                          mwGateName(fSoftc.gateOwner));
                } else {
                    fSoftc.resumeInitActive = 1;
                    MWLOG("pm: resume init on the service thread (attempt %u)",
                          (unsigned)fSoftc.resumeTries + 1u);
                    /*
                     * One recovery entry point: transport (BAR restore,
                     * memory/bus master), firmware cookie, then either the
                     * alive path (no re-download, no phase reset) or the full
                     * cold path (fw + rings + HW spec + MAC_CONTROL + scan).
                     */
                    const bool ok = mwRecover(MW_REC_T_RESUME);
                    fSoftc.resumeInitActive = 0;
                    if (ok) {
                        hwWrite(MW8897_HOST_INT_MASK, MW8897_HOST_INTR_MASK);
                        fSoftc.resumeReinit = 0;
                        MWLOG("pm: re-init done, state=%s aps=%u",
                              mwRecName(fSoftc.recoveryState), fSoftc.scanAps);
                    } else if (++fSoftc.resumeTries >= 3u) {
                        /*
                         * Never hand a half-initialised firmware to the
                         * association path: keep the radio down for this boot.
                         */
                        fSoftc.resumeReinit = 0;
                        fSoftc.radioDegraded = true;
                        fSoftc.scanDone = true;
                        fSoftc.joinPending = 0;
                        fSoftc.assocPending = 0;
                        ieee80211_set_link_state(&fSoftc.ic, LINK_STATE_DOWN);
                        hwWrite(MW8897_HOST_INT_MASK, MW8897_HOST_INTR_MASK);
                        MWLOG("pm: resume re-init gave up after 3 attempts - "
                              "radio left down");
                    } else {
                        MWLOG("pm: resume re-init failed, retrying next tick");
                    }
                    mwChipPut(&fSoftc, rgate);
                }
            }
            MwSta &sta = fSoftc.sta;
            if (!fSoftc.assocAid || !fSoftc.enabled || fSoftc.resumeReinit ||
                fSoftc.linkLostPending || sta.closing || sta.paused || sta.scan ||
                fSoftc.joinPending || fSoftc.assocPending || mwEnterpriseBlocked()) {
                sta.baWatch.reset();
                sta.linkWatch.reset();
                sta.progressFault = 0;
            } else {
                const UInt64 now = mwAbsMs();
                const bool tx = fSoftc.txWr != fSoftc.txRd;
                const bool rx = (fSoftc.rxWr ^ fSoftc.rxRd) != MW8897_RX_WRAP_BIT;
                sta.progressFault = sta.linkWatch.observe(now, fSoftc.txRd, fSoftc.txReclaims,
                    tx, fSoftc.rxRd, fSoftc.rxFrames, rx, MW8897_TXBA_KILL_MS);
                const UInt32 fault = sta.baWatch.observe(now, fSoftc.txRd, fSoftc.txReclaims,
                    tx, fSoftc.rxRd, fSoftc.rxFrames, rx, MW8897_TXBA_KILL_MS);
                // A stuck RX consumer belongs to PCIe recovery, not TX BA.
                const UInt32 affected = sta.ba.live & ~sta.ba.guarded &
                    (fault == 1 ? 0xffu : fault == 3 ? sta.baWatch.tids : 0u);
                if (affected && !fSoftc.cmdInFlight && !fSoftc.chipGate) {
                    sta.baFault = fault;
                    sta.baAffected = affected;
                    sta.ba.guarded |= affected;
                    sta.ba.blocked |= affected;
                    ++fSoftc.txBaKills;
                    for (UInt8 t = 0; t < 8; ++t)
                        if (affected & (1u << t)) sta.ba.request(t, true);
                    sta.baWatch.reset();
                    mwTrace("txba recovery queued");
                    mwFreezeCapture("TX BA progress timeout");
                }
            }
        }
        /*
         * S_RUN without an association (2026-11-08 00:35).
         *
         * The stalled-handshake handler deauthenticates on purpose so the join
         * can retry, but net80211 only enters the join path from S_SCAN. When
         * that deauthenticate is self-initiated the firmware sends no link-loss
         * event, nothing moves the state machine back to S_SCAN, and the machine
         * ends up "running" with assocAid=0, port.open=0 and no address - with
         * airportd showing no network and no retry (measured 00:35 on the first
         * boot with the data-path watchdog: the watchdog rebuilt the link, the
         * AP sent no msg1, the stall handler deauthed at t=106 s, and nothing
         * happened again).
         *
         * Restarting the join from here is exactly what mwHandleLinkLost() does
         * for a firmware-declared loss: drop to S_SCAN and let the join thread
         * run. Bounded per boot, and skipped whenever anything is already in
         * flight, so the normal switch path (airportd drives S_SCAN itself) is
         * untouched.
         */
        {
            /*
             * Two states, one recovery (2026-11-08 20:44).
             *
             * S_RUN without an association is the stalled-handshake aftermath.
             * S_SCAN with nothing pending is the aftermath of the re-join hold:
             * measured the same evening, the loop breaker paused the re-join for
             * 120 s as designed, the pause expired - and nothing ever tried
             * again, because hwStartJoinThread() had already refused once and the
             * only caller was the state transition that had already happened.
             * The machine sat in S_SCAN with no association until a reboot.
             *
             * The hold itself is respected: while it is armed this block does not
             * even try, so the 120 s pause cannot turn into a 8 s poll of a
             * thread that keeps refusing.
             */
            const UInt64 nows2 = mwAbsMs();
            const bool idleState = (fSoftc.ic.ic_state == IEEE80211_S_RUN ||
                                    fSoftc.ic.ic_state == IEEE80211_S_SCAN);
            const bool holdClear = (fSoftc.joinHoldUntil == 0) ||
                                   (nows2 >= fSoftc.joinHoldUntil);
            if (fSoftc.enabled && !fSoftc.radioDegraded && !fSoftc.cmdInFlight &&
                fSoftc.assocAid == 0 && !fSoftc.joinPending &&
                fSoftc.ic.ic_des_esslen && (!fSoftc.expiredJoin ||
                fSoftc.expiredJoin != fSoftc.joinGeneration) &&
                !fSoftc.assocPending && idleState && holdClear &&
                fSoftc.noAssocRetries < MW8897_NOASSOC_MAX) {
                if (fSoftc.noAssocSinceMs == 0) {
                    fSoftc.noAssocSinceMs = nows2;
                } else if (nows2 >= fSoftc.noAssocSinceMs &&
                           (nows2 - fSoftc.noAssocSinceMs) >= MW8897_NOASSOC_MS) {
                    fSoftc.noAssocSinceMs = nows2;
                    fSoftc.noAssocRetries++;
                    MWLOG("link: no association for %u ms in state %d - restarting "
                          "the join (#%u/%u)", (unsigned)MW8897_NOASSOC_MS,
                          (int)fSoftc.ic.ic_state,
                          (unsigned)fSoftc.noAssocRetries,
                          (unsigned)MW8897_NOASSOC_MAX);
                    mwTrace("no-assoc rejoin");
                    if (fSoftc.ic.ic_state != IEEE80211_S_SCAN)
                        ieee80211_new_state(&fSoftc.ic, IEEE80211_S_SCAN, -1);
                    if (!hwStartJoinThread())
                        MWLOG("link: join thread refused to start");
                }
            } else if (fSoftc.assocAid != 0 || !idleState) {
                fSoftc.noAssocSinceMs = 0;
            }
        }
        // Counter publication and traffic budgets must not depend on
        // how often a busy RX thread wakes.
        const UInt64 serviceNow = mwAbsMs();
        if (serviceNow >= fSoftc.creditNextMs) {
            fSoftc.creditNextMs = serviceNow + 1000;
            fSoftc.txBudget = MW8897_TX_BUDGET;
            /*
             * Refill the EAPOL allowance on the same tick.
             *
             * It used to be set once at bring-up and only ever decremented, so
             * the 64th EAPOL frame of a boot was the last one the link could
             * ever send - msg2/msg4 for roughly 30 handshakes, after which every
             * reconnection associated, answered nothing, and closed the port
             * until a reboot (the exact "it worked this morning" shape). The cap
             * still bounds the write burst; it just no longer expires.
             */
            if (fSoftc.eapolBudget < MW8897_EAPOL_BUDGET)
                fSoftc.eapolBudget = MW8897_EAPOL_BUDGET;
        }
        mwLinkService();
        /*
         * Chunked ITCM scan (memscan=1): one chunk per tick while the link is
         * quiet. Outside the RSSI block on purpose - its pacing is the absolute
         * clock, not the poll interval.
         */
        mwMemScanTick();
        /*
         * PSM probe: one host-memory read per tick, no device access.
         *
         * The COOKIE is what the firmware writes when it dozes; anything other
         * than FW_AWAKE_COOKIE means "asleep right now". Two counters, because
         * the ratio is the answer: a link that is asleep for most ticks cannot
         * carry a bulk transfer however good the PHY negotiation was, and it
         * explains high RTT. Diagnostic only - nothing here changes state.
         */
        if (fSoftc.sleepCookie != NULL && fSoftc.assocAid != 0) {
            if (mwFwAsleep()) {
                fSoftc.psAsleepTicks++;
                if (fSoftc.psAsleepTicks == 1 && fSoftc.psAsleepLogs < 4) {
                    fSoftc.psAsleepLogs++;
                    MWLOG("psm: firmware reported asleep (cookie=0x%08x); "
                          "sampling per tick from now on",
                          fSoftc.sleepCookie
                            ? *(volatile UInt32 *)fSoftc.sleepCookie->getBytesNoCopy()
                            : 0);
                }
            } else {
                fSoftc.psAwakeTicks++;
            }
        }
        /*
         * Stalled 4-way handshake.
         *
         * When the AP never sends msg3 the port stays shut, and this driver used
         * to keep that association indefinitely: the UI said "connected", the
         * interface had no address, and nothing ever retried - measured
         * 2026-11-05 (assoc.status=0, wpa.msg1=2, wpa.msg3=0, port.open=0), which
         * is what "now no AP connects at all" looks like from the outside.
         *
         * Once a WPA handshake has been stuck for MW8897_WPA_STALL_MS, drop the
         * association ourselves so the join/scan cycle (and airportd) can move
         * on. Bounded to three episodes per association, and only when no
         * command is in flight and the chip gate is free.
         */
        if (fSoftc.assocAid != 0 && fSoftc.assocDoneMs != 0 &&
            !fSoftc.cmdInFlight && mwWpaActive() && !mwEnterpriseActive() &&
            fSoftc.ic.ic_bss != NULL && !fSoftc.ic.ic_bss->ni_port_valid) {
            const UInt64 nows = mwAbsMs();
            if (nows >= fSoftc.assocDoneMs &&
                (nows - fSoftc.assocDoneMs) >= MW8897_WPA_STALL_MS) {
                if (fSoftc.wpaStall < 3) {
                    fSoftc.wpaStall++;
                    /*
                     * Loop breaker (2026-11-08): an association whose whole
                     * lifetime delivered zero frames is not a key problem - the
                     * AP's msg1 never reached us. Count those, and once the AP
                     * has failed this way MW8897_RXDEAD_ASSOC_MAX times in a row,
                     * stop re-joining for MW8897_JOIN_HOLD_MS instead of
                     * thrashing it every 4 s. A single received frame resets the
                     * streak (see the RX progress branch).
                     */
                    if (fSoftc.rxFrames == fSoftc.rxFramesAtAssoc) {
                        fSoftc.rxDeadAssocs++;
                        if (fSoftc.rxDeadAssocs >= MW8897_RXDEAD_ASSOC_MAX &&
                            fSoftc.joinHoldUntil == 0) {
                            fSoftc.joinHoldUntil = mwAbsMs() + MW8897_JOIN_HOLD_MS;
                            MWLOG("link: %u associations in a row received nothing - "
                                  "pausing the re-join for %u s so the AP can drop "
                                  "its stale station entry",
                                  (unsigned)fSoftc.rxDeadAssocs,
                                  (unsigned)(MW8897_JOIN_HOLD_MS / 1000));
                            mwTrace("rejoin hold");
                        }
                    } else {
                        fSoftc.rxDeadAssocs = 0;
                    }
                    /*
                     * Line up the PSK-file key for the retry before dropping the
                     * association: the system PMK is what just failed, and the
                     * file is the only other key source (2026-11-06).
                     */
                    mwWpaRetryWithFileKey();
                    if (fSoftc.wpaStallLogs < 4) {
                        fSoftc.wpaStallLogs++;
                        MWLOG("wpa: port still closed %u ms after association - the "
                              "handshake is stuck; deauth so the join can retry",
                              (unsigned)MW8897_WPA_STALL_MS);
                        mwTrace("wpa stall: deauth");
                    }
                    const UInt32 sg = mwChipTake(&fSoftc, MW_GATE_PROBE, 3000,
                                                 "wpa-stall");
                    if (sg != 0) {
                        (void)mwDeauthCurrent();
                        mwChipPut(&fSoftc, sg);
                    }
                }
                /* The next association sets a fresh deadline. */
                fSoftc.assocDoneMs = nows;
            }
        }
        if (fSoftc.radioUp && !fSoftc.radioDegraded && !fSoftc.resumeReinit &&
            fSoftc.txRing && !fSoftc.commands.stopped) {
            if (fSoftc.irq.txProgress != fSoftc.txReclaims) {
                fSoftc.irq.txProgress = fSoftc.txReclaims;
                fSoftc.txStallTicks = 0;
                fSoftc.txStalled = false;
            } else if (!mwTxBdEmpty(fSoftc.txRd)) {
                if (++fSoftc.txStallTicks >= 250) {
                    fSoftc.txStallTicks = 0;
                    if (!fSoftc.txStalled) {
                        fSoftc.txStalled = true;
                        if (fSoftc.txStallLogs < 8) {
                            fSoftc.txStallLogs++;
                            MWLOG("tx: read pointer frozen with frames outstanding "
                                  "(rd=0x%08x wr=0x%08x sent=%u)",
                                  fSoftc.txRd, fSoftc.txWr,
                                  (unsigned)fSoftc.txSent);
                        }
                        /*
                         * Safety net for the conditional wake above.
                         *
                         * The DNLD_RDY doorbell is now written without the
                         * 200 us settle that used to precede it. If the firmware
                         * was dozing and the cookie did not say so, the frames
                         * sit in the ring until this tick notices the read
                         * pointer has not moved for a second. Re-ringing the
                         * same doorbell is idempotent (mwifiex does exactly this
                         * when it re-sends DNLD_RDY for a full ring,
                         * pcie.c:1510-1515) and bounded per boot, so a firmware
                         * that has genuinely stopped cannot make this spin.
                         */
                        if (fSoftc.txStallKicks < 8) {
                            fSoftc.txStallKicks++;
                            hwWrite(MW8897_CPU_INT_EVENT, MW8897_CPU_INTR_DNLD_RDY);
                            MWLOG("tx: re-rang DNLD_RDY for the frozen ring (%u/8)",
                                  (unsigned)fSoftc.txStallKicks);
                        }
                    }
                }
            } else {
                fSoftc.txStallTicks = 0;
            }
        }
        /*
         * RX stall watchdog (500 ms at 4 ms).
         *
         * Measured 2026-10-31: with a 5 s window the link "works" but only at
         * about 1 Mbps (120 KB/s vs 1.7 MB/s on the same AP through the USB
         * adapter): the firmware stops writing the RX ring for a few hundred
         * milliseconds at a time, TCP backs off during the gap, and the 5 s
         * recovery arrived far too late to matter. 125 ticks is short enough
         * that a stalled burst is resumed before the sender's retransmit timer
         * fires, and the TX-delta test keeps an idle link (static write
         * pointer, no traffic) from triggering it at all.
         */
        if (fSoftc.assocAid != 0 && fSoftc.enabled && !fSoftc.cmdInFlight) {
            if (fSoftc.rxWr != fSoftc.rxWrLast ||
                fSoftc.rxFrames != fSoftc.rxFramesAtProgress) {
                fSoftc.rxWrLast = fSoftc.rxWr;
                fSoftc.rxProgressAbsMs = mwAbsMs();
                fSoftc.txAtRxProgress = fSoftc.txSent;
                fSoftc.rxFramesAtProgress = fSoftc.rxFrames;
                fSoftc.rxDeadAssocs = 0;
                fSoftc.rxStallTicks = 0;
                fSoftc.rxStallStreak = 0;
                fSoftc.rxTxAtStall = fSoftc.txSent;
            } else if (++fSoftc.rxStallTicks >= 125) {
                /*
                 * Only act when frames are actually pending: a single TX
                 * (mDNS/ARP) on an otherwise idle link must not be read as a
                 * stall.
                 */
                /*
                 * Eight frames, not one.
                 *
                 * The threshold used to be "more than one frame since the RX
                 * pointer last moved", which an idle link reaches with two mDNS
                 * or ARP retries and no reply - measured this boot: nudges=32,
                 * resyncs=14 and one escalation on a link that was delivering
                 * frames normally the whole time. Every one of those does a
                 * read-modify-write of the read pointer while the firmware may
                 * be mid-write. A real stall has a burst behind it, so require
                 * one.
                 */
                if (fSoftc.sta.progressFault && fSoftc.txSent > fSoftc.rxTxAtStall + 8 &&
                    fSoftc.rxResyncs < 600) {
                    /*
                     * Two levels. The cheap one only republishes the read
                     * pointer, which cannot corrupt descriptors the firmware
                     * currently owns; the full re-arm rewrites all 32 and is
                     * reserved for a stall that survives it. MAC_CONTROL is the
                     * last resort.
                     */
                    fSoftc.rxStallStreak++;
                    if (!fSoftc.rxAuto) {
                        /* rxauto=0: capture the pristine stall, touch nothing. */
                        fSoftc.rxHeld++;
                    } else if (fSoftc.rxStallStreak >= 6) {
                        mwRxEscalate();
                    } else if (fSoftc.rxStallStreak % 2 == 1) {
                        mwRxNudge();
                    } else {
                        mwRxResync();
                    }
                } else {
                    fSoftc.rxStallTicks = 0;      /* idle link, nothing pending */
                    fSoftc.rxTxAtStall = fSoftc.txSent;
                }
            }
        }
        /*
         * Data-path loss watchdog (2026-11-07).
         *
         * The RX ring stopping while the command channel keeps answering is the
         * failure this driver has hit most often (2026-10-31 21:40 / 23:47,
         * 2026-11-06 16:50, 2026-11-07 12:10). Nothing in the stack notices it
         * on its own:
         *
         *  - the firmware sends no link-loss event for it (mw8897.link.lost was
         *    still 0 in the 12:10 capture, taken with the ring dead for good);
         *  - net80211 cannot notice either, because MAC_CONTROL puts the chip in
         *    Ethernet-II mode, so the driver hands net80211 no beacons at all -
         *    its inactivity timer has nothing to time;
         *  - the RX stall watchdog above only re-arms the ring; when the firmware
         *    has stopped producing frames there is nothing to re-arm.
         *
         * mac80211 covers exactly this hole with beacon loss and then a
         * disconnect/reconnect. The equivalent here is the link-rebuild path that
         * already exists for the firmware's own loss event (mwHandleLinkLost):
         * drop the association, clear the keys, come down to S_SCAN and let the
         * join path - which deauthenticates first and associates from an
         * unassociated state, the only state this firmware scans in - bring the
         * data path back. Measured behaviour of that path: every network switch
         * since 2026-11-06 ends in a working association, so it is the one
         * recovery this chip is known to accept.
         *
         * Conditions, all of them necessary:
         *  - the frozen write pointer is measured on the absolute clock, so a
         *    stalled service loop cannot stall the watchdog as well;
         *  - the freeze must happen during traffic: "frames going out, nothing
         *    coming in" is the signature, and a genuinely idle link (no traffic
         *    in either direction) must never be rebuilt. That is a two-step
         *    test - frozen for 20 s opens a 5 s probe window, and only a burst
         *    of at least 32 frames inside that window counts (an idle station
         *    sends a handful of mDNS/ARP frames in minutes, and anything the
         *    user would call "using the network" is two orders of magnitude
         *    above it; an upload receives ACKs, so its RX counter moves);
         *  - no command, join or association is in flight, so the rebuild never
         *    interrupts work that is already using the chip;
         *  - at most MW8897_DATA_LOST_MAX rebuilds per boot with
         *    MW8897_DATA_LOST_QUIET_MS between them. A firmware degraded past
         *    recovery (the resp=7 / number_of_sets=251 state of 2026-11-06)
         *    must not turn this into a deauth/join loop on a link the owner may
         *    be using for SSH; after the budget it is back to "reboot needed".
         */
        /*
         * The probe window must not outlive the block being skipped (fix14,
         * 2026-11-19).
         *
         * Measured on the fix13 boot: three declarations in 108 minutes, each
         * printed with a *short* freeze - `RX frozen 587 ms`, `RX frozen 28 ms`
         * and `RX frozen 181 ms` - although every criterion below requires at
         * least MW8897_DATA_LOST_MS (20 s). The mechanism:
         *
         *   - the window is opened only while RX has been frozen for >= 20 s;
         *   - it is cleared by `if (!frozen) dataLostProbeMs = 0;`, which lives
         *     *inside* this block;
         *   - this whole block is skipped while a command, a join or an
         *     association is pending, so the one tick where RX moved and
         *     `frozen` was false can be missed entirely. On re-entry RX had
         *     already stopped again 0.5 s earlier, `frozen` was true, the stale
         *     timestamp survived, `nowd - dataLostProbeMs >= 5000` was true at
         *     once, and `burst` had accumulated over the whole skipped interval
         *     (41-86 submissions per minute) - hence a declaration at 28 ms of
         *     freeze.
         *
         * Reset from OUTSIDE the gate, and require a fresh 20 s freeze at the
         * moment of firing (below). Both are needed: the reset alone cannot
         * cover a tick that is skipped, and the fresh-freeze test alone would
         * still let the burst counter drift.
         */
        {
            const bool dlEligible =
                fSoftc.assocAid != 0 && fSoftc.enabled && !fSoftc.radioDegraded &&
                !fSoftc.cmdInFlight && !fSoftc.joinPending && !fSoftc.assocPending &&
                fSoftc.dataLostCount < MW8897_DATA_LOST_MAX;
            if (!dlEligible)
                fSoftc.dataLostProbeMs = 0;
        }
        if (fSoftc.assocAid != 0 && fSoftc.enabled && !fSoftc.radioDegraded &&
            !fSoftc.cmdInFlight && !fSoftc.joinPending && !fSoftc.assocPending &&
            fSoftc.dataLostCount < MW8897_DATA_LOST_MAX) {
            const UInt64 nowd = mwAbsMs();
            /*
             * 60 s traffic snapshots. Both the "died mid-traffic" and the
             * "long dead" tests are expressed as rates over this window, so an
             * idle-but-healthy link (a couple of mDNS/ARP frames a minute) never
             * qualifies, while anything the user would call "using the network"
             * does.
             */
            if (fSoftc.slowSampleMs == 0 ||
                (nowd >= fSoftc.slowSampleMs &&
                 (nowd - fSoftc.slowSampleMs) >= 60000u)) {
                fSoftc.slowSampleMs   = nowd;
                fSoftc.slowRxFrames   = fSoftc.rxFrames;
                fSoftc.slowTxSent     = fSoftc.txSent;
            }
            const UInt32 txLastMin = fSoftc.txSent - fSoftc.slowTxSent;
            /* Frames that arrived between the last snapshot and the moment RX
             * stopped - i.e. was this link carrying traffic when it died? */
            const UInt32 rxBeforeFreeze =
                (fSoftc.rxFramesAtProgress >= fSoftc.slowRxFrames)
                    ? (fSoftc.rxFramesAtProgress - fSoftc.slowRxFrames) : 0;

            const bool frozen = (fSoftc.rxProgressAbsMs != 0) &&
                                (nowd >= fSoftc.rxProgressAbsMs);
            const UInt64 frozenMs = frozen ? (nowd - fSoftc.rxProgressAbsMs) : 0;
            const bool quiet = (fSoftc.dataLostAtMs == 0) ||
                               ((nowd >= fSoftc.dataLostAtMs) &&
                                ((nowd - fSoftc.dataLostAtMs) >= MW8897_DATA_LOST_QUIET_MS));

            if (!frozen)
                fSoftc.dataLostProbeMs = 0;   /* RX moved: no window open */

            const char *reason = NULL;
            bool slowReason = false;
            if (frozen && frozenMs >= MW8897_DATA_LOST_MS && fSoftc.dataLostProbeMs == 0) {
                /* Phase A: start measuring the submission rate. */
                fSoftc.dataLostProbeMs = nowd;
                fSoftc.dataLostProbeTx = fSoftc.txSent;
            }
            /*
             * `frozenMs >= MW8897_DATA_LOST_MS` is the fix14 guard: the window
             * may only be judged while the freeze that opened it is still the
             * current one. Without it a stale timestamp plus a drift-free burst
             * counter produced a declaration at 28 ms of freeze.
             */
            /*
             * fix15 (2026-11-19 23:26): the window must belong to the CURRENT
             * freeze.
             *
             * fix14 added the `frozenMs >= 20 s` test and that removed the
             * 28 ms/181 ms/587 ms declarations, but the very next reverse-control
             * boot still declared loss with `RX frozen 20007 ms` - arithmetically
             * impossible for a legitimate window, because the window can only
             * open once the freeze has lasted 20 s and it must then be watched
             * for another 5 s (so >= ~25 s of freeze). What happened instead:
             * the window was still the one opened during an EARLIER freeze
             * (cleared only on a tick where the block runs AND `frozen` is
             * false, and that single tick had been skipped by the
             * cmd/join/assoc gate), so on the new freeze the age test passed
             * immediately and `burst` counted submissions accumulated across
             * the whole stale interval.
             *
             * The invariant is therefore: the window's timestamp can never
             * precede the start of the current freeze. `rxProgressAbsMs` is
             * exactly that start, so requiring
             * `dataLostProbeMs >= rxProgressAbsMs` rejects every stale window in
             * one comparison, without moving the progress bookkeeping out of
             * its existing block.
             */
            if (frozen && frozenMs >= MW8897_DATA_LOST_MS &&
                fSoftc.dataLostProbeMs != 0 &&
                fSoftc.dataLostProbeMs >= fSoftc.rxProgressAbsMs &&
                (nowd - fSoftc.dataLostProbeMs) >= MW8897_DATA_LOST_PROBE_MS) {
                const UInt32 burst = fSoftc.txSent - fSoftc.dataLostProbeTx;
                if (burst >= MW8897_DATA_LOST_PROBE_TX) {
                    reason = "bulk transfer died";
                } else {
                    /* Idle, not dead at this rate: slide the window. */
                    fSoftc.dataLostProbeMs = nowd;
                    fSoftc.dataLostProbeTx = fSoftc.txSent;
                }
            }
            if (reason == NULL && frozen && frozenMs >= MW8897_DATA_LOST_MID_MS &&
                rxBeforeFreeze >= MW8897_DATA_LOST_MID_RX &&
                txLastMin >= MW8897_DATA_LOST_MID_TX) {
                reason = "traffic stopped";
            }
            if (reason == NULL && frozen && frozenMs >= MW8897_DATA_LOST_SLOW_MS &&
                txLastMin >= MW8897_DATA_LOST_SLOW_TX && !fSoftc.dataLostSlowDone) {
                reason = "long dead link";
                slowReason = true;
            }
            /*
             * Last resort (2026-11-08 20:22): six minutes of silence with any
             * submission at all, once per boot. See MW8897_DATA_LOST_IDLE_MS -
             * measured on the 80 MHz boot, where the link was dead for minutes
             * while the host only managed ~5 submissions a minute and every rate
             * test above stayed quiet.
             */
            if (reason == NULL && frozen && frozenMs >= MW8897_DATA_LOST_IDLE_MS &&
                txLastMin >= 1 && !fSoftc.dataLostIdleDone) {
                reason = "RX silent (last resort)";
                fSoftc.dataLostIdleDone = 1;
            }

            if (reason != NULL && quiet && fSoftc.sta.progressFault) {
                fSoftc.dataLostCount++;
                fSoftc.dataLostAtMs = nowd;
                fSoftc.dataLostProbeMs = 0;
                if (slowReason)
                    fSoftc.dataLostSlowDone = 1;
                MWLOG("link: %s (RX frozen %u ms, %u frames in, %u out/min, "
                      "wr=0x%x rd=0x%x cmd.timeouts=%u) - rebuilding the link (#%u/%u)",
                      reason, (unsigned)frozenMs, (unsigned)rxBeforeFreeze,
                      (unsigned)txLastMin, fSoftc.rxWr, fSoftc.rxRd,
                      (unsigned)fSoftc.cmdTimeouts,
                      (unsigned)fSoftc.dataLostCount,
                      (unsigned)MW8897_DATA_LOST_MAX);
                mwTrace("data link lost: rebuild");
                /*
                 * Before anything rebuilds: the chip state as it was found.
                 * mwFreezeCapture() now does the 0x0086 probe, the ASPM
                 * survey, the ITCM capture and the 0xCF4 dump in that order,
                 * so there is exactly one place that decides what a capture is.
                 */
                mwFreezeCapture(reason);
                mwHandleLinkLost();
                /*
                 * Escalate to a firmware restart when rebuilding the link did
                 * not bring RX back (2026-11-11, "solution 1").
                 *
                 * The 30 s latch further down cannot cover this case: its
                 * condition is txSent > txAtStallStart, and mwHandleLinkLost()
                 * has just set the link DOWN, after which hwTxSend() stops
                 * submitting - measured 13:52 (tx frozen the moment the ladder
                 * declared) and 17:28-19:05, where eight latches in a row all
                 * logged "radio restart disabled" on a chip that never came
                 * back. So the ladder is the only place that sees this wedge,
                 * and the rule is: the same frozen rxWr at a *second* declared
                 * loss means the previous rebuild did nothing.
                 *
                 * The restart runs on its own thread: mwRadioRestart() waits
                 * for the service thread to exit, and this is the service
                 * thread.
                 */
                if (fSoftc.restartEnabled && !fSoftc.restartPending &&
                    fSoftc.restarts < MW8897_MAX_RESTARTS) {
                    if (fSoftc.dataLostRxWrValid != 0 &&
                        fSoftc.rxWr == fSoftc.dataLostRxWr) {
                        fSoftc.dataLostEscalations++;
                        MWLOG("link: RX still at 0x%x after the previous rebuild - "
                              "escalating (#%u)", fSoftc.rxWr,
                              (unsigned)fSoftc.dataLostEscalations);
                        mwTrace("escalate: fw restart");
                        mwStartRestart(MW_RST_TRIG_DATALOSS,
                                       "RX still frozen after the rebuild");
                    }
                    fSoftc.dataLostRxWr = fSoftc.rxWr;
                    fSoftc.dataLostRxWrValid = 1;
                }
            }
        }
        if (serviceNow >= fSoftc.statusNextMs) {
            fSoftc.statusNextMs = serviceNow + 2000;
            mwPublishStatus();
        }
        /*
         * Pointer history for the freeze snapshot: one sample every ~250 ms.
         * 64 samples cover the ~16 s before a freeze, which is the window in
         * which the ring write pointer stops moving.
         */
        if (++fSoftc.frzSampleTicks >= 63) {
            fSoftc.frzSampleTicks = 0;
            mwFreezeSample();
        }
        /*
         * Firmware liveness, once a second.
         *
         * SCRATCH_3 carries FIRMWARE_READY_PCIE while the firmware is alive. A
         * PCIe power transition can leave the function without it - the case
         * behind "on battery it cannot connect to any AP": the driver still
         * thought radioUp was true, so enable() did nothing and every scan and
         * association silently went nowhere.
         *
         * Detection only; the recovery knob stays mw8897.restart. One log line
         * per episode, plus mw8897.fw.dead for the count.
         */
        if (fSoftc.radioUp && fSoftc.dev != NULL) {
            if (++fSoftc.fwCheckTicks >= 1000) {
                fSoftc.fwCheckTicks = 0;
                const UInt32 fws = hwRead(MW8897_SCRATCH_3);
                if (fws != MW8897_FIRMWARE_READY && fws != 0xffffffffu) {
                    fSoftc.fwDeadCount++;
                    if (fSoftc.fwDeadLogs < 4) {
                        fSoftc.fwDeadLogs++;
                        MWLOG("fw: SCRATCH_3=0x%08x is not READY - the chip lost "
                              "its firmware (power transition?); scans and joins "
                              "cannot work until it is restarted",
                              fws);
                        mwTrace("fw lost");
                    }
                }
            }
        }
        /*
         * Radio-restart watchdog.
         *
         * Measured 2026-10-31 23:47 (test): TX still left the interface but
         * rx.wr had not moved for minutes, the gateway stopped answering ARP,
         * a scan returned only the associated BSS and a forced re-association
         * left the port closed. Only a reboot brought it back, so after 30 s of
         * "frames going out, nothing coming in" the boot-time bring-up is rerun
         * on its own thread (mwRadioRestart). Bounded to MW8897_MAX_RESTARTS.
         */
        fSoftc.msNow = (UInt32)serviceNow;
        if (fSoftc.rxWr != fSoftc.rxWrLast2) {
            fSoftc.rxWrLast2 = fSoftc.rxWr;
            fSoftc.rxProgressMs = fSoftc.msNow;
            fSoftc.txAtStallStart = fSoftc.txSent;
            fSoftc.rxDeadS = 0;
        }
        if (fSoftc.assocAid != 0 && fSoftc.enabled && !fSoftc.restartPending &&
            fSoftc.restarts < MW8897_MAX_RESTARTS &&
            (fSoftc.msNow - fSoftc.rxProgressMs) > 30000 &&
            fSoftc.sta.progressFault &&
            fSoftc.sta.linkWatch.observe(mwAbsMs(), fSoftc.txRd, fSoftc.txReclaims,
                fSoftc.txWr != fSoftc.txRd, fSoftc.rxRd, fSoftc.rxFrames,
                (fSoftc.rxWr ^ fSoftc.rxRd) != MW8897_RX_WRAP_BIT, 30000)) {
            /*
             * Detection is always on, recovery is opt-in.
             *
             * Measured 2026-11-01 00:1x twice: after the wedge the restart ran
             * (bus reset, then the boot bring-up) and failed in under a second -
             * the firmware refuses to be re-initialised once it has stopped, so
             * the attempt only closed the port and made things worse. The log
             * line and the counter are what is genuinely useful; the recovery
             * stays behind mw8897.restart=1 for when this chip is understood
             * better. Until then a reboot is the fix.
             */
            if (fSoftc.rxDeadS++ == 0) {
                MWLOG("rx: wedged for 30 s (rx.wr=0x%x tx=%u) - reboot needed; "
                      "radio restart %s", fSoftc.rxWr, (unsigned)fSoftc.txSent,
                      fSoftc.restartEnabled ? "attempting"
                                            : "disabled (mw8897.restart=1 enables it)");
                /*
                 * Inside the latch, not outside it. Measured 2026-11-01 02:5x:
                 * with mwTrace() on the line below, one idle link filled the
                 * whole 16-entry ioreg trace ring with "rx wedged" within
                 * seconds - the ring is the driver's primary diagnostic, and a
                 * marker that repeats every service tick destroys it. One
                 * entry per stall is enough; mw8897.rx.* keeps the totals.
                 */
                mwTrace("rx wedged");
            }
            mwStartRestart(MW_RST_TRIG_WATCHDOG, "rx wedged 30 s, TX still going");
        }
        // cmdevt.c timeout and wake failures use the platform restart worker.
        if (fSoftc.restartEnabled && !fSoftc.restartPending &&
            fSoftc.restarts < MW8897_MAX_RESTARTS) {
            if ((fSoftc.commands.recoveryPending || fSoftc.radioDegraded) && fSoftc.resetMode != 4) {
                mwStartRestart(MW_RST_TRIG_CMD_TIMEOUT,
                               "command channel recovery required");
            } else if (fSoftc.wakeFails >= MW8897_WAKE_FAIL_RESET) {
                mwStartRestart(MW_RST_TRIG_WAKE,
                               "firmware stopped answering wakeups");
            }
        }
        if (fSoftc.chipGate && mwAbsMs() - fSoftc.gateSinceAbs > MW8897_GATE_TIMEOUT_MS)
            fSoftc.sta.abortScan = 1;
        // main.c more_task_flag. Yield after bounded work. A busy gate,
        // stalled ring or exhausted budget cannot spin the worker.
        const bool online = !fSoftc.serviceStop && fSoftc.enabled && fSoftc.radioUp &&
            !fSoftc.radioDegraded && !fSoftc.resumeReinit && !fSoftc.restartPending &&
            !fSoftc.linkLostPending && !fSoftc.commands.stopped;
        const bool queued = online && fSoftc.txPending && fSoftc.txBudget &&
            mwDataAllowed() && fSoftc.txRing && mwTxBdNotFull();
        const bool more = online && ((queued && submitted != fSoftc.txSent) ||
                                     (bulkRx && fSoftc.irq.pending()));
        if (more) ++fSoftc.sta.reschedules;
        const UInt32 fallback = !queued && !fSoftc.cmdInFlight && fSoftc.rxIdleTicks > 25 ? MW8897_RX_IDLE_TICK_MS : 1;
        const bool fast = online && (bulkRx || queued) && fSoftc.rxPulseUs;
        mwWaitWork(more ? 0 : fast ? fSoftc.rxPulseUs : fallback * 1000u);
    }

    MWLOG("service: thread exiting (rxFrames=%u fed=%u drop=%u group=%u ucast=%u other=%u)",
          fSoftc.rxFrames, fSoftc.rxFed, fSoftc.rxDrop.total,
          fSoftc.rxGroup, fSoftc.rxUcast, fSoftc.rxOther);

    /*
     * Last action: tell detach() it may free DMA. Nothing below this line may
     * touch a ring or a register.
     */
    fSoftc.serviceExited = true;
}

bool
Marvell8897::hwStartServiceThread()
{
    if (fSoftc.serviceThread != NULL)
        return !fSoftc.serviceStop;

    fSoftc.serviceStop = false;
    fSoftc.serviceExited = false;
    thread_t th = NULL;
    const kern_return_t kr =
        kernel_thread_start(&Marvell8897::hwServiceThreadEntry, this, &th);
    if (kr != KERN_SUCCESS || th == NULL) {
        MWLOG("service: kernel_thread_start failed 0x%x", kr);
        return false;
    }
    fSoftc.serviceThread = th;
    thread_deallocate(th);
    return true;
}

bool
Marvell8897::hwStopServiceThread()
{
    if (fSoftc.serviceThread == NULL)
        return true;

    fSoftc.serviceStop = true;
    mwSignalWork();
    if (fSoftc.cmdLock) {
        IOLockLock(fSoftc.cmdLock);
        fSoftc.sta.abortScan = 1;
        mwAbortLocked();
        mwCancelPendingLocked();
        IOLockWakeup(fSoftc.cmdLock, &fSoftc.sta.scan, false);
        IOLockUnlock(fSoftc.cmdLock);
    }
    /*
     * Wait for the thread to say it left, not for a fixed delay.
     *
     * The old version slept 100 ms and then NULLed the handle. The loop checks
     * serviceStop only at the top, and one iteration can be parked inside
     * hwRxDeliver() -> if_input() -> DLIL, which this file's own comments say
     * may sleep. detach() then released the DMA rings while the thread was
     * still inside them; the resulting call on a freed IOBufferMemoryDescriptor
     * (vtable NULL, `callq *0x28(%rax)`) panicked at CR2=0x28 on 2026-10-30
     * 20:00 in hwTxSend, reached from mwWpaHandleEapol.
     *
     * On timeout the caller must leak rather than free - the same trade-off
     * detach() already documents for the scan thread.
     */
    bool exited = false;
    for (UInt32 waited = 0; waited < 5000; waited += MW8897_RX_TICK_MS) {
        if (fSoftc.serviceExited && !fSoftc.refreshPending) {
            exited = true;
            break;
        }
        IOSleep(MW8897_RX_TICK_MS);
    }
    if (!exited)
        MWLOG("service: did not exit in 5 s, caller must not free DMA");

    if (exited) fSoftc.serviceThread = NULL;
    return exited;
}

/* ------------------------------------------------------------------ */
/* stage C1c: refresh ic_tree on a plain scan request                  */
/* ------------------------------------------------------------------ */

void
Marvell8897::hwRefreshThreadEntry(void *param, wait_result_t code)
{
    (void)code;
    Marvell8897 *self = (Marvell8897 *)param;
    if (self) {
        if (!self->fSoftc.serviceStop) self->hwRefreshTask();
        __atomic_store_n(&self->fSoftc.refreshPending, 0u, __ATOMIC_RELEASE);
    }
}

// The equivalent of mwifiex scan_block plus local command arbitration.
// A quiet AP need not send ADDBA or carry any data to release a scan.
void
Marvell8897::mwScheduleScan()
{
    if (fSoftc.serviceStop || fSoftc.refreshPending || fSoftc.joinPending || fSoftc.assocPending ||
        fSoftc.chipGate || fSoftc.sta.scan || fSoftc.sta.controlPending()) return;
    bool bg = (fSoftc.ic.ic_flags & IEEE80211_F_BGSCAN) != 0;
    if (bg && (!fSoftc.assocAid || !fSoftc.extScanOn || fSoftc.scanRefreshOff)) {
        fSoftc.ic.ic_flags &= ~IEEE80211_F_BGSCAN;
        fSoftc.ic.ic_flags |= IEEE80211_F_ASCAN;
        ++fSoftc.bgReqs;
        bg = false;
    }
    if (!bg && !fSoftc.scanWanted && !fSoftc.refreshWanted) return;
    if (!fSoftc.assocAid && fSoftc.ic.ic_des_esslen) {
        fSoftc.scanWanted = fSoftc.refreshWanted = 0;
        return;
    }
    if (fSoftc.scanRefreshOff || (fSoftc.assocAid && !fSoftc.extScanOn)) {
        fSoftc.scanWanted = fSoftc.refreshWanted = 0;
        return;
    }
    if (fSoftc.extScanHoldUntil && mwAbsMs() < fSoftc.extScanHoldUntil &&
        fSoftc.assocAid) return;
    const bool deferred = fSoftc.refreshWanted;
    if (bg) fSoftc.bgScanPending = 1;
    if (!hwStartRefreshThread()) {
        if (bg) fSoftc.bgScanPending = 0;
        return;
    }
    fSoftc.scanWanted = 0;
    if (bg) ++fSoftc.bgReqs;
    if (deferred) MWLOG("refresh: served the deferred scan request");
}

bool
Marvell8897::mwRefreshBlocked()
{
    if (!fSoftc.assocAid) return false;
    const MwSta &sta = fSoftc.sta;
    // main.c:331-439. Feedback from both data queues takes precedence
    // over a background refresh. Use one existing idle service interval
    // to avoid treating the gap between TCP bursts as a quiet interface.
    if (sta.underLoad(mwAbsMs()) || sta.closing || sta.paused || sta.pendingWmm || sta.ba.pending ||
        sta.pendingCsa || sta.scan || sta.queued || sta.inFlight ||
        fSoftc.commands.fenced || fSoftc.commands.stopped ||
        fSoftc.txPending || fSoftc.irq.pending() ||
        (sta.lastTransferMs && mwAbsMs() - sta.lastTransferMs < MW8897_RX_IDLE_TICK_MS))
        return true;
    const bool open = fSoftc.ic.ic_state == IEEE80211_S_RUN &&
                      fSoftc.ic.ic_bss && fSoftc.ic.ic_bss->ni_port_valid;
    UInt8 victim;
    const UInt32 want = mwTxBaCandidates(fSoftc.sta.ba.seen, fSoftc.sta.ba.done, fSoftc.sta.ba.unavailable(mwAbsMs()));
    const bool needTx = fSoftc.txBaOn && fSoftc.txHt && !fSoftc.txBaDead &&
        mwBaPlan(fSoftc.txWmm, want, fSoftc.sta.ba.live, sta.streamLimit(), victim) < 8;
    return mwScanBlocked(true, open, mwWpaScanReady(), fSoftc.cmdInFlight,
                         fSoftc.addbaPending != 0, needTx);
}

void
Marvell8897::hwRefreshTask()
{
    /*
     * A join or an association outranks a refresh (task 2). hwStartRefreshThread()
     * already refuses to queue one while either is pending, but a request can
     * arrive between that check and this thread reaching the gate, so it is
     * re-checked here - before the firmware scan is issued, which is the point
     * where "release the gate" is still free of consequences.
     */
    if (fSoftc.joinPending || fSoftc.assocPending) {
        MWLOG("refresh: aborted, a join/association is waiting for the chip");
        return;
    }
    const UInt32 gate = mwChipTake(&fSoftc, MW_GATE_REFRESH, 0, "refresh");
    if (gate == 0) {
        if (fSoftc.assocAid && fSoftc.gateOwner == MW_GATE_TXBA)
            fSoftc.refreshWanted = 1;
        MWLOG("refresh: chip busy");
        return;
    }
    /*
     * Re-check AFTER taking the gate (2026-11-06 11:50).
     *
     * The check above happens before the gate is taken, and the measured window
     * between "refresh holds the gate" and "join arrives" was 0.3 s - the join
     * then called end_scan, the association thread waited for the gate, and the
     * scan behind it timed out after 15 s, so `assoc gave up after 15000 ms
     * (held by refresh)` and the request was dropped. That is every association
     * failing while a refresh was queued.
     *
     * A refresh is only the network list. A connect in progress - a pending
     * join/association, or a configured target we are not associated to - wins.
     */
    if (fSoftc.joinPending || fSoftc.assocPending ||
        (fSoftc.ic.ic_des_esslen != 0 && fSoftc.assocAid == 0)) {
        mwChipPut(&fSoftc, gate);
        MWLOG("refresh: yielding to a connect in progress (join=%u assoc=%u des=%u)",
              fSoftc.joinPending, fSoftc.assocPending,
              (unsigned)fSoftc.ic.ic_des_esslen);
        return;
    }
    // A BA request or key transition may have arrived since queueing.
    if (mwRefreshBlocked()) {
        fSoftc.refreshWanted = 1;
        fSoftc.scanDeferrals++;
        mwChipPut(&fSoftc, gate);
        return;
    }
    const bool connected = (fSoftc.assocAid != 0);
    fSoftc.scanKeepLink = connected && fSoftc.extScanOn;
    const bool ok = hwScan(false);
    fSoftc.scanKeepLink = false;
    mwChipPut(&fSoftc, gate);
    if (connected && ok)
        fSoftc.bgScans++;
    /*
     * Complete a background scan for net80211 (see the request site in the
     * service loop). end_scan() reads IEEE80211_F_BGSCAN to pick its
     * background branch, so the flag is cleared only after it returns.
     */
    /*
     * Complete every keep-link sweep with end_scan(), not only the ones airportd
     * asked for. hwScan() marked the sweep with F_BGSCAN, and net80211 expects
     * the driver to call end_scan() when such a scan finishes - otherwise the
     * flag stays set and the next sweep looks like it is already in progress.
     * With S_RUN still in place and F_DISABLE_BG_AUTO_CONNECT set, end_scan()
     * takes its background branch: it refreshes the node cache and leaves the
     * association alone.
     */
    if (fSoftc.bgScanPending || (fSoftc.ic.ic_flags & IEEE80211_F_BGSCAN) != 0) {
        const bool wasBgs = fSoftc.bgScanPending != 0;
        fSoftc.bgScanPending = 0;
        ieee80211_end_scan(&fSoftc.ic.ic_ac.ac_if);
        fSoftc.ic.ic_flags &= ~IEEE80211_F_BGSCAN;
        /* Same reason as in hwJoinTask(): end_scan() clears ASCAN, and without
         * it airportd's next setSCANCACHE_CLEAR wipes every AP but ic_bss. */
        fSoftc.ic.ic_flags |= IEEE80211_F_ASCAN;
        MWLOG("refresh: scan done (aps=%u, %u ms, bgreq=%d), end_scan called",
              fSoftc.scanAps, (unsigned)fSoftc.scanLastMs, wasBgs ? 1 : 0);
    }
    MWLOG("refresh: scan %s, ic_tree aps=%u", ok ? "ok" : "failed", fSoftc.scanAps);
}

UInt32
Marvell8897::mwBeginUiScan()
{
    const UInt64 now = mwAbsMs();
    const UInt32 id = fSoftc.uiScan.begin(fSoftc.sta.session(), now);
    if (id && fSoftc.assocAid && fSoftc.sta.underLoad(now)) {
        ++fSoftc.sta.scanLoadHolds;
        return id; // complete from cache without handing an expired ticket to firmware
    }
    if (id && fSoftc.assocAid && fSoftc.extScanOn && fSoftc.radioUp &&
        !fSoftc.radioDegraded && !fSoftc.scanRefreshOff &&
        now >= fSoftc.extScanHoldUntil &&
        (!fSoftc.lastExtScanMs || now - fSoftc.lastExtScanMs >= fSoftc.extScanGapMs)) {
        fSoftc.scanWanted = 1;
        mwSignalWork();
    }
    return id;
}

bool
Marvell8897::mwFinishUiScan(UInt32 id, bool cancel)
{
    const bool pending = fSoftc.sta.underLoad(mwAbsMs()) || fSoftc.scanWanted || fSoftc.refreshWanted ||
        fSoftc.refreshPending || fSoftc.extScanRunning || fSoftc.bgScanActive;
    const UInt32 epoch = fSoftc.sta.session();
    if (!cancel && !fSoftc.sta.underLoad(mwAbsMs()) &&
        fSoftc.uiScan.waiting(id, epoch, mwAbsMs(), pending)) return false;
    return fSoftc.uiScan.finish(id, cancel || epoch != fSoftc.uiScan.epoch, pending);
}

/*
 * Called from mwNewState() for a target-less scan request, which is reached from
 * airportd's ioctl thread - so it must only *queue* the scan.
 *
 * Throttled two ways: one refresh at a time (refreshPending) and at most one per
 * MW8897_REFRESH_COOLDOWN_TICKS, decremented by the service thread. That keeps
 * airportd's ~10 s scan poll from ever becoming a back-to-back scan loop.
 */
bool
Marvell8897::hwStartRefreshThread()
{
    // Associated sweeps use the keep-link path. A full scan remains
    // available before association and when changing networks.
    if (!MW8897_SCAN_REFRESH && fSoftc.assocAid != 0)
        return false;       /* see MW8897_SCAN_REFRESH in the header */
    if (fSoftc.scanRefreshOff)
        return false;
    if (fSoftc.assocAid != 0 && !fSoftc.extScanOn)
        return false;
    if (mwRefreshBlocked()) {
        if (!fSoftc.refreshWanted) {
            ++fSoftc.scanDeferrals;
            ++fSoftc.sta.scanDeferred;
        }
        fSoftc.refreshWanted = 1;
        return false;
    }
    if (fSoftc.assocAid != 0 && fSoftc.extScanHoldUntil != 0 &&
        mwAbsMs() < fSoftc.extScanHoldUntil)
        return false;
    if (!fSoftc.radioUp || !fSoftc.scanDone || fSoftc.radioDegraded)
        return false;
    if (fSoftc.refreshPending)
        return false;
    /*
     * Rate limit by time, not by ticks.
     *
     * The tick is 1 ms while frames flow and 4 ms when idle, so the old
     * MW8897_REFRESH_COOLDOWN_TICKS=750 meant 0.75 s or 3 s depending on
     * traffic - and a request inside that window was dropped outright, leaving
     * the user staring at a spinner until airportd's next ~10 s poll. Now the
     * request is remembered and served as soon as the 1 s window opens.
     */
    if (fSoftc.lastScanMs != 0) {
        const UInt64 now = mwAbsMs();
        if (now >= fSoftc.lastScanMs && (now - fSoftc.lastScanMs) < 1000) {
            fSoftc.refreshWanted = 1;
            return false;
        }
    }
    if (fSoftc.assocAid != 0 && fSoftc.extScanGapMs != 0 &&
        fSoftc.lastExtScanMs != 0) {
        const UInt64 now = mwAbsMs();
        if (now >= fSoftc.lastExtScanMs &&
            (now - fSoftc.lastExtScanMs) < fSoftc.extScanGapMs) {
            fSoftc.refreshWanted = 1;
            return false;
        }
    }
    /*
     * A join or an association outranks a refresh: both are user-visible and
     * both are what makes the driver useful, while the refresh only fills in the
     * AP list. Measured 2026-10-29 19:15: without this, the refresh thread held
     * the chip gate for the ~5 s a firmware scan takes and every join that
     * arrived in that window was dropped outright
     * (`join-thread: chip busy, request dropped`), which left en4 unassociated
     * and `status: inactive`.
     */
    if (fSoftc.joinPending || fSoftc.assocPending)
        return false;
    /*
     * ... and not while a connect is in progress: a target is configured and we
     * are not associated to it yet. The refresh would hold the gate for a scan
     * that the association thread then has to wait behind (2026-11-06 11:50:
     * assoc dropped after 15 s, the scan itself timed out afterwards).
     */
    if (fSoftc.ic.ic_des_esslen != 0 && fSoftc.assocAid == 0)
        return false;

    fSoftc.refreshPending  = 1;
    fSoftc.refreshWanted   = 0;

    thread_t th = NULL;
    const kern_return_t kr =
        kernel_thread_start(&Marvell8897::hwRefreshThreadEntry, this, &th);
    if (kr != KERN_SUCCESS || th == NULL) {
        fSoftc.refreshPending = 0;
        MWLOG("refresh: kernel_thread_start failed 0x%x", kr);
        return false;
    }
    thread_deallocate(th);
    return true;
}


/*
 * Fill ic_channels[] so net80211 believes this radio has channels.
 *
 * This is not cosmetic. ieee80211_channel_init() only records a channel when
 * ic_channels[i].ic_flags != 0 (ieee80211.c:186), and ieee80211_setmode()
 * rebuilds ic_chan_active from the same table and returns EINVAL when the table
 * is empty (ieee80211.c:1186-1202). With no channels: setmode() fails,
 * ic_chan_active stays all zero, and ieee80211_recv_probe_resp() discards every
 * beacon at its "invalid channel" gate (ieee80211_input.c:1830) - which is
 * exactly why the six fed beacons produced ic_tree nodes=0, and why
 * getSUPPORTED_CHANNELS answered with an empty list to airportd.
 *
 * The 88W8897 reports band+channel per BSS descriptor, so a static table for
 * 2.4 GHz 1-13 and the standard 5 GHz set covers everything the firmware scan
 * can return. Channel index == channel number: ieee80211_chan2ieee() maps a
 * channel back to its index, and channel_init() drops any entry where the two
 * disagree.
 */
void
Marvell8897::mwChanInit()
{
    struct ieee80211com *ic = &fSoftc.ic;

    for (int ch = 1; ch <= 13; ch++) {
        struct ieee80211_channel *c = &ic->ic_channels[ch];
        c->ic_freq  = (u_int16_t)(2407 + ch * 5);
        /*
         * HT flags, not just the legacy rate set: net80211 derives the node's
         * channel width from IEEE80211_IS_CHAN_HT40(ni->ni_chan) together with
         * ic_htcaps (ieee80211_proto.c:585-588), so a channel without these
         * bits pins the link to 20 MHz no matter what the AP advertises.
         * 2.4 GHz is marked HT20 only: HT40 there needs a free neighbour that
         * this table cannot know about. VHT is 5 GHz only, so no VHT flag here
         * (and IEEE80211_IS_CHAN_AC stays false, which is correct).
         */
        c->ic_flags = IEEE80211_CHAN_2GHZ |
                      IEEE80211_CHAN_CCK  |
                      IEEE80211_CHAN_OFDM |
                      IEEE80211_CHAN_HT20;
    }

    static const UInt8 k5g[] = {
        36, 40, 44, 48, 52, 56, 60, 64,
        100, 104, 108, 112, 116, 120, 124, 128, 132, 136, 140, 144,
        149, 153, 157, 161, 165
    };
    for (unsigned i = 0; i < sizeof(k5g); i++) {
        struct ieee80211_channel *c = &ic->ic_channels[k5g[i]];
        c->ic_freq  = (u_int16_t)(5000 + k5g[i] * 5);
        /*
         * VHT80, and this is what makes 802.11ac possible at all (2026-11-08).
         *
         * ieee80211_vht_negotiate() starts with
         *     if ((ic->ic_modecaps & (1 << IEEE80211_MODE_11AC)) == 0) return;
         * and ic_modecaps gets 11AC only from a channel whose flags satisfy
         * IEEE80211_IS_CHAN_AC(), i.e. carry IEEE80211_CHAN_VHT
         * (= VHT80|VHT160|VHT80_80, ieee80211_var.h:314-319,349). Without the
         * flag below, every VHT capability we advertise was ignored: no
         * IEEE80211_NODE_VHT, no 80 MHz channel, no mode promotion, no matter
         * what the association request contained. Measured consequence: the
         * interface reported 11n and maxRate 289 while the AP offered 80 MHz.
         *
         * Only channels that sit inside a complete 80 MHz block of THIS table
         * get the flag - that is what ieee80211_vht_chandef_usable() checks
         * (ieee80211_proto.c:678-707: it re-derives each 20 MHz sub-channel and
         * requires the same permission bit). Channel 165 is excluded: it is
         * above the 149/153/157/161 block and is not part of a standard 80 MHz
         * channel. 160 MHz and 80+80 are never advertised: the 8897 is a 2x2
         * 80 MHz part (ic_vhtcaps keeps SUPP_CHAN_WIDTH_NONE).
         */
        const bool in80 = (k5g[i] != 165);
        c->ic_flags = IEEE80211_CHAN_5GHZ |
                      IEEE80211_CHAN_OFDM |
                      IEEE80211_CHAN_HT20 |
                      IEEE80211_CHAN_HT40U |
                      IEEE80211_CHAN_HT40D |
                      (in80 ? IEEE80211_CHAN_VHT80 : 0);
    }

    MWLOG("attach: channel table filled (2.4GHz ch1-13, 5GHz %u channels, "
          "VHT80 on all but 165)", (unsigned)sizeof(k5g));
}

/*
 * C1b: turn one BSS descriptor from the firmware's scan response into a beacon
 * frame and hand it to net80211.
 *
 * Why synthesise instead of waiting for real beacons: this firmware answers a
 * scan with BSS descriptors inside the command response (proven: number_of_sets=6,
 * 1399 bytes of descriptors) and does not forward beacons on the RX ring - the
 * C1a drain measured rxFrames=0. net80211 only fills ic_ess from received
 * management frames, so the descriptors have to be replayed as frames.
 *
 * Descriptor layout is P3's (Marvell8897.cpp:1985-1990): [0..5]=bssid,
 * [6]=rssi, [15..16]=beacon interval, [17..18]=capability, [19..]=IEs.
 * Frame built here: 24-byte header + 8 ts + 2 interval + 2 capab + IEs.
 */
void
Marvell8897::mwFeedBeacon(const UInt8 *bss, UInt32 len, UInt8 rssi, UInt8 chan,
                        bool hasRsn)
{
    if (bss == NULL || len < 19)
        return;

    /* Remember it: mwPruneScanNodes() frees every node this list lacks. */
    if (fSoftc.scanSeenCount < sizeof(fSoftc.scanSeen) / sizeof(fSoftc.scanSeen[0])) {
        IEEE80211_ADDR_COPY(fSoftc.scanSeen[fSoftc.scanSeenCount], bss);
        fSoftc.scanSeenCount++;
    }
    /*
     * Record the SSID as well, so a later join can tell whether the network it
     * was asked for is already in this scan's result (fast join, hwJoinTask).
     * The descriptor layout puts the IEs at +19; id 0 is the SSID.
     */
    if (fSoftc.scanSsidPendCount < MW8897_SCAN_SSID_SLOTS && len > 19) {
        UInt32 sl = 0;
        const UInt8 *ssidIe = mwFindIe(bss + 19, len - 19, 0, &sl);
        if (ssidIe != NULL && sl <= IEEE80211_NWID_LEN) {
            memcpy(fSoftc.scanSsidPend[fSoftc.scanSsidPendCount], ssidIe + 2, sl);
            fSoftc.scanSsidPendLen[fSoftc.scanSsidPendCount] = (UInt8)sl;
            fSoftc.scanSsidPendCount++;
        }
    }

    struct ieee80211com *ic  = &fSoftc.ic;
    struct _ifnet       *ifp = &ic->ic_ac.ac_if;
    const UInt32 ielen = len - 19;
    const UInt32 total = 24 + 8 + 2 + 2 + ielen;

    /*
     * Keep the AP's raw IEs per BSSID: the association request has to echo its
     * HT/VHT/extended-rates elements (P3 did the same with fTargetIes, see
     * Marvell8897.cpp:3751-3763) and net80211 only keeps parsed copies.
     */
    if (ielen <= MW8897_IE_CACHE_LEN) {
        UInt32 slot = MW8897_IE_CACHE_SLOTS;
        for (UInt32 i = 0; i < fSoftc.ieCount && i < MW8897_IE_CACHE_SLOTS; i++) {
            if (IEEE80211_ADDR_EQ(fSoftc.ieBssid[i], bss)) {
                slot = i;
                break;
            }
        }
        if (slot == MW8897_IE_CACHE_SLOTS) {
            /*
             * Evict round-robin once the cache is full.
             *
             * It used to stop writing at MW8897_IE_CACHE_SLOTS entries, and
             * phone hotspots randomise their BSSID, so after a handful of
             * scans every slot held a MAC that no longer exists and the AP the
             * user was switching to was never cached. mwWpaPrepare() then read
             * "no RSN" for a WPA2 AP, the association request went out without
             * the RSN IE, the AP never started the 4-way handshake and the
             * port stayed closed - measured 2026-10-31 13:56: assoc.status=0,
             * assoc.aid=0xc010, port.open=0, wpa.installed=0, DHCP stuck on
             * 169.254.x.
             */
            if (fSoftc.ieCount < MW8897_IE_CACHE_SLOTS) {
                slot = fSoftc.ieCount++;
            } else {
                slot = fSoftc.ieNext % MW8897_IE_CACHE_SLOTS;
                fSoftc.ieNext = (fSoftc.ieNext + 1) % MW8897_IE_CACHE_SLOTS;
            }
        }
        if (slot < MW8897_IE_CACHE_SLOTS) {
            IEEE80211_ADDR_COPY(fSoftc.ieBssid[slot], bss);
            fSoftc.ieRsn[slot] = hasRsn ? 1 : 0;
            fSoftc.ieLen[slot] = (UInt16)ielen;
            memcpy(fSoftc.ieBuf[slot], bss + 19, ielen);
        }
    }

    mbuf_t m = NULL;
    unsigned int maxChunks = 1;
    if (mbuf_allocpacket(MBUF_WAITOK, total, &maxChunks, &m) != 0 || m == NULL) {
        MWLOG("feed: mbuf_allocpacket(%u) failed", total);
        return;
    }
    mbuf_setlen(m, total);
    mbuf_pkthdr_setlen(m, total);

    UInt8 *p = (UInt8 *)mbuf_data(m);
    if (p == NULL) {
        mbuf_freem(m);
        return;
    }
    bzero(p, total);

    /* 802.11 header: management / beacon, broadcast DA, BSSID as SA and BSSID. */
    p[0] = 0x80;
    memset(p + 4, 0xFF, 6);
    memcpy(p + 10, bss, 6);
    memcpy(p + 16, bss, 6);

    UInt16 interval = *(const UInt16 *)(bss + 15);
    UInt16 cap      = *(const UInt16 *)(bss + 17);
    memcpy(p + 32, &interval, 2);          /* timestamp stays zero */
    memcpy(p + 34, &cap, 2);
    memcpy(p + 36, bss + 19, ielen);

    struct ieee80211_node *ni =
        ieee80211_find_rxnode(ic, (const struct ieee80211_frame *)p);
    if (ni == NULL) {
        mbuf_freem(m);
        return;
    }

    struct ieee80211_rxinfo rxi;
    bzero(&rxi, sizeof(rxi));
    /*
     * Same normalisation as the live refresh: net80211 keeps 100 + dBm, and the
     * overlay converts back when it reports the scan result. The descriptor
     * byte is a magnitude (48 for -48 dBm) on this firmware, but accept the
     * signed form too in case a build reports it that way.
     */
    {
        const int mag = (int)rssi;
        const int dbm = (mag > 128) ? (int)(SInt8)mag : -mag;
        rxi.rxi_rssi = mwNormRssi(dbm);
    }
    /*
     * Channel for the synthetic beacon.
     *
     * ieee80211_recv_beacon() rejects a frame whose rxi_chan differs from the
     * beacon's own DS Parameter IE (ieee80211_input.c:1838), so this cannot just
     * be the scan descriptor's channel. But leaving it at 0 (the old code)
     * leaves the node's channel to whatever the IE walk produces, and a 5GHz
     * AP that carries no DS Parameter IE keeps the channel of the previous BSS.
     *
     * Measured 2026-10-31: test was listed by airportd on channel 165 while the
     * node we fed carried chan=6, so mwAssociate() put channel 6 in the
     * association request and the AP answered status 18
     * (ASSOC_REJECTED_TEMPORARILY) on every attempt - while networksetup
     * reported "Could not find network" because the BSSID it could use never
     * matched.
     *
     * Preference: DS Parameter Set, then HT Operation's primary channel (the
     * 5GHz case), then the scan descriptor's channel as last resort.
     */
    UInt8 dsChan = 0, htChan = 0;
    {
        const UInt8 *q = bss + 19;
        UInt32 left = ielen;
        while (left >= 2) {
            const UInt8 id = q[0], l = q[1];
            if ((UInt32)l + 2 > left)
                break;
            if (id == 3 && l >= 1) {
                dsChan = q[2];
            } else if (id == 61 && l >= 1) {
                htChan = q[2];          /* HT Operation: primary channel */
            }
            q += 2 + l;
            left -= 2 + l;
        }
    }
    const UInt8 useChan = dsChan ? dsChan : (htChan ? htChan : chan);
    rxi.rxi_chan = useChan;
    ieee80211_inputm(ifp, m, ni, &rxi, NULL);
    ieee80211_release_node(ic, ni);

    /*
     * getSCAN_RESULT() reports asr_bssid straight from ni->ni_bssid, and
     * CoreWLAN refuses to associate to a CWNetwork whose BSSID is nil
     * (measured: associateToNetwork: -> error -3912, bssid=(null)).
     *
     * The field comes out empty/wrong because beacons deliberately skip the
     * ieee80211_find_rxnode() path (ieee80211_needs_rxnode() returns 0 for
     * SUBTYPE_BEACON, ieee80211_node.c:1938) and that path is where the BSSID is
     * normally copied; ieee80211_recv_probe_resp() allocates the node without
     * it, and ieee80211_alloc_node() may inherit ic_bss->ni_bssid.
     *
     * A beacon's BSSID is addr3 by definition, and the descriptor's first six
     * bytes are that address, so assign it unconditionally rather than only when
     * the field is still zero.
     */
    struct ieee80211_node *created = ieee80211_find_node(ic, bss);
    if (created != NULL) {
        IEEE80211_ADDR_COPY(created->ni_bssid, bss);
        static int shown;
        if (shown < 6) {
            shown++;
            MWLOG("feed: node %02x:%02x:%02x:%02x:%02x:%02x bssid set to "
                  "%02x:%02x:%02x:%02x:%02x:%02x esslen=%u",
                  created->ni_macaddr[0], created->ni_macaddr[1],
                  created->ni_macaddr[2], created->ni_macaddr[3],
                  created->ni_macaddr[4], created->ni_macaddr[5],
                  created->ni_bssid[0], created->ni_bssid[1],
                  created->ni_bssid[2], created->ni_bssid[3],
                  created->ni_bssid[4], created->ni_bssid[5],
                  (unsigned)created->ni_esslen);
        }
    } else {
        MWLOG("feed: no node found for %02x:%02x:%02x:%02x:%02x:%02x",
              bss[0], bss[1], bss[2], bss[3], bss[4], bss[5]);
    }
}

/* ------------------------------------------------------------------ */
/* C3a: TX                                                            */
/* ------------------------------------------------------------------ */

/*
 * TX write-pointer arithmetic. Copied from P3's TxRingArith.h, which is the
 * shipped, host-unit-tested version of mwifiex's rule
 * (pcie.c mwifiex_pcie_send_data):
 *
 *   wrptr += BIT(16);
 *   if ((wrptr & 0x03FF0000) == num_buffs << 16)
 *           wrptr = ((wrptr & BIT(26)) ^ BIT(26));
 *
 * The rollover branch *replaces* the pointer, so the index field goes back to 0
 * rather than walking past the end of the 32-slot ring.
 */
static const UInt32 kMwTxMask        = 0x03ff0000u;
static const UInt32 kMwTxRolloverInd = 0x04000000u;
static const UInt32 kMwTxSlotStep    = 0x00010000u;

static inline UInt32
mwTxRingIndex(UInt32 wr)
{
    return (wr >> 16) & 0x3ffu;
}

static inline UInt32
mwTxRingNext(UInt32 wr, UInt32 numBuffs)
{
    wr += kMwTxSlotStep;
    if ((wr & kMwTxMask) == (numBuffs << 16))
        wr = (wr & kMwTxRolloverInd) ^ kMwTxRolloverInd;
    return wr;
}

/*
 * TX ring bookkeeping, ported from mwifiex's PCIe data path (pcie.c:1312-1509,
 * pcie.h:238-288). The 8897 encodings are mwifiex's own: mwifiex_reg_8897 has
 * tx_mask = 0x03FF0000, tx_start_ptr = 16, tx_rollover_ind = BIT(26), and
 * tx_rdptr = PCIE_RD_DATA_PTR_Q0_Q1 (0xC08C) - which is exactly what P3's
 * TxRingArith.h derived.
 *
 * This replaces "submit one frame, then sleep until the firmware's read pointer
 * moves". That loop cost one 2 ms IOSleep per frame at best (~430-500 frames/s,
 * the 482 KB/s ceiling measured 2026-10-31) and never left more than a single
 * frame in the ring, so the firmware had nothing to aggregate into A-MPDUs.
 */

/* mwifiex_pcie_txbd_empty (pcie.h:251-258, 8897 branch). */
bool
Marvell8897::mwTxBdEmpty(UInt32 rd)
{
    return ((fSoftc.txWr & kMwTxMask) == (rd & kMwTxMask)) &&
           ((fSoftc.txWr & kMwTxRolloverInd) == (rd & kMwTxRolloverInd));
}

/* mwifiex_pcie_txbd_not_full (pcie.h:277-284, 8897 branch). */
bool
Marvell8897::mwTxBdNotFull()
{
    const UInt32 rd = fSoftc.txRd;
    return ((fSoftc.txWr & kMwTxMask) != (rd & kMwTxMask)) ||
           ((fSoftc.txWr & kMwTxRolloverInd) == (rd & kMwTxRolloverInd));
}

// pcie.c:1312-1391. Reclaim only the prefix actually consumed. A
// concurrent submitter must never publish between sampling and retirement.
static inline UInt64
mwNowUs()
{
    uint64_t absolute, nanos;
    clock_get_uptime(&absolute);
    absolutetime_to_nanoseconds(absolute, &nanos);
    return nanos / 1000;
}

void
Marvell8897::mwTxReclaim()
{
    if (!fSoftc.chPtrLock || !fSoftc.txRing || fSoftc.radioDegraded ||
        fSoftc.resumeReinit || fSoftc.commands.stopped) return;
    IOLockLock(fSoftc.chPtrLock);
    const UInt32 packed = hwRead(MW8897_RX_WR_PTR);
    const UInt32 rd = packed & MwTxBits;
    const UInt32 n = mwTxDistance(fSoftc.txRd, rd);
    const UInt32 outstanding = mwTxDistance(fSoftc.txRd, fSoftc.txWr);
    if (packed == 0xffffffffu || outstanding > MwRingDepth || n > outstanding) {
        ++fSoftc.irq.badTxPtr;
    } else if (n) {
        // Each fixed DMA slot becomes reusable at the same point Linux
        // unmaps its skb. The next producer overwrites all descriptor fields.
        const UInt64 reclaimed = mwNowUs();
        const UInt32 first = mwTxRingIndex(fSoftc.txRd);
        for (UInt32 i = 0; i < n; ++i)
            fSoftc.sta.complete((first + i) % MwRingDepth, reclaimed);
        fSoftc.txRd = rd;
        ++fSoftc.txReclaims;
        fSoftc.irq.reclaimed += n;
    }
    IOLockUnlock(fSoftc.chPtrLock);
}

// Called with chPtrLock. Data notifications must never ring the command
// doorbell: that re-executes the previous SCRATCH_0/1/2 transaction.
void
Marvell8897::mwTxBeginBatch(bool eapol)
{
    // Preserve the Surface single-frame handshake pre-wake, using
    // pcie.c:652 fw_status rather than the command doorbell. The original
    // settling interval is limited to EAPOL, not ordinary idle data.
    if (eapol) {
        hwWrite(MW8897_SCRATCH_3, MW8897_FW_READY);
        IODelay(200);
        ++fSoftc.txWakes;
    }
    fSoftc.txBatchOpen = true;
}

bool
Marvell8897::mwTxKick()
{
    if (!fSoftc.chPtrLock) return false;
    IOLockLock(fSoftc.chPtrLock);
    const bool notify = fSoftc.txBatchOpen && !fSoftc.resumeReinit &&
                        !fSoftc.commands.stopped && !fSoftc.radioDegraded;
    if (notify) {
        hwWrite(MW8897_CPU_INT_EVENT, MW8897_CPU_INTR_DNLD_RDY);
        ++fSoftc.txKicks;
    }
    fSoftc.txBatchOpen = false;
    IOLockUnlock(fSoftc.chPtrLock);
    return notify;
}

void
Marvell8897::mwRunTx()
{
    if (!fSoftc.txPending || !fSoftc.txBudget || !fSoftc.txRing ||
        !mwDataAllowed() || !mwTxBdNotFull() || !fSoftc.ic.ic_bss ||
        !fSoftc.ic.ic_bss->ni_port_valid ||
        fSoftc.ic.ic_state != IEEE80211_S_RUN) return;
    IOCommandGate *gate = getMainCommandGate();
    if (!gate || !__atomic_exchange_n(&fSoftc.txPending, 0u, __ATOMIC_ACQ_REL)) return;
    ++fSoftc.irq.retries;
    if (gate->attemptAction(&Marvell8897::mwStartThunk, this, NULL, NULL, NULL)
        != kIOReturnSuccess) {
        ++fSoftc.sta.gateBusy;
        __atomic_store_n(&fSoftc.txPending, 1u, __ATOMIC_RELEASE);
    }
}

/*
 * Queue one 802.3 frame for the firmware.
 *
 * Wire format unchanged from P3 (the only shape that has carried traffic on
 * this machine):
 *   buffer: [u16 total][u16 type=0 DATA][txpd 20B][pad][802.3 frame]
 *   BD    : paddr, len=frag_len=total, offset=0, flags=FIRST|LAST
 * What changed is the cost per frame: the buffer and its DMA address are
 * permanent (slot `idx` of txBufs), the write pointer is published without
 * waiting for the firmware, and the doorbell is deferred to mwTxKick() at the
 * end of the burst.
 */
bool
Marvell8897::hwTxSend(const UInt8 *eth, UInt32 len, UInt8 priority, UInt32 frames,
                    UInt32 epoch, UInt8 delay, UInt8 acks, UInt64 ackSum, UInt32 msduBytes)
{
    /* The rings are owned by the resume re-init until it finishes. */
    if (fSoftc.resumeReinit || fSoftc.radioDegraded)
        return false;
    if (eth == NULL || fSoftc.txRing == NULL || fSoftc.txBufs == NULL ||
        fSoftc.regs == NULL)
        return false;
    static_assert(MwTxAggregateBytes + sizeof(MwTxPd) + MW8897_INTF_HDR <= MW8897_TX_DMA,
                  "A-MSDU must fit a DMA slot");
    if (len > MW8897_TX_DMA - sizeof(MwTxPd) - MW8897_INTF_HDR)
        return false;

    /*
     * Ring space is the flow-control rule (mwifiex txbd_not_full): a slot is
     * reused only after the firmware's read pointer passed it, so the driver
     * can never rewrite a descriptor the chip still owns. 32 slots in flight is
     * the hard bound AGENTS.md rule 11 asks for, and unlike the old frame
     * credit it cannot cap throughput below the radio.
     */
    if (fSoftc.commands.stopped) return false;
    if (mwFwAsleep()) {
        if (!mwWakeCard()) return false;
        ++fSoftc.txWakes;
    }
    if (!mwTxBdNotFull()) mwTxReclaim();
    if (!mwTxBdNotFull()) {
        fSoftc.txRingFull++;
        fSoftc.txPending = 1;
        static int toldFull;
        if (toldFull < 3) {
            toldFull++;
            MWLOG("tx: ring full (rd=0x%08x wr=0x%08x), frame refused",
                  fSoftc.txRd, fSoftc.txWr);
        }
        return false;
    }

    /*
     * EAPOL is not ordinary traffic: if it is refused the link can never come
     * up, and DHCP/ARP retransmits are exactly what would starve the main
     * allowance during network switching. It draws from its own smaller one, so
     * the handshake always has frames left.
     */
    const bool isEapol = (frames == 1 && len >= 14 && eth[12] == 0x88 && eth[13] == 0x8e);
    if (isEapol) {
        if (fSoftc.eapolBudget == 0) {
            static int toldEapol;
            if (toldEapol == 0) {
                toldEapol = 1;
                MWLOG("tx: EAPOL budget of %u frames exhausted for this boot",
                      (unsigned)MW8897_EAPOL_BUDGET);
            }
            return false;
        }
    } else {
        if (!frames || frames > MW8897_TX_BURST || fSoftc.txBudget < frames) {
            static int told;
            if (told == 0) {
                told = 1;
                MWLOG("tx: submissions for this second exhausted (%u), refusing "
                      "until the next refill", (unsigned)MW8897_TX_BUDGET);
            }
            return false;
        }
    }

    /*
     * One submit at a time.
     *
     * EAPOL frames go out from the RX service thread (mwWpaHandleEapol) while
     * data is submitted from the output task, and both share txWr and the
     * descriptor ring. chPtrLock already serialises the 0xC05C
     * read-modify-write, so it is extended over slot allocation, the descriptor
     * write and the pointer publish - one critical section, like mwifiex's
     * card->tx_lock around mwifiex_pcie_send_data().
     *
     * Two frames sent without it could pick the same slot (both read txWr
     * before either advances it): one descriptor written twice, two frames
     * counted, one frame lost - and the ring's accounting never recovers.
     */
    if (fSoftc.chPtrLock)
        IOLockLock(fSoftc.chPtrLock);

    const UInt32 idx = mwTxRingIndex(fSoftc.txWr);
    if (idx >= MW8897_MAX_TXRX_BD || !mwTxBdNotFull() || fSoftc.radioDegraded ||
        !fSoftc.regs || MW8897_TX_RX_PTR + 4 > (UInt32)fSoftc.regLen ||
        fSoftc.commands.stopped || fSoftc.resumeReinit ||
        !fSoftc.sta.active(epoch) ||
        (!isEapol && (!mwDataAllowed() ||
         !fSoftc.assocAid || !fSoftc.ic.ic_bss || !fSoftc.ic.ic_bss->ni_port_valid))) {
        if (fSoftc.chPtrLock) IOLockUnlock(fSoftc.chPtrLock);
        fSoftc.txPending = 1;
        return false;
    }
    UInt8 *pool = (UInt8 *)fSoftc.txBufs->getBytesNoCopy();
    if (pool == NULL) {
        if (fSoftc.chPtrLock)
            IOLockUnlock(fSoftc.chPtrLock);
        return false;
    }
    UInt8 *raw = pool + idx * MW8897_TX_DMA;
    const UInt32 pa = (UInt32)(fSoftc.txBufsAddr
                               ? fSoftc.txBufsAddr
                               : fSoftc.txBufs->getPhysicalAddress()) +
                      idx * MW8897_TX_DMA;

    /*
     * mwifiex aligns the payload after TxPD to MWIFIEX_DMA_ALIGN_SZ (64):
     *   pad = (64 - ((unsigned long)skb->data & 63)) & 63;
     *   tx_pkt_offset = sizeof(txpd) + pad;
     * (decl.h:23, sta_tx.c:45-96). The slot address is fixed now, so `pad`
     * depends only on the slot - cheaper to compute, identical on the wire.
     */
    const UInt32 txpdLen = sizeof(MwTxPd);
    const UInt32 base = (UInt32)(pa + MW8897_INTF_HDR + txpdLen);
    // 11n_aggr.c reserves exactly the bus header and TxPD for aggregates.
    const UInt32 pad = frames > 1 ? 0 : (MW8897_DMA_ALIGN -
                        (base & (MW8897_DMA_ALIGN - 1))) &
                       (MW8897_DMA_ALIGN - 1);
    const UInt32 payloadOff = MW8897_INTF_HDR + txpdLen + pad;
    const UInt32 total = payloadOff + len;
    if (total > MW8897_TX_DMA) {
        if (fSoftc.chPtrLock)
            IOLockUnlock(fSoftc.chPtrLock);
        return false;
    }

    /* Only the header and the alignment padding need clearing; the payload is
     * overwritten by the copy below. */
    memset(raw, 0, payloadOff);
    *(UInt16 *)(raw + 0) = (UInt16)total;
    *(UInt16 *)(raw + 2) = MW8897_TYPE_DATA;

    MwTxPd *pd = (MwTxPd *)(raw + MW8897_INTF_HDR);
    pd->bss_type      = 0;                    /* STA */
    pd->bss_num       = 0;
    pd->tx_pkt_length = (UInt16)len;
    pd->tx_pkt_offset = (UInt16)(txpdLen + pad);
    pd->tx_pkt_type   = frames > 1 ? 0xe6 : 0;
    pd->tx_control    = 0;
    pd->priority      = priority;
    pd->flags         = 0;
    pd->reserved[0]   = delay; // sta_tx.c pkt_delay_2ms, txpd byte 14
    memcpy(raw + payloadOff, eth, len);
    __sync_synchronize();

    MwPfuDesc *d = (MwPfuDesc *)((UInt8 *)fSoftc.txRing->getBytesNoCopy() +
                                 idx * MW8897_TXRX_BD_SIZE);
    d->paddr    = pa;
    d->len      = (UInt16)total;
    d->frag_len = (UInt16)total;
    d->offset   = 0;
    d->flags    = MW8897_TX_BD_FLAGS;
    __sync_synchronize();

    if (isEapol) --fSoftc.eapolBudget;
    else fSoftc.txBudget -= frames;
    const UInt64 posted = mwNowUs();
    fSoftc.link.txBytes += msduBytes ? msduBytes : len;
    fSoftc.link.txPackets += frames;
    fSoftc.sta.account(idx, mwAc(priority), (UInt8)frames, posted, acks, ackSum);
    fSoftc.sta.transferred(posted / 1000);
    fSoftc.txWr = mwTxRingNext(fSoftc.txWr, MW8897_MAX_TXRX_BD);

    mwTxBeginBatch(isEapol);
    fSoftc.regs[MW8897_TX_RX_PTR / 4] = fSoftc.txWr | (fSoftc.rxRd & 0x7ff);
    // pcie.c:1492: serialize the posted producer update via BAR offset 0.
    (void)hwRead(0);
    if (fSoftc.chPtrLock)
        IOLockUnlock(fSoftc.chPtrLock);

    fSoftc.txSent++;
    fSoftc.txConsecFail = 0;
    return true;
}

// airportd supplies Ethernet on if_snd. Firmware owns 802.11 encapsulation,
// encryption and sequence numbers. Never send data past a closed local port.
bool
Marvell8897::mwTxDataFrame(mbuf_t m, MwTxPacket &p)
{
    if (!m || !fSoftc.macValid || IEEE80211_ADDR_EQ(etheranyaddr, fSoftc.mac))
        return false;
    const size_t len = mbuf_pkthdr_len(m);
    if (len < 14 || len > sizeof(p.eth) || mbuf_copydata(m, 0, len, p.eth))
        return false;
    // Firmware 802.3 source becomes addr2. EAPOL uses the HAL bypass queue.
    if (p.eth[12] == 0x88 && p.eth[13] == 0x8e) return false;
    memcpy(p.eth + 6, fSoftc.mac, 6);
    p.len = (UInt16)len;
    p.tid = fSoftc.wmmIe ? mwStaPriority(p.eth, p.len) : 0;
    p.enqueuedUs = mwNowUs();
    return true;
}

IOReturn
Marvell8897::mwStartTask()
{
    struct ieee80211com *ic = &fSoftc.ic;
    struct _ifnet *ifp = &ic->ic_ac.ac_if;
    MwTxBatch *q = fSoftc.txWork;
    MwSta &sta = fSoftc.sta;
    const UInt32 epoch = sta.session();
    if (!q || !ifp->if_snd.queue || !fSoftc.attached || !fSoftc.radioUp || fSoftc.radioDegraded ||
        fSoftc.resumeReinit || fSoftc.commands.stopped)
        return kIOReturnSuccess;
    if (q->epoch != epoch) {
        sta.discarded += q->depth + q->heldValid;
        q->reset(epoch);
        sta.queued = 0;
    }
    if (!sta.active(epoch) || !fSoftc.assocAid ||
        ic->ic_state != IEEE80211_S_RUN || !ic->ic_bss ||
        !ic->ic_bss->ni_port_valid || sta.paused || ifq_is_oactive(&ifp->if_snd)) {
        if (fSoftc.assocAid) fSoftc.txPending = 1;
        return kIOReturnSuccess;
    }

    ++fSoftc.txOutCalls;
    const UInt64 notice = __atomic_exchange_n(&sta.wakeUs, 0, __ATOMIC_ACQ_REL);
    const UInt64 entered = mwNowUs();
    if (notice && entered >= notice) {
        ++sta.wakeCount;
        sta.wakeWaitUs += (UInt32)(entered - notice);
    }
    const UInt64 now = entered / 1000;
    if (fSoftc.txLastCallMs && now >= fSoftc.txLastCallMs) {
        const UInt64 gap = now - fSoftc.txLastCallMs;
        if (gap > fSoftc.txGapMaxMs) fSoftc.txGapMaxMs = gap;
        fSoftc.txGapSumMs += gap;
        ++fSoftc.txGapCount;
    }
    fSoftc.txLastCallMs = now;
    IOLockLock(fSoftc.chPtrLock);
    const MwWmm policy = fSoftc.txWmm;
    UInt32 flight[4];
    memcpy(flight, sta.acFlight, sizeof(flight));
    IOLockUnlock(fSoftc.chPtrLock);

    // main.c:796, wmm.c:808. Fill persistent queues before choosing the
    // highest eligible stream. The pool is shared by all four ACs.
    UInt32 pulled = 0;
    for (; pulled < MW8897_TX_BURST && sta.active(epoch) && q->ready(flight); ++pulled) {
        MwTxPacket &p = q->packets[q->freeHead];
        if (q->heldValid) {
            p = q->held;
            q->heldValid = false;
        } else {
            mbuf_t m = ifq_dequeue(&ifp->if_snd);
            if (!m) break;
            const bool ok = mwTxDataFrame(m, p);
            mbuf_freem(m);
            if (!ok) {
                ++fSoftc.txDropped;
                ++fSoftc.txEncapFail;
                if (ifp->netStat) ++ifp->netStat->outputErrors;
                continue;
            }
        }
        const UInt8 tid = p.tid, ac = mwAc(tid);
        if (!q->accepts(ac, flight)) {
            q->held = p;
            q->heldAc = ac;
            q->heldValid = true;
            ++sta.acStops[ac];
            break;
        }
        // wmm.h:29: the downgraded queue index is not the packet priority.
        sta.ba.queue[tid] = mwWmmTid(policy, tid);
        q->push(sta.ba.queue[tid], ac);
        // Count newly queued MSDUs, never DMA attempts or retries.
        if (tid < MW8897_BA_FIRST_VOICE_TID && fSoftc.txHt && !(p.eth[0] & 1)) {
            UInt8 &n = fSoftc.sta.ba.packets[tid];
            if (!n) {
                uint64_t baUptime, baNanos;
                clock_get_uptime(&baUptime);
                absolutetime_to_nanoseconds(baUptime, &baNanos);
                sta.ba.threshold[tid] = mwBaThreshold(baNanos);
            }
            if (n <= sta.ba.threshold[tid]) ++n;
            if (n > sta.ba.threshold[tid]) fSoftc.sta.ba.seen |= 1u << tid;
        }
        if (q->depth > sta.peak) sta.peak = q->depth;
    }
    sta.queued = q->depth + q->heldValid;
    if (!pulled) ++fSoftc.txFound0;
    else if (pulled == 1) ++fSoftc.txFound1;
    else ++fSoftc.txFoundN;

    UInt32 sent = 0;
    for (unsigned turn = 0; turn < MW8897_TX_BURST && q->mask &&
         sent < MW8897_TX_BURST && fSoftc.txBudget && sta.active(epoch) &&
         !sta.paused && ic->ic_state == IEEE80211_S_RUN; ++turn) {
        if (!mwTxBdNotFull()) mwTxReclaim();
        if (!mwTxBdNotFull()) { ++fSoftc.txRingFull; break; }
        const UInt8 queue = mwWmmPick(policy, q->mask);
        if (queue >= 8) break;
        MwTxPacket &p = q->packets[q->head[queue]];
        const UInt8 tid = p.tid;
        const UInt32 bit = 1u << tid;
        UInt16 next = p.next;
        UInt32 count = 1, used = 0, msduBytes = p.len;
        UInt8 acks = p.pureAck() ? 1 : 0;
        UInt64 ackSum = acks ? p.enqueuedUs : 0;
        const UInt16 limit = fSoftc.txAmsduLimit;
        if (next != MwTxNone && tid < MW8897_BA_FIRST_VOICE_TID &&
            fSoftc.txHt && fSoftc.txAmsduOn && limit && !(sta.ba.guarded & sta.ba.live & bit) &&
            (!(fSoftc.sta.ba.live & bit) || (fSoftc.sta.ba.nested & bit))) {
            used = mwTxAppend(q->aggregate, 0, limit, p);
            while (used && next != MwTxNone &&
                   sent + count < MW8897_TX_BURST && count < fSoftc.txBudget) {
                const MwTxPacket &part = q->packets[next];
                if (part.tid != tid) break;
                const UInt32 n = mwTxAppend(q->aggregate, used, limit, part);
                if (!n) break;
                if (part.pureAck()) { ++acks; ackSum += part.enqueuedUs; }
                used = n;
                msduBytes += part.len;
                next = part.next;
                ++count;
            }
        }
        UInt32 ethLen = p.len;
        if (ethLen < 60) {
            memset(p.eth + ethLen, 0, 60 - ethLen);
            ethLen = 60;
        }
        const UInt64 age = (mwNowUs() - p.enqueuedUs) / 1000;
        const UInt8 delay = (UInt8)((age > 510 ? 510 : age) >> 1); // wmm.c:1060
        if (!hwTxSend(count > 1 ? q->aggregate : p.eth, count > 1 ? used : ethLen,
                      tid, count, epoch, delay, acks, ackSum, msduBytes)) {
            ++sta.requeues; // original MSDUs remain at the head, no double encap
            break;
        }
        if (p.expectsAck()) {
            const UInt64 now = mwAbsMs();
            sta.linkWatch.submitted(now, tid);
            if (sta.ba.live & bit) sta.baWatch.submitted(now, tid);
        }
        if (!sta.logged) {
            sta.logged = 1;
            const UInt8 *sa = p.eth + 6;
            fSoftc.txSourceCheck = IEEE80211_ADDR_EQ(sa, fSoftc.mac) ? 1 : 2;
            MWLOG("tx: onair source from TxPD a2=%02x:%02x:%02x:%02x:%02x:%02x",
                  sa[0], sa[1], sa[2], sa[3], sa[4], sa[5]);
        }
        q->commit(queue, mwAc(tid), count);
        sent += count;
        if (count > 1) {
            if (count > sta.maxAggregate) sta.maxAggregate = count;
            ++fSoftc.txAggregates;
            fSoftc.txSubframes += count;
        }
        if (ifp->netStat) ifp->netStat->outputPackets += count;
    }
    sta.queued = q->depth + q->heldValid;
    if (sent) {
        ++fSoftc.txBatches;
        mwTxKick();
    }
    if (q->depth || q->heldValid || pulled == MW8897_TX_BURST)
        fSoftc.txPending = 1;
    return kIOReturnSuccess;
}

IOReturn
Marvell8897::mwStartThunk(OSObject *, void *arg0, void *, void *, void *)
{
    Marvell8897 *self = static_cast<Marvell8897 *>(arg0);
    return self ? self->mwStartTask() : kIOReturnBadArgument;
}

void
Marvell8897::mwStart(struct _ifnet *ifp)
{
    // main.c:796-820. if_snd owns the mbuf. Coalesce submissions;
    // only the worker enters the network gate and touches the WMM queues.
    if (!ifp || !fSoftc.attached || !fSoftc.txRing || fSoftc.serviceStop) return;
    UInt64 empty = 0;
    __atomic_compare_exchange_n(&fSoftc.sta.wakeUs, &empty, mwNowUs(), false,
                                __ATOMIC_RELEASE, __ATOMIC_RELAXED);
    if (!__atomic_exchange_n(&fSoftc.txPending, 1u, __ATOMIC_ACQ_REL)) mwSignalWork();
}

/*
 * net80211 state machine override.
 *
 * Why this exists: in this tree ieee80211_new_state() is a macro that calls
 * ic_newstate and nothing else (proto.h:130), so the driver handler is the only
 * place that can move ic_state. The firmware scan itself runs on the radio
 * thread - see hwScan() - and the BSS list it produces lives in ic->ic_tree, so
 * this hook deliberately does no device I/O: it only keeps ic_state where
 * AirportMarvell::setSCAN_REQ can pass its "ic_state <= IEEE80211_S_INIT" gate
 * and the cached results stay readable by getSCAN_RESULT.
 *
 * All other states go to the original net80211 handler unchanged.
 */
int
Marvell8897::mwNewState(struct ieee80211com *ic, enum ieee80211_state nstate, int arg)
{
    Marvell8897 *self = sMwInstance;
    if (self == NULL)
        return 0;

    /*
     * Bounded diagnostic: every state transition, first 80 only.
     *
     * Raised from 20 on 2026-10-29: a single airportd join attempt burns four
     * transitions (DISASSOCIATE -> INIT -> SCAN, then S_AUTH/S_ASSOC), so the
     * original cap was exhausted by background traffic before the interesting
     * transition happened - which is why the 10:39 join timeout looked like
     * "no state changes at all" in the log.
     */
    {
        static int shown;
        if (shown < 80) {
            shown++;
            MWLOG("newstate: %d -> %d (arg %d) esslen=%u",
                  (int)ic->ic_state, (int)nstate, arg,
                  (unsigned)ic->ic_des_esslen);
        }
    }

    /*
     * C2a: net80211 wants to authenticate to the BSS it just selected. The
     * firmware performs auth+assoc in one 802_11_ASSOCIATE command (P3
     * Marvell8897.cpp:3667-3804), and that command must not run on airportd's
     * ioctl thread, so it is queued on a one-shot thread. The default handler
     * still runs, exactly as iwn_newstate() does for S_AUTH before calling
     * sc_newstate (ItlIwn.cpp:1910-1922).
     */
    if (nstate == IEEE80211_S_AUTH) {
        const int ret = self->fSoftc.savedNewState
                            ? self->fSoftc.savedNewState(ic, nstate, arg) : 0;
        if (!self->fSoftc.assocPending &&
            self->fSoftc.radioUp && !self->fSoftc.radioDegraded) {
            self->fSoftc.assocGeneration = __atomic_load_n(&self->fSoftc.joinGeneration, __ATOMIC_ACQUIRE);
            self->fSoftc.assocPending = 1;
            thread_t th = NULL;
            const kern_return_t kr =
                kernel_thread_start(&Marvell8897::hwAssocThreadEntry, self, &th);
            if (kr == KERN_SUCCESS) {
                thread_deallocate(th);
                MWLOG("newstate: S_AUTH -> 802_11_ASSOCIATE queued");
            } else {
                self->fSoftc.assocPending = 0;
                MWLOG("newstate: S_AUTH -> thread start failed 0x%x", kr);
            }
        }
        return ret;
    }

    if (nstate != IEEE80211_S_SCAN)
        return self->fSoftc.savedNewState ? self->fSoftc.savedNewState(ic, nstate, arg) : 0;

    /*
     * A scan request with a desired SSID means the user picked a network:
     * net80211 is waiting for scan results so it can choose a BSS and move to
     * AUTH (this is what ieee80211_end_scan() does). That needs a fresh firmware
     * scan, which must not run here, so it goes to a one-shot thread.
     */
    if (ic->ic_des_esslen > 0) {
        ic->ic_state = IEEE80211_S_SCAN;
        /*
         * end_scan itself asks for S_SCAN when it declines (it calls
         * ieee80211_next_scan()), and that reaches this hook from inside the
         * join thread. Starting another firmware scan right there would loop
         * the join thread through full scans as long as match_bss keeps
         * refusing the BSS. One refusal per MW8897_DECLINE_BACKOFF_MS is
         * enough: airportd re-issues the join on its own ~10 s timer, and the
         * reason was already logged by mwLogJoinCandidates().
         */
        if (self->fSoftc.joinDeclinedAt != 0 &&
            (mwAbsMs() - self->fSoftc.joinDeclinedAt) < MW8897_DECLINE_BACKOFF_MS) {
            MWLOG("newstate: S_SCAN after a declined end_scan, not rescanning "
                  "for %u ms", (unsigned)MW8897_DECLINE_BACKOFF_MS);
            return 0;
        }
        self->fSoftc.joinDeclinedAt = 0;
        MWLOG("newstate: S_SCAN -> join requested for \"%.*s\"",
              (int)ic->ic_des_esslen, (const char *)ic->ic_des_essid);
        if (self->fSoftc.assocAid != 0) {
            self->fSoftc.swRequests++;
            self->mwTrace("switch requested");
        }
        return self->hwStartJoinThread() ? 0 : 0;
    }

    /*
     * Never run the firmware scan on this thread. This hook is reached from
     * airportd's ioctl thread and a scan blocks for seconds on command
     * timeouts; doing it inline stalled the workloop in the first C1 attempt.
     *
     * But it does have to happen: a plain (target-less) scan is how airportd
     * learns which networks exist, and ic_tree used to be refreshed ONLY when a
     * join triggered a scan. Measured 2026-10-29 19:06:
     * `networksetup -setairportnetwork en4 "test"` answered "Could not
     * find network" for an AP that was on the air, and there was no way to
     * switch access points without a reboot. So queue the same firmware scan the
     * join path uses, minus end_scan (a plain scan must not start a join).
     */
    ic->ic_state = IEEE80211_S_SCAN;
    self->fSoftc.scanWanted = 1;
    self->mwSignalWork();
    return 0;
}

/*
 * Windows-driver batch, item 1/2: boot-arg parsing and PS_MODE_ENH.
 *
 * docs/WINDOWS-DRIVER-RE.md §3.1/§3.2. The Windows driver never lets the chip
 * stay in its own power-save state after association; our HAL had no PSM code
 * at all, and the post-assoc HostCmd deadlock (0x0003/0x0024/0x0006 all timing
 * out) is exactly what a sleeping firmware looks like. Every item is switchable
 * so a bad one can be isolated without a rebuild.
 */
/*
 * Switch observability, IORegistry variant.
 *
 * unified log on this machine intermittently loses an entire boot's kernel
 * messages, which made every switching experiment a guess. These counters and
 * the rolling string live on the PCI device, so `ioreg -l | grep mw8897`
 * always shows the last switch's steps.
 */
void
Marvell8897::mwPublishStatus()
{
    if (fSoftc.dev == NULL)
        return;
    fSoftc.dev->setProperty("mw8897.switch.requests",
                            (unsigned long long)fSoftc.swRequests, 32);
    fSoftc.dev->setProperty("mw8897.deauth.ok",
                            (unsigned long long)fSoftc.swDeauthOk, 32);
    fSoftc.dev->setProperty("mw8897.deauth.fail",
                            (unsigned long long)fSoftc.swDeauthFail, 32);
    fSoftc.dev->setProperty("mw8897.keyremove",
                            (unsigned long long)fSoftc.swKeyRemove, 32);
    fSoftc.dev->setProperty("mw8897.endscan.declined",
                            (unsigned long long)fSoftc.swEndDeclined, 32);
    fSoftc.dev->setProperty("mw8897.endscan.selected",
                            (unsigned long long)fSoftc.swEndSelected, 32);
    /*
     * TX ring counters (mwifiex model, 2026-11-01). `mw8897.tx.kicks` counts
     * DNLD_RDY doorbells, `mw8897.tx.batches` the bursts that carried at least
     * one frame: their ratio is the frames-per-doorbell the firmware sees, i.e.
     * how much it has to aggregate. `ringfull` rising while `reclaims` does not
     * is a firmware that stopped consuming; both rising is normal backpressure.
     */
    fSoftc.dev->setProperty("mw8897.tx.kicks",
                            (unsigned long long)fSoftc.txKicks, 32);
    /* Wakes are rare by design: they only happen when the sleep cookie says the
     * firmware is dozing. A number close to tx.kicks would mean the cookie is
     * unreadable and the old per-frame doorbell behaviour is back. */
    fSoftc.dev->setProperty("mw8897.tx.wakes",
                            (unsigned long long)fSoftc.txWakes, 32);
    fSoftc.dev->setProperty("mw8897.tx.stallkicks",
                            (unsigned long long)fSoftc.txStallKicks, 32);
    fSoftc.dev->setProperty("mw8897.tx.batches",
                            (unsigned long long)fSoftc.txBatches, 32);
    fSoftc.dev->setProperty("mw8897.tx.ringfull",
                            (unsigned long long)fSoftc.txRingFull, 32);
    fSoftc.dev->setProperty("mw8897.tx.reclaims",
                            (unsigned long long)fSoftc.txReclaims, 32);
    fSoftc.dev->setProperty("mw8897.tx.stalled",
                            (unsigned long long)(fSoftc.txStalled ? 1 : 0), 32);
    fSoftc.dev->setProperty("mw8897.tx.pending",
                            (unsigned long long)fSoftc.txPending, 32);
    fSoftc.dev->setProperty("mw8897.tx.wr",
                            (unsigned long long)fSoftc.txWr, 32);
    fSoftc.dev->setProperty("mw8897.tx.rd",
                            (unsigned long long)fSoftc.txRd, 32);
    fSoftc.dev->setProperty("mw8897.tx.sent",
                            (unsigned long long)fSoftc.txSent, 32);
    /*
     * Submission cadence: the interval between mwStartTask entries and how many
     * frames each entry found. `gapmax` in the tens of milliseconds with
     * `found1` dominating means if_start is one frame per call and the whole
     * uplink is paced by whatever calls it.
     */
    fSoftc.dev->setProperty("mw8897.tx.gapms.max",
                            (unsigned long long)fSoftc.txGapMaxMs, 32);
    fSoftc.dev->setProperty("mw8897.tx.gapms.avg",
                            (unsigned long long)(fSoftc.txGapCount
                                ? fSoftc.txGapSumMs / fSoftc.txGapCount : 0), 32);
    fSoftc.dev->setProperty("mw8897.tx.found0",
                            (unsigned long long)fSoftc.txFound0, 32);
    fSoftc.dev->setProperty("mw8897.tx.found1",
                            (unsigned long long)fSoftc.txFound1, 32);
    fSoftc.dev->setProperty("mw8897.tx.foundN",
                            (unsigned long long)fSoftc.txFoundN, 32);
    /* PSM: asleep-vs-awake tick counts since association. A large asleep share
     * on a link that is moving traffic is the answer to "why is it slow". */
    fSoftc.dev->setProperty("mw8897.ps.asleep",
                            (unsigned long long)fSoftc.psAsleepTicks, 32);
    fSoftc.dev->setProperty("mw8897.ps.awake",
                            (unsigned long long)fSoftc.psAwakeTicks, 32);
    fSoftc.dev->setProperty("mw8897.ps.cookie",
                            (unsigned long long)(fSoftc.sleepCookie
                                ? *(volatile UInt32 *)fSoftc.sleepCookie->getBytesNoCopy()
                                : 0), 32);
    /* ADDBA: requests seen vs responses the firmware accepted. reqs rising with
     * rsp.ok flat means the AP asks for A-MPDU and we fail to answer. */
    fSoftc.dev->setProperty("mw8897.addba.reqs",
                            (unsigned long long)fSoftc.addbaReqs, 32);
    fSoftc.dev->setProperty("mw8897.addba.rsp_ok",
                            (unsigned long long)fSoftc.addbaRspOk, 32);
    fSoftc.dev->setProperty("mw8897.addba.rsp_fail",
                            (unsigned long long)fSoftc.addbaRspFail, 32);
    /* Policy refusals (rxba gate) and the mode itself: refused rising with
     * rsp_ok stable and rxba=2 means the AP keeps asking on a gated TID and
     * the link is running on TID 0 aggregation only. */
    fSoftc.dev->setProperty("mw8897.addba.refused",
                            (unsigned long long)fSoftc.addbaRefused, 32);
    // Publish one fixed-size copy at the existing status cadence. Never
    // allocate or log on packet arrival. See tools/ba_diag.py for field order.
    OSData *baSnapshot = OSData::withBytes(fSoftc.baDiag, sizeof(fSoftc.baDiag));
    if (baSnapshot) {
        fSoftc.dev->setProperty("mw8897.ba.v1", baSnapshot);
        baSnapshot->release();
    }
    fSoftc.dev->setProperty("mw8897.ba.invalid",
                            (unsigned long long)fSoftc.baInvalidEvent, 32);
    fSoftc.dev->setProperty("mw8897.ba.timeoutOverride",
                            (unsigned long long)fSoftc.rxReorTimeoutMs, 32);
    fSoftc.dev->setProperty("mw8897.perf.PulseUs", (unsigned long long)fSoftc.rxPulseUs, 32);
    fSoftc.dev->setProperty("mw8897.perf.Direct", (unsigned long long)fSoftc.rxDirect, 32);
    fSoftc.dev->setProperty("mw8897.perf.Passes", (unsigned long long)fSoftc.rxPasses, 32);
    fSoftc.dev->setProperty("mw8897.perf.Full", (unsigned long long)fSoftc.rxFull, 32);
    fSoftc.dev->setProperty("mw8897.perf.Peak", (unsigned long long)fSoftc.rxPeak, 32);
    fSoftc.dev->setProperty("mw8897.perf.CopySaved", (unsigned long long)fSoftc.rxCopySaved, 32);
    fSoftc.dev->setProperty("mw8897.perf.Early", (unsigned long long)fSoftc.rxEarly, 32);
    fSoftc.dev->setProperty("mw8897.perf.WorkUs", (unsigned long long)fSoftc.rxWorkUs, 32);
    fSoftc.dev->setProperty("mw8897.perf.TxNoReply", fSoftc.txBaNoReply, 32);
    fSoftc.dev->setProperty("mw8897.perf.TxRejected", fSoftc.txBaRejected, 32);
    fSoftc.dev->setProperty("mw8897.perf.TxRetries", fSoftc.txBaRetries, 32);
    fSoftc.dev->setProperty("mw8897.perf.ScanReady", (UInt32)mwWpaScanReady(), 32);
    fSoftc.dev->setProperty("mw8897.perf.ScanDeferred", fSoftc.scanDeferrals, 32);
    const MwSta &sta = fSoftc.sta;
    fSoftc.dev->setProperty("mw8897.sta.epoch", (unsigned long long)sta.epoch, 32);
    fSoftc.dev->setProperty("mw8897.sta.queued", (unsigned long long)sta.queued, 32);
    fSoftc.dev->setProperty("mw8897.sta.inFlight", (unsigned long long)sta.inFlight, 32);
    fSoftc.dev->setProperty("mw8897.sta.peak", (unsigned long long)sta.peak, 32);
    fSoftc.dev->setProperty("mw8897.sta.requeues", (unsigned long long)sta.requeues, 32);
    fSoftc.dev->setProperty("mw8897.sta.discarded", (unsigned long long)sta.discarded, 32);
    fSoftc.dev->setProperty("mw8897.sta.done", (unsigned long long)sta.done, 32);
    fSoftc.dev->setProperty("mw8897.sta.initMask", (unsigned long long)sta.initMask, 32);
    fSoftc.dev->setProperty("mw8897.sta.streams", (UInt32)sta.streamLimit(), 32);
    fSoftc.dev->setProperty("mw8897.sta.wakeCount", sta.wakeCount, 32);
    fSoftc.dev->setProperty("mw8897.sta.wakeWaitUs", sta.wakeWaitUs, 32);
    fSoftc.dev->setProperty("mw8897.sta.ackCount", sta.ackCount, 32);
    fSoftc.dev->setProperty("mw8897.sta.ackQueueUs", sta.ackQueueUs, 32);
    fSoftc.dev->setProperty("mw8897.sta.ackDone", sta.ackDone, 32);
    fSoftc.dev->setProperty("mw8897.sta.ackDmaUs", sta.ackDmaUs, 32);
    fSoftc.dev->setProperty("mw8897.sta.gateBusy", sta.gateBusy, 32);
    fSoftc.dev->setProperty("mw8897.sta.reschedules", sta.reschedules, 32);
    fSoftc.dev->setProperty("mw8897.sta.baReplaced", sta.baReplaced, 32);
    fSoftc.dev->setProperty("mw8897.sta.maxAggregate", sta.maxAggregate, 32);
    fSoftc.dev->setProperty("mw8897.sta.stopBE", sta.acStops[0], 32);
    fSoftc.dev->setProperty("mw8897.sta.stopBK", sta.acStops[1], 32);
    fSoftc.dev->setProperty("mw8897.sta.stopVI", sta.acStops[2], 32);
    fSoftc.dev->setProperty("mw8897.sta.stopVO", sta.acStops[3], 32);
    fSoftc.dev->setProperty("mw8897.sta.fwApi", (unsigned long long)sta.fwApi, 32);
    fSoftc.dev->setProperty("mw8897.sta.txCap", (unsigned long long)sta.txCap, 32);
    fSoftc.dev->setProperty("mw8897.sta.fwLimit", (unsigned long long)sta.fwLimit, 32);
    fSoftc.dev->setProperty("mw8897.sta.power", (unsigned long long)sta.power, 32);
    fSoftc.dev->setProperty("mw8897.sta.minPower", (unsigned long long)sta.minPower, 32);
    fSoftc.dev->setProperty("mw8897.sta.maxPower", (unsigned long long)sta.maxPower, 32);
    fSoftc.dev->setProperty("mw8897.sta.badTlv", (unsigned long long)sta.badTlv, 32);
    fSoftc.dev->setProperty("mw8897.sta.wmmUpdates", (unsigned long long)sta.wmmUpdates, 32);
    fSoftc.dev->setProperty("mw8897.sta.pauseEvents", (unsigned long long)sta.pauseEvents, 32);
    fSoftc.dev->setProperty("mw8897.sta.limitEvents", (unsigned long long)sta.limitEvents, 32);
    fSoftc.dev->setProperty("mw8897.sta.staleRx", (unsigned long long)sta.staleRx, 32);
    fSoftc.dev->setProperty("mw8897.sta.badRx", (unsigned long long)sta.badRx, 32);
    fSoftc.dev->setProperty("mw8897.sta.staleCmd", (unsigned long long)sta.staleCmd, 32);
    fSoftc.dev->setProperty("mw8897.sta.scanDeferred", (unsigned long long)sta.scanDeferred, 32);
    fSoftc.dev->setProperty("mw8897.sta.scanCancelled", (unsigned long long)sta.scanCancelled, 32);
    fSoftc.dev->setProperty("mw8897.sta.scanStops", (unsigned long long)sta.scanStops, 32);
    fSoftc.dev->setProperty("mw8897.sta.scanReports", (unsigned long long)sta.scanReports, 32);
    fSoftc.dev->setProperty("mw8897.sta.scanChunks", (unsigned long long)sta.scanChunks, 32);
    fSoftc.dev->setProperty("mw8897.sta.paused", (unsigned long long)sta.paused, 32);
    fSoftc.dev->setProperty("mw8897.sta.closing", (unsigned long long)sta.closing, 32);
    fSoftc.dev->setProperty("mw8897.sta.bgArmed", (unsigned long long)sta.bgArmed, 32);
    const MwPcie &irq = fSoftc.irq;
    fSoftc.dev->setProperty("mw8897.irq.msi", (unsigned long long)(fSoftc.msi != NULL), 32);
    fSoftc.dev->setProperty("mw8897.irq.messages", (unsigned long long)irq.messages, 32);
    fSoftc.dev->setProperty("mw8897.irq.wakes", (unsigned long long)irq.wakes, 32);
    fSoftc.dev->setProperty("mw8897.irq.snapshots", (unsigned long long)irq.snapshots, 32);
    fSoftc.dev->setProperty("mw8897.irq.tx", (unsigned long long)irq.tx, 32);
    fSoftc.dev->setProperty("mw8897.irq.rx", (unsigned long long)irq.rx, 32);
    fSoftc.dev->setProperty("mw8897.irq.events", (unsigned long long)irq.events, 32);
    fSoftc.dev->setProperty("mw8897.irq.cmd", (unsigned long long)irq.cmd, 32);
    fSoftc.dev->setProperty("mw8897.irq.invalid", (unsigned long long)irq.invalid, 32);
    fSoftc.dev->setProperty("mw8897.irq.reclaimed", (unsigned long long)irq.reclaimed, 32);
    fSoftc.dev->setProperty("mw8897.irq.badTxPtr", (unsigned long long)irq.badTxPtr, 32);
    fSoftc.dev->setProperty("mw8897.irq.badRxPtr", (unsigned long long)irq.badRxPtr, 32);
    fSoftc.dev->setProperty("mw8897.irq.queued", (unsigned long long)irq.queued, 32);
    fSoftc.dev->setProperty("mw8897.irq.peak", (unsigned long long)irq.peak, 32);
    fSoftc.dev->setProperty("mw8897.irq.pressure", (unsigned long long)irq.pressure, 32);
    fSoftc.dev->setProperty("mw8897.irq.retries", (unsigned long long)irq.retries, 32);
    const MwCmdQueue &cmdq = fSoftc.commands;
    fSoftc.dev->setProperty("mw8897.cmd.delegated", cmdq.delegated, 32);
    fSoftc.dev->setProperty("mw8897.cmd.inlineRuns", cmdq.inlineRuns, 32);
    fSoftc.dev->setProperty("mw8897.cmd.dispatched", cmdq.dispatched, 32);
    fSoftc.dev->setProperty("mw8897.cmd.aborted", cmdq.aborted, 32);
    fSoftc.dev->setProperty("mw8897.cmd.issued", (unsigned long long)cmdq.issued, 32);
    fSoftc.dev->setProperty("mw8897.cmd.completed", (unsigned long long)cmdq.completed, 32);
    fSoftc.dev->setProperty("mw8897.cmd.fwErrors", (unsigned long long)cmdq.fwErrors, 32);
    fSoftc.dev->setProperty("mw8897.cmd.badLength", (unsigned long long)cmdq.badLength, 32);
    fSoftc.dev->setProperty("mw8897.cmd.wrongId", (unsigned long long)cmdq.wrongId, 32);
    fSoftc.dev->setProperty("mw8897.cmd.wrongSeq", (unsigned long long)cmdq.wrongSeq, 32);
    fSoftc.dev->setProperty("mw8897.cmd.late", (unsigned long long)cmdq.late, 32);
    fSoftc.dev->setProperty("mw8897.cmd.unsolicited", (unsigned long long)cmdq.unsolicited, 32);
    fSoftc.dev->setProperty("mw8897.cmd.cancelled", (unsigned long long)cmdq.cancelled, 32);
    fSoftc.dev->setProperty("mw8897.cmd.queueTimeouts", (unsigned long long)cmdq.queueTimeouts, 32);
    fSoftc.dev->setProperty("mw8897.cmd.rejected", (unsigned long long)cmdq.rejected, 32);
    fSoftc.dev->setProperty("mw8897.cmd.timeoutsTotal", (unsigned long long)cmdq.timeouts, 32);
    fSoftc.dev->setProperty("mw8897.cmd.scanTimeouts", (unsigned long long)cmdq.scanTimeouts, 32);
    fSoftc.dev->setProperty("mw8897.cmd.recoveries", (unsigned long long)cmdq.recoveries, 32);
    fSoftc.dev->setProperty("mw8897.cmd.hardTimeouts", (unsigned long long)cmdq.hardTimeouts, 32);
    fSoftc.dev->setProperty("mw8897.cmd.lastTimeout", (unsigned long long)cmdq.lastTimeout, 32);
    fSoftc.dev->setProperty("mw8897.cmd.lastAction", (unsigned long long)cmdq.lastAction, 32);
    fSoftc.dev->setProperty("mw8897.cmd.lastSeq", (unsigned long long)cmdq.lastSeq, 32);
    fSoftc.dev->setProperty("mw8897.cmd.maxLatencyMs", (unsigned long long)cmdq.maxLatencyMs, 32);
    fSoftc.dev->setProperty("mw8897.cmd.peak", (unsigned long long)cmdq.peak, 32);
    fSoftc.dev->setProperty("mw8897.cmd.fenced", (unsigned long long)cmdq.fenced, 32);
    fSoftc.dev->setProperty("mw8897.cmd.recoveryPending", (unsigned long long)cmdq.recoveryPending, 32);

    fSoftc.dev->setProperty("mw8897.amsdu.ok", fSoftc.amsduRxOk, 32);
    fSoftc.dev->setProperty("mw8897.amsdu.bad", fSoftc.amsduRxBad, 32);
    fSoftc.dev->setProperty("mw8897.amsdu.frames", fSoftc.amsduRxFrames, 32);
    fSoftc.dev->setProperty("mw8897.rxba",
                            (unsigned long long)fSoftc.rxbaMode, 32);
    /*
     * Experiment knobs (2026-11-10). rxauto=0 means the recovery ladder has
     * been switched off - the default since 2026-11-11, because with it on the
     * machine hard-froze minutes after a stall; rxheld counts the stalls it
     * deliberately left alone, frzprobe/frzprobe.done say whether
     * a healthy-state probe was requested and whether it fired, and tune says
     * whether the root-only tune file was found at attach.
     */
    fSoftc.dev->setProperty("mw8897.rxauto",
                            (unsigned long long)fSoftc.rxAuto, 32);
    fSoftc.dev->setProperty("mw8897.rxheld",
                            (unsigned long long)fSoftc.rxHeld, 32);
    fSoftc.dev->setProperty("mw8897.frzprobe",
                            (unsigned long long)fSoftc.frzProbeMs, 32);
    fSoftc.dev->setProperty("mw8897.frzprobe.n",
                            (unsigned long long)fSoftc.frzProbeN, 32);
    fSoftc.dev->setProperty("mw8897.boot.ifWaitMs", (unsigned long long)fSoftc.bootIfWaitMs, 32);
    fSoftc.dev->setProperty("mw8897.mac.ready", (unsigned long long)fSoftc.bsdMacReady, 32);
    fSoftc.dev->setProperty("mw8897.tx.sourceCheck", (unsigned long long)fSoftc.txSourceCheck, 32);
    fSoftc.dev->setProperty("mw8897.rx.hostUnicast", (unsigned long long)fSoftc.rxHostUnicast, 32);
    fSoftc.dev->setProperty("mw8897.tune",
                            (unsigned long long)(fSoftc.tuneFileSeen ? 1 : 0), 32);
    mwPublishLink();
    fSoftc.dev->setProperty("mw8897.scan.refresh",
                            (unsigned long long)(fSoftc.scanRefreshOff ? 0 : 1), 32);
    fSoftc.dev->setProperty("mw8897.evt.psawake",
                            (unsigned long long)fSoftc.evtPsAwake, 32);
    fSoftc.dev->setProperty("mw8897.evt.pssleep",
                            (unsigned long long)fSoftc.evtPsSleep, 32);
    fSoftc.dev->setProperty("mw8897.evt.txpause",
                            (unsigned long long)fSoftc.evtTxPause, 32);
    fSoftc.dev->setProperty("mw8897.evt.hsact",
                            (unsigned long long)fSoftc.evtHsAct, 32);
    fSoftc.dev->setProperty("mw8897.evt.rxbasync",
                            (unsigned long long)fSoftc.evtRxbaSync, 32);
    fSoftc.dev->setProperty("mw8897.evt.portrelease",
                            (unsigned long long)fSoftc.evtPortRelease, 32);
    fSoftc.dev->setProperty("mw8897.evt.wmm",
                            (unsigned long long)fSoftc.evtWmm, 32);
    /*
     * P7 power management (2026-11-24). All zeros/off on a default boot; the
     * state is numeric so a reader does not need the enum: 0 awake, 1 pending,
     * 2 confirm, 3 sleep, 4 wake-pending, 5 recovery.
     */
    fSoftc.dev->setProperty("mw8897.ps.state",
                            (unsigned long long)fSoftc.psState, 32);
    fSoftc.dev->setProperty("mw8897.ps.transitions",
                            (unsigned long long)fSoftc.psTransitions, 32);
    fSoftc.dev->setProperty("mw8897.ps.events.sleep",
                            (unsigned long long)fSoftc.psSleepEvents, 32);
    fSoftc.dev->setProperty("mw8897.ps.events.awake",
                            (unsigned long long)fSoftc.psAwakeEvents, 32);
    fSoftc.dev->setProperty("mw8897.ps.events.deepawake",
                            (unsigned long long)fSoftc.psDeepAwake, 32);
    fSoftc.dev->setProperty("mw8897.ps.recoveries",
                            (unsigned long long)fSoftc.psRecoveries, 32);
    fSoftc.dev->setProperty("mw8897.hs.on",
                            (unsigned long long)fSoftc.hsOn, 32);
    fSoftc.dev->setProperty("mw8897.hs.suspend",
                            (unsigned long long)fSoftc.hsSuspendOn, 32);
    fSoftc.dev->setProperty("mw8897.hs.configured",
                            (unsigned long long)fSoftc.hsConfigured, 32);
    fSoftc.dev->setProperty("mw8897.hs.activated",
                            (unsigned long long)fSoftc.hsActivated, 32);
    fSoftc.dev->setProperty("mw8897.hs.cancelled",
                            (unsigned long long)fSoftc.hsCancelled, 32);
    fSoftc.dev->setProperty("mw8897.hs.actreq",
                            (unsigned long long)fSoftc.hsActReqs, 32);
    fSoftc.dev->setProperty("mw8897.hs.pending",
                            (unsigned long long)fSoftc.hsActPending, 32);
    fSoftc.dev->setProperty("mw8897.autods.on",
                            (unsigned long long)fSoftc.autoDsOn, 32);
    fSoftc.dev->setProperty("mw8897.autods.enables",
                            (unsigned long long)fSoftc.autoDsEnables, 32);
    fSoftc.dev->setProperty("mw8897.autods.awakes",
                            (unsigned long long)fSoftc.autoDsAwakes, 32);
    fSoftc.dev->setProperty("mw8897.autods.fails",
                            (unsigned long long)fSoftc.autoDsFails, 32);
    fSoftc.dev->setProperty("mw8897.psmode.on",
                            (unsigned long long)fSoftc.psModeOn, 32);
    fSoftc.dev->setProperty("mw8897.psmode.applied",
                            (unsigned long long)fSoftc.psModeApplied, 32);
    fSoftc.dev->setProperty("mw8897.psmode.enables",
                            (unsigned long long)fSoftc.psModeEnables, 32);
    fSoftc.dev->setProperty("mw8897.psmode.disables",
                            (unsigned long long)fSoftc.psModeDisables, 32);
    fSoftc.dev->setProperty("mw8897.psmode.uapsd",
                            (unsigned long long)fSoftc.uapsdOn, 32);
    /*
     * Firmware dump (2026-11-10). The blob is published only when a new capture
     * exists, like the freeze snapshot: reallocating up to 64 KB every 2 s would
     * be pure churn, and the userland watcher turns the hex into a .bin file
     * (a kext cannot write one).
     */
    fSoftc.dev->setProperty("mw8897.fwdump.seq",
                            (unsigned long long)fSoftc.fwDumpSeq, 32);
    fSoftc.dev->setProperty("mw8897.fwdump.status",
                            (unsigned long long)fSoftc.fwDumpStatus, 32);
    fSoftc.dev->setProperty("mw8897.fwdump.bytes",
                            (unsigned long long)fSoftc.fwDumpBytes, 32);
    fSoftc.dev->setProperty("mw8897.fwdump.regions",
                            (unsigned long long)fSoftc.fwDumpRegions, 32);
    fSoftc.dev->setProperty("mw8897.fwdump.budget",
                            (unsigned long long)fSoftc.fwDumpBudget, 32);
    /*
     * What the firmware claimed its dump was: the raw region count and the first
     * region lengths as hex "count:size0,size1,...". This is what explains a
     * wedged chip reporting 60 regions where a healthy one reported 9 - the byte
     * image alone cannot.
     */
    fSoftc.dev->setProperty("mw8897.fwdump.count",
                            (unsigned long long)fSoftc.fwdDumpCount, 32);
    {
        char desc[160];
        int n = 0;
        n += snprintf(desc + n, sizeof(desc) - n, "%u:",
                      (unsigned)fSoftc.fwdDumpCount);
        for (UInt32 i = 0; i < 16 && n < (int)sizeof(desc) - 12; i++) {
            if (fSoftc.fwdDumpSize[i] == 0 && i > 0)
                break;
            n += snprintf(desc + n, sizeof(desc) - n, "%s%u",
                          i ? "," : "", (unsigned)fSoftc.fwdDumpSize[i]);
        }
        fSoftc.dev->setProperty("mw8897.fwdump.desc", desc);
    }
    if (fSoftc.fwDumpBytes > 0 && gFwDumpPublishedSeq != fSoftc.fwDumpSeq) {
        OSData *blob = OSData::withBytes(gFwDump, fSoftc.fwDumpBytes);
        if (blob != NULL) {
            fSoftc.dev->setProperty("mw8897.fwdump.data", blob);
            blob->release();
            gFwDumpPublishedSeq = fSoftc.fwDumpSeq;
        }
    }
    fSoftc.dev->setProperty("mw8897.addba.tx_ok",
                            (unsigned long long)fSoftc.txBaOk, 32);
    fSoftc.dev->setProperty("mw8897.addba.tx_fail",
                            (unsigned long long)fSoftc.txBaFail, 32);
    /*
     * tx_tids is now LIVE sessions, not attempts (it used to publish txBaDone,
     * which never shrank, so "1" could mean "asked once, refused").
     * tx_dead: watchdog disabled TX BA. tx_kills: the kill
     * switch fired. assoc.mode: ic_curmode after the protocol promotion
     * (net80211 enum: 5=A, 6=B, 7=G, 11=N, 12=AC, 13=AX).
     */
    fSoftc.dev->setProperty("mw8897.wmm.ht", (UInt32)fSoftc.txHt, 32);
    fSoftc.dev->setProperty("mw8897.wmm.limit", (UInt32)fSoftc.txAmsduLimit, 32);
    fSoftc.dev->setProperty("mw8897.wmm.txAgg", fSoftc.txAggregates, 32);
    fSoftc.dev->setProperty("mw8897.wmm.txSub", fSoftc.txSubframes, 32);
    fSoftc.dev->setProperty("mw8897.wmm.txNested", fSoftc.sta.ba.nested, 32);
    fSoftc.dev->setProperty("mw8897.ba.guardMask", sta.ba.guarded, 32);
    fSoftc.dev->setProperty("mw8897.ba.lastFault", sta.baFault, 32);
    fSoftc.dev->setProperty("mw8897.ba.lastAffected", sta.baAffected, 32);
    fSoftc.dev->setProperty("mw8897.link.progressFault", sta.progressFault, 32);
    fSoftc.dev->setProperty("mw8897.ba.replacing", sta.ba.replacing, 32);
    fSoftc.dev->setProperty("mw8897.scan.loadHolds", sta.scanLoadHolds, 32);
    fSoftc.dev->setProperty("mw8897.ba.delPending", sta.ba.pending, 32);
    fSoftc.dev->setProperty("mw8897.ba.delFailed", sta.ba.failed, 32);
    fSoftc.dev->setProperty("mw8897.ba.delErrors", sta.ba.failures, 32);
    fSoftc.dev->setProperty("mw8897.ba.delCompleted", sta.ba.completed, 32);
    fSoftc.dev->setProperty("mw8897.ba.delExhausted", sta.ba.exhausted, 32);
    fSoftc.dev->setProperty("mw8897.addba.tx_tids",
                            (unsigned long long)fSoftc.sta.ba.live, 32);
    fSoftc.dev->setProperty("mw8897.addba.tx_dead",
                            (unsigned long long)(fSoftc.txBaDead ? 1 : 0), 32);
    fSoftc.dev->setProperty("mw8897.addba.tx_kills",
                            (unsigned long long)fSoftc.txBaKills, 32);
    fSoftc.dev->setProperty("mw8897.assoc.mode",
                            (unsigned long long)fSoftc.assocMode, 32);
    /* ni_chw (0=20, 1=40, 2=80, ...) and the VHT capability word that was
     * actually advertised - the two values that say whether 802.11ac is live. */
    fSoftc.dev->setProperty("mw8897.assoc.chw",
                            (unsigned long long)fSoftc.assocChw, 32);
    fSoftc.dev->setProperty("mw8897.vht.caps",
                            (unsigned long long)fSoftc.vhtCapsEffective, 32);
    /*
     * Freeze snapshot, published only when a new one exists (the status publish
     * runs every 2 s; reallocating three OSData blocks each time would be pure
     * churn). The order matters for the reader: seq, then the three blobs.
     */
    if (gFrz.seq != 0 && gFrz.seq != gFrzPublishedSeq) {
        OSData *d;
        d = OSData::withBytes(gFrz.regAddr, MW_FRZ_REGS * sizeof(UInt32));
        if (d != NULL) {
            fSoftc.dev->setProperty("mw8897.freeze.regaddr", d);
            d->release();
        }
        d = OSData::withBytes(gFrz.regVal, MW_FRZ_REGS * sizeof(UInt32));
        if (d != NULL) {
            fSoftc.dev->setProperty("mw8897.freeze.regval", d);
            d->release();
        }
        d = OSData::withBytes(gFrz.hist, MW_FRZ_HIST * 8u * sizeof(UInt32));
        if (d != NULL) {
            fSoftc.dev->setProperty("mw8897.freeze.hist", d);
            d->release();
        }
        {
            /* events packed as {ms, id, len, body0..3} */
            UInt32 ev[MW_FRZ_EVT][8];
            for (unsigned i = 0; i < MW_FRZ_EVT; i++) {
                ev[i][0] = gFrz.evtMs[i];
                ev[i][1] = gFrz.evtId[i];
                ev[i][2] = gFrz.evtLen[i];
                for (unsigned b = 0; b < 4; b++)
                    ev[i][3 + b] = gFrz.evtBody[i][b];
                ev[i][7] = 0;
            }
            d = OSData::withBytes(ev, sizeof(ev));
            if (d != NULL) {
                fSoftc.dev->setProperty("mw8897.freeze.evt", d);
                d->release();
            }
        }
        fSoftc.dev->setProperty("mw8897.freeze.seq",
                                (unsigned long long)gFrz.seq, 32);
        fSoftc.dev->setProperty("mw8897.freeze.ms",
                                (unsigned long long)gFrz.ms, 64);
        fSoftc.dev->setProperty("mw8897.freeze.nregs",
                                (unsigned long long)gFrz.regN, 32);
        fSoftc.dev->setProperty("mw8897.freeze.nevt",
                                (unsigned long long)gFrz.evtN, 32);
        fSoftc.dev->setProperty("mw8897.freeze.reason", gFrz.reason);
        gFrzPublishedSeq = gFrz.seq;
    }
    /*
     * HostCmd 0x0086 memory probe, published once per new probe.
     *
     * The comparison the reader should make is against the healthy words in the
     * kMwMemProbeAddr comment: [0] reading 0xE59FF01C after a wedge means the
     * command CPU could still read ITCM while the RX engine was dead, which is
     * the difference between "the firmware is gone" and "one engine is stuck".
     */
    if (fSoftc.memProbeSeq != 0 && fSoftc.memProbeSeq != fSoftc.memProbePubSeq) {
        OSData *d;
        d = OSData::withBytes(fSoftc.memAddr, sizeof(fSoftc.memAddr));
        if (d != NULL) {
            fSoftc.dev->setProperty("mw8897.memprobe.addr", d);
            d->release();
        }
        d = OSData::withBytes(fSoftc.memVal, sizeof(fSoftc.memVal));
        if (d != NULL) {
            fSoftc.dev->setProperty("mw8897.memprobe.val", d);
            d->release();
        }
        fSoftc.dev->setProperty("mw8897.memprobe.seq",
                                (unsigned long long)fSoftc.memProbeSeq, 32);
        fSoftc.dev->setProperty("mw8897.memprobe.n",
                                (unsigned long long)fSoftc.memProbeN, 32);
        fSoftc.dev->setProperty("mw8897.memprobe.ok",
                                (unsigned long long)fSoftc.memProbeOk, 32);
        fSoftc.dev->setProperty("mw8897.memprobe.fail",
                                (unsigned long long)fSoftc.memProbeFail, 32);
        if (fSoftc.memProbeWhy != NULL)
            fSoftc.dev->setProperty("mw8897.memprobe.why", fSoftc.memProbeWhy);
        fSoftc.memProbePubSeq = fSoftc.memProbeSeq;
    }
    /*
     * Chunked ITCM scan. The per-chunk arrays are published once per pass (2 KB
     * of OSData every 2 s would be pointless churn); the counters are cheap.
     */
    if (fSoftc.memScanOn != 0) {
        OSData *d;
        fSoftc.dev->setProperty("mw8897.memscan.on",
                                (unsigned long long)1, 32);
        fSoftc.dev->setProperty("mw8897.memscan.period",
                                (unsigned long long)fSoftc.memScanPeriodMs, 32);
        fSoftc.dev->setProperty("mw8897.memscan.pass",
                                (unsigned long long)fSoftc.memScanPass, 32);
        fSoftc.dev->setProperty("mw8897.memscan.words",
                                (unsigned long long)fSoftc.memScanWords, 32);
        fSoftc.dev->setProperty("mw8897.memscan.stalls",
                                (unsigned long long)fSoftc.memScanStalls, 32);
        fSoftc.dev->setProperty("mw8897.memscan.ok",
                                (unsigned long long)fSoftc.memScanOk, 32);
        fSoftc.dev->setProperty("mw8897.memscan.fail",
                                (unsigned long long)fSoftc.memScanFail, 32);
        fSoftc.dev->setProperty("mw8897.memscan.changed",
                                (unsigned long long)fSoftc.memScanChanged, 32);
        fSoftc.dev->setProperty("mw8897.memscan.stablen",
                                (unsigned long long)fSoftc.memScanStableN, 32);
        fSoftc.dev->setProperty("mw8897.memscan.captures",
                                (unsigned long long)fSoftc.memScanCaptureN, 32);
        fSoftc.dev->setProperty("mw8897.memscan.cand",
                                (unsigned long long)fSoftc.memScanCand, 32);
        if (fSoftc.memScanPass != 0 &&
            fSoftc.memScanPass != fSoftc.memScanPubPass) {
            d = OSData::withBytes(fSoftc.memScanCrc,
                                  sizeof(fSoftc.memScanCrc));
            if (d != NULL) {
                fSoftc.dev->setProperty("mw8897.memscan.crc", d);
                d->release();
            }
            d = OSData::withBytes(fSoftc.memScanStable,
                                  sizeof(fSoftc.memScanStable));
            if (d != NULL) {
                fSoftc.dev->setProperty("mw8897.memscan.stable", d);
                d->release();
            }
            fSoftc.memScanPubPass = fSoftc.memScanPass;
        }
        if (fSoftc.memScanCandChunk != 0xFFFFFFFFu) {
            /*
             * One chunk that had been stable and then moved: old and new words,
             * so the "which words changed" answer is readable from ioreg alone.
             */
            d = OSData::withBytes(fSoftc.memScanCandBase,
                                  sizeof(fSoftc.memScanCandBase));
            if (d != NULL) {
                fSoftc.dev->setProperty("mw8897.memscan.candbase", d);
                d->release();
            }
            d = OSData::withBytes(fSoftc.memScanCandVal,
                                  sizeof(fSoftc.memScanCandVal));
            if (d != NULL) {
                fSoftc.dev->setProperty("mw8897.memscan.candval", d);
                d->release();
            }
            fSoftc.dev->setProperty("mw8897.memscan.candchunk",
                                    (unsigned long long)fSoftc.memScanCandChunk,
                                    32);
        }
    }
    /*
     * PCIe link power state, read-only (mwAspmSurvey). `aspm` is Link Control
     * bits 1:0 (0 off, 1 L0s, 2 L1, 3 both); `l1ss` is 0xFFFFFFFF when the L1
     * substates capability is absent, otherwise its control word (bit0
     * PCIPM-L1.2, bit1 ASPM-L1.1, bit2 ASPM-L1.2).
     */
    if (fSoftc.aspmSurveyN != 0) {
        fSoftc.dev->setProperty("mw8897.aspm.surveys",
                                (unsigned long long)fSoftc.aspmSurveyN, 32);
        fSoftc.dev->setProperty("mw8897.aspm.lnkcap",
                                (unsigned long long)fSoftc.aspmDevLnkCap, 32);
        fSoftc.dev->setProperty("mw8897.aspm.lnkctl",
                                (unsigned long long)fSoftc.aspmDevLnkCtl, 32);
        fSoftc.dev->setProperty("mw8897.aspm.lnksta",
                                (unsigned long long)fSoftc.aspmDevLnkSta, 32);
        fSoftc.dev->setProperty("mw8897.aspm.lnkctl2",
                                (unsigned long long)fSoftc.aspmDevLnkCtl2, 32);
        fSoftc.dev->setProperty("mw8897.gpio.sbrg",
                                (unsigned long long)fSoftc.gpioSbrg, 32);
        fSoftc.dev->setProperty("mw8897.gpio.p12",
                                (unsigned long long)fSoftc.gpioP12, 32);
        fSoftc.dev->setProperty("mw8897.gpio.p15",
                                (unsigned long long)fSoftc.gpioP15, 32);
        fSoftc.dev->setProperty("mw8897.gpio.ok",
                                (unsigned long long)fSoftc.gpioOk, 32);
        fSoftc.dev->setProperty("mw8897.gpio.cycles",
                                (unsigned long long)fSoftc.gpioCycles, 32);
        fSoftc.dev->setProperty("mw8897.aspm.devcap2",
                                (unsigned long long)fSoftc.aspmDevCap2, 32);
        fSoftc.dev->setProperty("mw8897.aspm.l1sscap",
                                (unsigned long long)fSoftc.aspmL1ssCap, 32);
        fSoftc.dev->setProperty("mw8897.aspm.l1ssctl",
                                (unsigned long long)fSoftc.aspmL1ssCtl, 32);
        fSoftc.dev->setProperty("mw8897.aspm.parent.lnkctl",
                                (unsigned long long)fSoftc.aspmParentLnkCtl,
                                32);
        fSoftc.dev->setProperty("mw8897.aspm.parent.l1ssctl",
                                (unsigned long long)fSoftc.aspmParentL1ssCtl,
                                32);
    }
    fSoftc.dev->setProperty("mw8897.aspm.fix",
                            (unsigned long long)fSoftc.aspmFixed, 32);
    fSoftc.dev->setProperty("mw8897.aspm.parent.on",
                            (unsigned long long)fSoftc.aspmParentOnly, 32);
    fSoftc.dev->setProperty("mw8897.aspm.parent.fix",
                            (unsigned long long)fSoftc.aspmParentFixed, 32);
    /*
     * Recovery pipeline: where the last attempt stopped. Stages follow the
     * upstream names (quiesce -> stop-fw -> reset -> download -> data-path ->
     * mlme -> done/failed), so "the chip came back but the station never
     * rejoined" is distinguishable from "the reset did nothing".
     */
    if (fSoftc.restartStage != 0 || fSoftc.restarts != 0) {
        fSoftc.dev->setProperty("mw8897.restart.stage",
                                (unsigned long long)fSoftc.restartStage, 32);
        fSoftc.dev->setProperty("mw8897.restart.stage.name",
                                mwRstStageName(fSoftc.restartStage));
        fSoftc.dev->setProperty("mw8897.restart.stage.rc",
                                (unsigned long long)fSoftc.restartRc, 32);
        fSoftc.dev->setProperty("mw8897.restart.stage.ms",
                                (unsigned long long)fSoftc.restartStageMs, 32);
        fSoftc.dev->setProperty("mw8897.restart.trigger",
                                mwRstTrigName(fSoftc.restartTrig));
    }
    fSoftc.dev->setProperty("mw8897.wake.fails",
                            (unsigned long long)fSoftc.wakeFails, 32);
    fSoftc.dev->setProperty("mw8897.cmd.mismatch",
                            (unsigned long long)fSoftc.cmdMismatch, 32);
    /* Joins that skipped their rescan because the boot scan already had the
     * target (fast join). */
    fSoftc.dev->setProperty("mw8897.join.reused",
                            (unsigned long long)fSoftc.joinsReused, 32);
    fSoftc.dev->setProperty("mw8897.trace", fSoftc.swTrace,
                            (int)fSoftc.swTraceLen);
    mwWpaPublishStatus();
}

void
Marvell8897::mwTrace(const char *what)
{
    if (what == NULL)
        return;
    UInt32 n = fSoftc.swTraceLen;
    UInt32 len = 0;
    while (what[len] != '\0')
        len++;

    if (n + len + 4 > sizeof(fSoftc.swTrace)) {
        fSoftc.swTrace[0] = '\0';
        n = 0;
    }
    if (n != 0 && n + 2 < sizeof(fSoftc.swTrace)) {
        fSoftc.swTrace[n++] = ';';
        fSoftc.swTrace[n++] = ' ';
    }
    for (UInt32 i = 0; i < len && n + 1 < sizeof(fSoftc.swTrace); i++)
        fSoftc.swTrace[n++] = what[i];
    fSoftc.swTrace[n] = '\0';
    fSoftc.swTraceLen = n;
    mwPublishStatus();
}

/*
 * Runtime experiment knobs: one bounded read of a root-only file.
 *
 * Same vnode path the PSK file already uses (WpaNative.cpp:215-247). The
 * buffer is the whole budget: a larger file is truncated, never looped over,
 * and a missing file just means "use the compiled defaults" (AGENTS.md rule 11:
 * bounded work on the service path, no allocation).
 */
static bool
mwTuneRead(char *buf, UInt32 cap)
{
    if (buf == NULL || cap < 2)
        return false;
    buf[0] = '\0';

    vfs_context_t ctx = vfs_context_current();
    vnode_t vp = NULL;
    if (vnode_open(MW8897_TUNE_FILE, FREAD, 0, 0, &vp, ctx) != 0 || vp == NULL)
        return false;

    int total = 0;
    for (int tries = 0; tries < 4 && total < (int)cap - 1; tries++) {
        int resid = 0;
        const int want = (int)cap - 1 - total;
        const int err = vn_rdwr(UIO_READ, vp, buf + total, want, total,
                                UIO_SYSSPACE, IO_NODELOCKED,
                                vfs_context_ucred(ctx), &resid,
                                vfs_context_proc(ctx));
        if (err != 0)
            break;
        const int got = want - resid;
        if (got <= 0)
            break;
        total += got;
    }
    vnode_close(vp, FREAD, ctx);
    buf[total] = '\0';
    return total > 0;
}

/*
 * key=<decimal> lookup in the tune buffer. '#' starts a comment, a line without
 * the key's '=' is skipped, and a missing key returns dflt so a partial file
 * only changes what it actually names.
 */
static UInt32
mwTuneValue(const char *buf, const char *key, UInt32 dflt)
{
    if (buf == NULL || key == NULL)
        return dflt;
    const UInt32 keyLen = (UInt32)strlen(key);
    const char *p = buf;
    for (UInt32 lines = 0; lines < 64 && *p != '\0'; lines++) {
        while (*p == ' ' || *p == '\t' || *p == '\r')
            p++;
        if (*p == '\0')
            break;
        const char *eol = p;
        while (*eol != '\0' && *eol != '\n')
            eol++;
        if (*p != '#' && (UInt32)(eol - p) > keyLen + 1 &&
            strncmp(p, key, keyLen) == 0 && p[keyLen] == '=') {
            const char *q = p + keyLen + 1;
            /*
             * Decimal, or 0x-prefixed hex (2026-11-21, for address-shaped
             * keys such as memscan_base). Existing keys are unaffected: a
             * value that does not start with 0x is parsed exactly as before.
             */
            bool hex = false;
            if (q + 1 < eol && q[0] == '0' && (q[1] == 'x' || q[1] == 'X')) {
                hex = true;
                q += 2;
            }
            UInt32 v = 0;
            bool any = false;
            for (; q < eol; q++) {
                UInt32 d;
                if (*q >= '0' && *q <= '9')
                    d = (UInt32)(*q - '0');
                else if (hex && *q >= 'a' && *q <= 'f')
                    d = (UInt32)(*q - 'a' + 10);
                else if (hex && *q >= 'A' && *q <= 'F')
                    d = (UInt32)(*q - 'A' + 10);
                else
                    break;
                v = hex ? (v << 4) | d : v * 10u + d;
                any = true;
            }
            return any ? v : dflt;
        }
        p = (*eol == '\n') ? eol + 1 : eol;
    }
    return dflt;
}

void
Marvell8897::mwReReadBootArgs()
{
    UInt32 batch = 1, ps = 1, chan = 1, evtbd = MW8897_MAX_EVT_BD_HW, d36 = 0;
    /*
     * Radio restart: OFF by default.
     *
     * It was on ("mw8897.restart=0 disables it") even though the RX watchdog's
     * own note calls the recovery opt-in - and the recovery is the CPU_INTR_RESET
     * pulse plus a secondary bus reset, which is not a no-op on this firmware.
     * Measured 2026-11-01 02:36: a link that had just associated was judged
     * "rx wedged", the restart ran twice, both resets reported failure, and
     * afterwards TX and RX were both dead (tx.stalled=1, no frames for minutes)
     * while the HostCmd channel and RSSI polling kept working. The detection
     * (log line + mw8897.rx.* counters) stays on; only the reset needs the
     * owner's opt-in boot-arg, per the standing "no more self-heal reset"
     * instruction.
     */
    UInt32 restart = 0;   /* mw8897.restart=1 opts in */
    /*
     * Which reset the recovery path performs when it does run (2026-11-11).
     * 1 = the historical CPU_INTR_RESET + SBR ladder, i.e. unchanged
     *     behaviour and the default;
     * 2 = bridge PMCSR D3 -> D0 only (the probe: does the bridge transition
     *     alone move the card?);
     * 3 = device and bridge PMCSR D3 -> D0, then firmware re-download.
     * Upstream mwifiex power-cycles both on this exact machine (DMI quirk
     * "Surface Pro 4" -> QUIRK_FW_RST_D3COLD, pcie_quirks.c:16), so 2 and 3
     * exist to answer whether D3hot is enough or the rail must really be cut,
     * one tune file at a time instead of one rebuild at a time.
     */
    UInt32 resetMode = 1;
    /*
     * Orderly firmware stop before that reset (2026-11-11, tune `fwshutdown`).
     * 0 = never, 1 = always, anything else (the default) = follow resetMode:
     * on for 3, off for 1 and 2. The asymmetry is deliberate - only the
     * device+bridge PMCSR cycle re-downloads firmware, and a firmware that was
     * told to stop stays stopped when the reset that follows cannot bring the
     * chip back. See mwFwShutdown().
     */
    UInt32 fwShutdown = 2;
    /*
     * pmcsrforce: allow a raw PMCSR D3 write on a PCIe ROOT PORT. Off by
     * default because that is a platform-level change (see mwPmCycle) and the
     * 2026-11-11 freeze happened in exactly the window where such a write could
     * first have run. Only the deliberately risky experiment should set it.
     */
    UInt32 pmcsrForce = 0;
    /*
     * 11n association shape, ON by default. `mw8897.ht_self=0` restores the
     * exact pre-2026-11-01 request (the AP's HT Capabilities echoed verbatim,
     * no secondary-channel hint), so the rate change can be A/B'd on one
     * binary instead of needing a rebuild.
     */
    UInt32 htSelf = 1;
    /*
     * 11n enablement. `mw8897.ht_cfg=0` skips HostCmd 0x00CD and
     * `mw8897.wmm=0` drops the WMM IE from the association request, so one
     * binary can A/B the pair by boot-arg alone.
     */
    UInt32 htCfg = 1, wmm = 1;
    /*
     * VHT: OFF by default again (2026-11-08 20:22), with the negotiation now
     * working and measured.
     *
     * Turning the channel flags on proved the whole chain: the first 80 MHz
     * boot negotiated mode=5 (IEEE80211_MODE_11AC), chw=3 (80 MHz),
     * maxRate=867 and node vhtcaps=0x33807030 (the intersection with the AP),
     * i.e. the part that had been broken since day one is fixed. What it also
     * showed is that this firmware cannot move data at 80 MHz: the very first
     * download delivered 52 KB in 20 s and then nothing, rx.frames froze at
     * 1165 with rx.wr pinned, and it stayed that way for 90 s. Same failure at
     * 40 MHz, but there it survives a transfer first.
     *
     * So the feature stays off until the data-path freeze itself is solved;
     * `mw8897.vht=1` reproduces the 80 MHz experiment in one boot.
     */
    UInt32 vht = 0;
    // Automatic only on the explicitly enabled RX BA experiment.
    // Separate overrides keep the 8897 firmware fallback available.
    UInt32 txBa = 2, txAmsdu = 2;
    /*
     * Downlink BA gate (2026-11-09). mw8897.rxba=2 accepts an AP's ADDBA on
     * TID 0 only and declines every other TID with status 37; 1 accepts every
     * TID; 0 declines all BA sessions (default since A2).
     *
     * A1 (rxba=2) was deployed and measured against the freeze-1 load: the
     * single-session link ran about 16x faster (195,029 frames before the death
     * vs 18,199) and then froze with the identical register signature -
     * firmware READY, interrupts quiet, ring empty, RX write pointer parked
     * (artifacts/freeze/freeze-1-A1-20261109-131734.txt). So two concurrent
     * sessions were not the sufficient cause; aggregation, or the throughput it
     * unlocks, is still in the picture. A2 removes aggregation entirely and is
     * the pre-2026-11-02 shape, whose stalls the nudge/resync ladder could
     * still recover.
     */
    UInt32 rxba = 0;
    // Local macOS scheduler setting from perf29: three 300 us waits
    // approximate one busy tick. This is not a firmware timeout.
    UInt32 rxAmsdu = 1, rxPulseUs = 300;
    /*
     * RX reorder gap flush timeout override in ms (tune reor_ms; 0 = upstream
     * 15 ms x win, i.e. 480 ms for a 32-slot table). A shorter value lets TCP
     * see holes sooner on a lossy AP (see HANDOFF 2026-12-17 VHT80 A/B).
     */
    UInt32 reorMs = 0;
    /*
     * Recovery-ladder switch (2026-11-10). 1 = the nudge/resync/escalate ladder
     * behaves as before. 0 exists for one purpose: every freeze snapshot so far
     * was taken after that ladder had already rewritten the RX ring, so nobody
     * has ever seen the register face of a stall the host has not touched. With
     * rxauto=0 the ring is left exactly as the firmware left it and the capture
     * is pristine.
     */
    /*
     * rxauto: OFF by default since 2026-11-11.
     *
     * It used to default to 1, i.e. the stall ladder was allowed to republish
     * the RX read pointer (nudge), rewrite all 32 descriptors (resync) and
     * re-send MAC_CONTROL when RX stopped moving. Measured that evening, twice
     * in a row: two boots with rxauto=1 froze the whole machine ~3-4 minutes
     * after start (no panic, no spindump, that boot's kernel log never reached
     * the disk), and the boot before them logged
     * `rx: ring re-armed after a stall (#1, wr=0x15 rd=0x15 tx=154)` two
     * minutes in - the only host-side write into the RX ring in flight.
     * The next boot with rxauto=0 wedged at ~15 min (datalost=3, rx.wr frozen,
     * `rx: wedged for 30 s`) and the machine stayed up.
     *
     * So the ladder does not recover this firmware and appears to be what turns
     * "RX is dead" into "the platform is dead": it does a read-modify-write of
     * a ring the firmware may still own. Recovery now goes through
     * mwRadioRestart() instead (see the data-loss escalation above), and the
     * knob stays for experiments that need the old behaviour.
     */
    UInt32 rxauto = 0;
    /*
     * One-shot healthy-state probe (2026-11-10): capture the same register set
     * as a freeze, N ms after the service thread starts, on a link that is
     * still moving data. This is the healthy half of the comparison the freeze
     * snapshots never had.
     */
    UInt32 frzprobe = 0;
    /*
     * Firmware memory dump (2026-11-10): fwdump=<bytes> pulls that many bytes of
     * firmware memory at the first declared data-path loss; fwdumptest=<ms> runs
     * the same path once on a healthy chip to prove it works. Both off by
     * default - the capture writes 0xCF4, and it should only ever run because
     * someone asked for it.
     */
    UInt32 fwdump = 0, fwdumptest = 0;
    /*
     * memprobe=1 enables the HostCmd 0x0086 read at a declared data-path loss;
     * memprobetest=<ms> runs the same probe once on a healthy chip so the
     * plumbing (and the address table's expected values) is proven before it is
     * needed on a wedged one. Both off by default: the probe sends commands,
     * and it only makes sense because someone wants to look.
     */
    UInt32 memProbe = 0, memProbeTest = 0;
    /*
     * Chunked ITCM scan (2026-11-20): memscan=1 turns the 16-word probe into a
     * pass over the whole 64 KB ITCM the healthy dump covers. memscan_period
     * is the gap between passes, memscan_capture the wall budget of the pass a
     * declared loss triggers, memscan_dump how many changed chunks get printed,
     * memscan_stable how many quiet passes make a chunk a candidate. All off by
     * default: it issues commands, and should only run because someone asked.
     */
    UInt32 memScan = 0, memScanPeriod = 300000, memScanCapture = 15000;
    UInt32 memScanDump = 4, memScanStable = 2;
    /*
     * memscan_base selects the 64 KB window the scan walks. 0 = ITCM (the
     * vector table up), any other value = that byte address, e.g. 0x04000000
     * for the DRAM area the firmware's pointers keep naming (2026-11-21).
     */
    UInt32 memScanBase = MW_MEMSCAN_BASE;
    /*
     * memscan_window / memscan_gap: read this many words, then pause this many
     * milliseconds. Defaults reproduce the continuous full-window scan; for a
     * suspicious region use 256 / 1000 (2026-11-21: 16k consecutive reads at
     * 0x04000000 killed the command CPU).
     */
    UInt32 memScanWindow = 0, memScanGap = 0;
    /* memscan_words: words per pass (default the whole 64 KB window). */
    UInt32 memScanWords = MW_MEMSCAN_CHUNKS * MW_MEMSCAN_CHUNK_WORDS;
    /*
     * ptrflush=0 restores the pre-2026-11-20 publish path (no read-back after
     * the pointer write); aspmsurvey=0 turns off the read-only link-survey
     * logging. Both default to 1: the read-back is upstream's own mitigation
     * and the survey only reads config space.
     */
    UInt32 ptrFlush = 1, aspmSurvey = 1, aspmFix = 0;   /* aspm_fix default OFF: see mwAspmQuiesce */
    /* aspm_parent=1: E4, clear L1.1|L1.2 only on the immediate parent. */
    UInt32 aspmParent = 0;
    /* Boot-only rail experiment; default off. See mwGpioRailTest(). */
    UInt32 railTest = 0;
    /* Test-only ACPI D3cold request (mwifiex quirk equivalent). */
    UInt32 d3cold = 0;
    /* PCIe FLR reset method / one-shot post-boot test. */
    UInt32 flr = 0, flrTest = 0;
    /*
     * frzstall=<s>: independent RX-freeze trigger for diagnostic captures. The
     * production watchdog needs submissions to notice a dead link, and a wedged
     * RX stops TX too, so the wedge that actually matters can go unnoticed for
     * minutes (2026-11-10 22:14: rx.frames and tx.sent both pinned, datalost 0).
     * This fires purely on "RX has not advanced for N seconds" and is off by
     * default.
     */
    UInt32 frzstall = 0;
    /*
     * Fast join and scan dwell, both about connection time (2026-11-02).
     * mw8897.fast_join=0 forces a fresh scan before every association;
     * mw8897.scan_dwell=<ms> raises the per-channel dwell if an AP that only
     * answers slowly stops showing up (default 60 ms active, 120 ms DFS).
     */
    UInt32 fastJoin = 1, dwellMs = 0;
    // Preserve rssi_ms as the station query interval. Zero disables polling.
    UInt32 rssiMs = 2000, scanRefresh = 1;
    /*
     * Connected (0x0107) scan: on by default. scan_ext=0 reverts this boot to
     * the old stand-down-while-associated behaviour; scan_gap_ms is the minimum
     * gap between two connected sweeps (airportd polls scans, and a sweep must
     * not turn into back-to-back off-channel time while traffic flows).
     */
    UInt32 scanExt = 2, scanGapMs = 2000, scanChunk = 38;   /* 2 = BG_SCAN (default) */
    UInt32 scanBgInterval = 1000;  /* on-demand refresh: 1 s period is accepted by this fw */
    /*
     * P7 power management (2026-11-24). All five keys default to 0, so the
     * binary behaves exactly like 830bb4f3 until an experiment asks for one
     * feature. hs_suspend is separate from hs on purpose: configuring Host
     * Sleep is harmless, but sending it from the suspend callback changes the
     * S4 path that was verified on 2026-11-23, so that step needs its own key.
     */
    UInt32 hs = 0, hsSuspend = 0, autoDs = 0, psMode = 0, uapsd = 0;
    PE_parse_boot_argn("mw8897.re_batch", &batch, sizeof(batch));
    PE_parse_boot_argn("mw8897.re_psmode", &ps, sizeof(ps));
    PE_parse_boot_argn("mw8897.re_chanregion", &chan, sizeof(chan));
    PE_parse_boot_argn("mw8897.re_evtbd", &evtbd, sizeof(evtbd));
    PE_parse_boot_argn("mw8897.re_desc36", &d36, sizeof(d36));
    PE_parse_boot_argn("mw8897.ht_self", &htSelf, sizeof(htSelf));
    PE_parse_boot_argn("mw8897.ht_cfg", &htCfg, sizeof(htCfg));
    PE_parse_boot_argn("mw8897.wmm", &wmm, sizeof(wmm));
    PE_parse_boot_argn("mw8897.vht", &vht, sizeof(vht));
    PE_parse_boot_argn("mw8897.tx_ba", &txBa, sizeof(txBa));
    PE_parse_boot_argn("mw8897.rxba", &rxba, sizeof(rxba));
    /* Parsed here, before the tune block, because the tune file wins. */
    PE_parse_boot_argn("mw8897.resetmode", &resetMode, sizeof(resetMode));
    PE_parse_boot_argn("mw8897.fwshutdown", &fwShutdown, sizeof(fwShutdown));
    /*
     * `restart` had the same bug `resetmode` was fixed for: only the boot-arg
     * was read, so `restart=1` in the tune file did nothing and the 30 s
     * watchdog kept logging "radio restart disabled (mw8897.restart=1 enables
     * it)" while that exact line sat in the file - measured 2026-11-11 13:52
     * (b905e5dd, tune restart=1, log "disabled", mw8897.restarts stuck at 0).
     * Every other knob is tune-first; this one now is too.
     */
    PE_parse_boot_argn("mw8897.restart", &restart, sizeof(restart));
    PE_parse_boot_argn("mw8897.pmcsrforce", &pmcsrForce, sizeof(pmcsrForce));
    /* Parsed before the tune block, so a tune-file key still wins. */
    PE_parse_boot_argn("mw8897.memscan", &memScan, sizeof(memScan));
    PE_parse_boot_argn("mw8897.memscan_period", &memScanPeriod,
                       sizeof(memScanPeriod));
    PE_parse_boot_argn("mw8897.memscan_capture", &memScanCapture,
                       sizeof(memScanCapture));
    PE_parse_boot_argn("mw8897.memscan_dump", &memScanDump, sizeof(memScanDump));
    PE_parse_boot_argn("mw8897.memscan_stable", &memScanStable,
                       sizeof(memScanStable));
    PE_parse_boot_argn("mw8897.memscan_base", &memScanBase, sizeof(memScanBase));
    PE_parse_boot_argn("mw8897.memscan_window", &memScanWindow,
                       sizeof(memScanWindow));
    PE_parse_boot_argn("mw8897.memscan_gap", &memScanGap, sizeof(memScanGap));
    PE_parse_boot_argn("mw8897.memscan_words", &memScanWords,
                       sizeof(memScanWords));
    PE_parse_boot_argn("mw8897.ptrflush", &ptrFlush, sizeof(ptrFlush));
    PE_parse_boot_argn("mw8897.aspm_fix", &aspmFix, sizeof(aspmFix));
    PE_parse_boot_argn("mw8897.aspm_parent", &aspmParent, sizeof(aspmParent));
    PE_parse_boot_argn("mw8897.rail_test", &railTest, sizeof(railTest));
    PE_parse_boot_argn("mw8897.d3cold", &d3cold, sizeof(d3cold));
    PE_parse_boot_argn("mw8897.flr", &flr, sizeof(flr));
    PE_parse_boot_argn("mw8897.flr_test", &flrTest, sizeof(flrTest));
    PE_parse_boot_argn("mw8897.hs", &hs, sizeof(hs));
    PE_parse_boot_argn("mw8897.hs_suspend", &hsSuspend, sizeof(hsSuspend));
    PE_parse_boot_argn("mw8897.auto_ds", &autoDs, sizeof(autoDs));
    PE_parse_boot_argn("mw8897.ps_mode", &psMode, sizeof(psMode));
    PE_parse_boot_argn("mw8897.uapsd", &uapsd, sizeof(uapsd));
    PE_parse_boot_argn("mw8897.aspmsurvey", &aspmSurvey, sizeof(aspmSurvey));
    /*
     * Runtime knobs, file first-class (2026-11-10). The tune file overrides the
     * boot-arg, not the other way round: an experiment then costs a file write
     * and a reboot, never an NVRAM edit, and one build serves the whole matrix.
     */
    /*
     * 1024 bytes of headroom. At 512 a tune file whose comments came first had
     * its keys truncated and the driver silently ran the defaults - measured
     * 2026-11-10 20:03 (rxba=2/rxauto=0 in the file, rxba=0/rxauto=1 in the log).
     */
    char tune[1024];
    fSoftc.tuneFileSeen = mwTuneRead(tune, sizeof(tune));
    if (fSoftc.tuneFileSeen) {
        rxba     = mwTuneValue(tune, "rxba", rxba);
        rxAmsdu  = mwTuneValue(tune, "rx_amsdu", rxAmsdu);
        rxPulseUs = mwTuneValue(tune, "rx_pulse_us", rxPulseUs);
        reorMs   = mwTuneValue(tune, "reor_ms", reorMs);
        rxauto   = mwTuneValue(tune, "rxauto", rxauto);
        frzprobe = mwTuneValue(tune, "frzprobe", frzprobe);
        /*
         * The rest of the association/PHY matrix, same file so one binary can
         * run every experiment without a rebuild or an NVRAM edit. The freeze
         * survives BA being off (measured 2026-11-09 14:41, 45 min in) and even
         * survives the host never touching the ring (2026-11-10 20:07,
         * rxauto=0, nudges/resyncs 0), so the next question is what the
         * firmware's 11n/HT/WMM processing itself contributes: ht_cfg=0 stops
         * HostCmd 0x00CD, wmm=0 drops the WMM IE, ht_self=0 echoes the AP's HT
         * caps verbatim.
         */
        htCfg    = mwTuneValue(tune, "ht_cfg", htCfg);
        wmm      = mwTuneValue(tune, "wmm", wmm);
        htSelf   = mwTuneValue(tune, "ht_self", htSelf);
        vht      = mwTuneValue(tune, "vht", vht);
        txBa     = mwTuneValue(tune, "tx_ba", txBa);
        txAmsdu  = mwTuneValue(tune, "tx_amsdu", txAmsdu);
        fastJoin = mwTuneValue(tune, "fast_join", fastJoin);
        /* Firmware dump: bytes to pull on a declared data-path loss, and an
         * optional one-shot run on a healthy chip to prove the plumbing. */
        fwdump    = mwTuneValue(tune, "fwdump", fwdump);
        fwdumptest = mwTuneValue(tune, "fwdumptest", fwdumptest);
        frzstall  = mwTuneValue(tune, "frzstall", frzstall);
        /* Recovery method for a wedged RX: see mwRadioRestart / mwPmCycle. */
        resetMode = mwTuneValue(tune, "resetmode", resetMode);
        /* Orderly firmware stop before that reset: see mwFwShutdown. */
        fwShutdown = mwTuneValue(tune, "fwshutdown", fwShutdown);
        /* Automatic recovery ladder: see mwRadioRestart. */
        restart = mwTuneValue(tune, "restart", restart);
        pmcsrForce = mwTuneValue(tune, "pmcsrforce", pmcsrForce);
        /* HostCmd 0x0086 firmware-memory probe: see mwMemProbe. */
        memProbe     = mwTuneValue(tune, "memprobe", memProbe);
        memProbeTest = mwTuneValue(tune, "memprobetest", memProbeTest);
        /* Chunked ITCM scan: see mwMemScanTick. */
        memScan        = mwTuneValue(tune, "memscan", memScan);
        memScanPeriod  = mwTuneValue(tune, "memscan_period", memScanPeriod);
        memScanCapture = mwTuneValue(tune, "memscan_capture", memScanCapture);
        memScanDump    = mwTuneValue(tune, "memscan_dump", memScanDump);
        memScanStable  = mwTuneValue(tune, "memscan_stable", memScanStable);
        memScanBase    = mwTuneValue(tune, "memscan_base", memScanBase);
        memScanWindow  = mwTuneValue(tune, "memscan_window", memScanWindow);
        memScanGap     = mwTuneValue(tune, "memscan_gap", memScanGap);
        memScanWords   = mwTuneValue(tune, "memscan_words", memScanWords);
        ptrFlush       = mwTuneValue(tune, "ptrflush", ptrFlush);
        aspmSurvey     = mwTuneValue(tune, "aspmsurvey", aspmSurvey);
        aspmFix        = mwTuneValue(tune, "aspm_fix", aspmFix);
        aspmParent     = mwTuneValue(tune, "aspm_parent", aspmParent);
        railTest       = mwTuneValue(tune, "rail_test", railTest);
        d3cold         = mwTuneValue(tune, "d3cold", d3cold);
        flr            = mwTuneValue(tune, "flr", flr);
        flrTest        = mwTuneValue(tune, "flr_test", flrTest);
        /* RX-stall discriminator: see the declarations above. */
        rssiMs      = mwTuneValue(tune, "rssi_ms", rssiMs);
        scanRefresh = mwTuneValue(tune, "scan_refresh", scanRefresh);
        scanExt     = mwTuneValue(tune, "scan_ext", scanExt);
        scanGapMs   = mwTuneValue(tune, "scan_gap_ms", scanGapMs);
        scanChunk   = mwTuneValue(tune, "scan_chunk", scanChunk);
        scanBgInterval = mwTuneValue(tune, "scan_bg_interval", scanBgInterval);
        /* P7: every feature has its own key and stays off unless asked for. */
        hs          = mwTuneValue(tune, "hs", hs);
        hsSuspend   = mwTuneValue(tune, "hs_suspend", hsSuspend);
        autoDs      = mwTuneValue(tune, "auto_ds", autoDs);
        psMode      = mwTuneValue(tune, "ps_mode", psMode);
        uapsd       = mwTuneValue(tune, "uapsd", uapsd);
    }
    PE_parse_boot_argn("mw8897.fast_join", &fastJoin, sizeof(fastJoin));
    PE_parse_boot_argn("mw8897.scan_dwell", &dwellMs, sizeof(dwellMs));
    /* Parsed before the tune block: the tune file wins, as everywhere else. */
    PE_parse_boot_argn("mw8897.rssi_ms", &rssiMs, sizeof(rssiMs));
    PE_parse_boot_argn("mw8897.scan_refresh", &scanRefresh, sizeof(scanRefresh));

    fSoftc.htSelfIe    = (htSelf != 0);
    fSoftc.htCfg       = (htCfg != 0);
    fSoftc.wmmIe       = (wmm != 0);
    fSoftc.vhtOn       = (vht != 0);
    fSoftc.txBaOn = txBa == 1 || (txBa == 2 && rxba == 1);
    fSoftc.txAmsduOn = txAmsdu == 1 || (txAmsdu == 2 && rxba == 1);
    fSoftc.rxAmsduOn   = rxAmsdu != 0;
    fSoftc.rxPulseUs = rxPulseUs >= 200 && rxPulseUs <= 500 ? rxPulseUs : 0;
    fSoftc.rxbaMode    = (UInt8)(rxba <= 2 ? rxba : 2);
    fSoftc.rxReorTimeoutMs = (reorMs >= 5u && reorMs <= 5000u) ? reorMs : 0;
    fSoftc.rxAuto      = (rxauto != 0);
    /* Probe window: 200 ms .. 30 min. Outside that range the value is a typo. */
    fSoftc.frzProbeMs  = (frzprobe >= 200u && frzprobe <= 1800000u) ? frzprobe : 0;
    /* Dump budget: 1 KB .. 64 KB (the static buffer's ceiling). */
    fSoftc.fwDumpBudget = (fwdump >= 1024u && fwdump <= MW8897_FW_DUMP_CAP)
                          ? fwdump : 0;
    fSoftc.fwDumpTestMs = (fwdumptest >= 1000u && fwdumptest <= 1800000u)
                          ? fwdumptest : 0;
    fSoftc.frzStallSec = (frzstall >= 10u && frzstall <= 1800u) ? frzstall : 0;
    fSoftc.memProbeOn = (memProbe != 0);
    fSoftc.memProbeTestMs = (memProbeTest >= 1000u && memProbeTest <= 1800000u)
                            ? memProbeTest : 0;
    /*
     * Chunked ITCM scan. 10 s .. 1 h between passes; a capture pass is capped
     * at 60 s because it runs before the link rebuild; memscan_dump is capped
     * at the 8 slots the log path uses; a chunk is a candidate once it has
     * been unchanged for memscan_stable passes (2 = unchanged in three).
     */
    fSoftc.memScanOn = (memScan != 0);
    fSoftc.memScanPeriodMs =
        (memScanPeriod >= 10000u && memScanPeriod <= 3600000u)
        ? memScanPeriod : 300000u;
    fSoftc.memScanCaptureMs =
        (memScanCapture >= 1000u && memScanCapture <= 60000u)
        ? memScanCapture : 15000u;
    fSoftc.memScanDump = (memScanDump >= 1u && memScanDump <= 8u)
                         ? memScanDump : 4u;
    fSoftc.memScanStableMin = (memScanStable >= 1u && memScanStable <= 16u)
                              ? memScanStable : 2u;
    /* 64 KB window: the base must be word aligned and leave room for it. */
    fSoftc.memScanBase = ((memScanBase & 3u) == 0 && memScanBase <= 0xFFFE0000u)
                         ? memScanBase : MW_MEMSCAN_BASE;
    fSoftc.memScanBaseBad = 0;
    /*
     * 0 = no windowing (one continuous pass). Otherwise a multiple of the
     * 64-word chunk, at most the whole 64 KB window.
     */
    fSoftc.memScanWindow = (memScanWindow >= MW_MEMSCAN_CHUNK_WORDS &&
                            memScanWindow <= MW_MEMSCAN_CHUNKS *
                                             MW_MEMSCAN_CHUNK_WORDS &&
                            (memScanWindow % MW_MEMSCAN_CHUNK_WORDS) == 0)
                           ? memScanWindow : 0;
    fSoftc.memScanGapMs = (memScanGap <= 10000u) ? memScanGap : 0;
    fSoftc.memScanPauseUntil = 0;
    fSoftc.memScanPassFails = 0;
    /*
     * Words per pass, as a chunk count. 2026-11-22: 0x04000000 answers reads
     * up to 0x04007fff and the firmware dies at the first read past it, so the
     * window needs to stop at 8192 words instead of walking the full 64 KB.
     */
    fSoftc.memScanChunks =
        (memScanWords >= MW_MEMSCAN_CHUNK_WORDS &&
         memScanWords <= MW_MEMSCAN_CHUNKS * MW_MEMSCAN_CHUNK_WORDS &&
         (memScanWords % MW_MEMSCAN_CHUNK_WORDS) == 0)
        ? (memScanWords / MW_MEMSCAN_CHUNK_WORDS)
        : MW_MEMSCAN_CHUNKS;
    fSoftc.memScanChunk = 0;
    fSoftc.memScanPass = 0;
    fSoftc.memScanLogged = 0;
    fSoftc.memScanStartMs = 0;
    fSoftc.memScanNextMs = 0;          /* first pass starts once the link is idle */
    fSoftc.memScanCandChunk = 0xFFFFFFFFu;
    fSoftc.memScanPubPass = 0;
    fSoftc.ptrFlush = (ptrFlush != 0);
    fSoftc.aspmSurveyOff = (aspmSurvey == 0) ? 1u : 0u;
    fSoftc.aspmFix = (aspmFix != 0);
    fSoftc.aspmParentOnly = (aspmParent != 0);
    fSoftc.aspmParentFixed = 0;
    fSoftc.railTest = (railTest != 0);
    fSoftc.d3coldTest = (d3cold != 0);
    fSoftc.flr = (flr != 0);
    fSoftc.flrTest = (flrTest != 0);
    fSoftc.aspmL1ssCap = 0xFFFFFFFFu;
    fSoftc.aspmL1ssCtl = 0xFFFFFFFFu;
    fSoftc.aspmParentL1ssCtl = 0xFFFFFFFFu;
    fSoftc.fastJoin    = (fastJoin != 0);
    fSoftc.scanDwellMs = (dwellMs >= 30 && dwellMs <= 500) ? dwellMs : 0;
    fSoftc.linkPeriodMs   = (rssiMs <= 3600000u) ? rssiMs : 2000u;
    fSoftc.linkLastMs     = 0;
    fSoftc.scanRefreshOff = (scanRefresh == 0) ? 1u : 0u;
    fSoftc.extScanOn      = (scanExt != 0) ? 1u : 0u;
    fSoftc.extScanBg      = (scanExt == 2u) ? 1u : 0u;
    fSoftc.extScanGapMs   = (scanGapMs <= 60000u) ? scanGapMs : 2000u;
    // Coalesce repeated UI starts into one scheduled cycle (cfg80211.c).
    if (fSoftc.extScanBg && fSoftc.extScanGapMs < MwScheduledMinMs)
        fSoftc.extScanGapMs = MwScheduledMinMs;
    fSoftc.extScanChunk   = (scanChunk >= 1u && scanChunk <= 38u) ? scanChunk : 38u;
    fSoftc.bgScanIntervalMs = (scanBgInterval >= 1000u && scanBgInterval <= 60000u) ? scanBgInterval : 15000u;
    /*
     * P7: these keys only arm the feature. Nothing is sent from here; the
     * association / service paths below act on the flags, so a boot with all
     * five zero never reaches the new command builders.
     */
    fSoftc.hsOn        = (hs != 0) ? 1u : 0u;
    fSoftc.hsSuspendOn = (hsSuspend != 0) ? 1u : 0u;
    fSoftc.autoDsOn    = (autoDs != 0) ? 1u : 0u;
    fSoftc.psModeOn    = (psMode != 0) ? 1u : 0u;
    fSoftc.uapsdOn     = (uapsd != 0) ? 1u : 0u;
    fSoftc.psState     = MW_PS_AWAKE;
    fSoftc.psModeApplied = 0;
    fSoftc.reBatch      = (batch != 0);
    fSoftc.rePsMode     = fSoftc.reBatch && (ps != 0);
    fSoftc.reChanRegion = fSoftc.reBatch && (chan != 0);
    fSoftc.reDesc36     = fSoftc.reBatch && (d36 != 0);
    fSoftc.restartEnabled = restart != 0;
    /* Anything outside 1..4 is a typo: keep the historical ladder. */
    fSoftc.resetMode = (UInt8)((resetMode >= 1 && resetMode <= 4) ? resetMode : 1);
    /*
     * fwshutdown: 0/1 are explicit; unset (2) follows the reset method. Judge
     * the validated mode, so `resetmode=99` silently falls back to the ladder
     * and takes the shutdown with it.
     */
    if (fwShutdown > 1)
        fwShutdown = (fSoftc.resetMode == 3 || fSoftc.resetMode == 4) ? 1 : 0;
    fSoftc.fwShutdownOn = (UInt8)((fwShutdown == 1) ? 1 : 0);
    fSoftc.pmcsrForce   = (UInt8)((pmcsrForce == 1) ? 1 : 0);
    fSoftc.resetFails = 0;

    UInt32 n = evtbd;
    if (!fSoftc.reBatch || n < MW8897_MAX_EVT_BD)
        n = MW8897_MAX_EVT_BD;
    if (n > MW8897_MAX_EVT_BD_HW)
        n = MW8897_MAX_EVT_BD_HW;
    fSoftc.evtBdCount = n;

    MWLOG("re: batch=%d ps=%d chanregion=%d evtbd=%u desc36=%d ht_self=%d "
          "ht_cfg=%d wmm=%d fast_join=%d dwell=%u rxba=%u rxauto=%d frzprobe=%u "
          "tune=%d fwdump=%u fwdumptest=%u frzstall=%u resetmode=%u fwshutdown=%d "
          "memprobe=%d restart=%d pmcsrforce=%d rssi_ms=%u scan_refresh=%d "
          "memscan=%d memscan_period=%u memscan_capture=%u memscan_dump=%u "
          "memscan_stable=%u memscan_base=0x%08x memscan_window=%u "
          "memscan_gap=%u memscan_words=%u ptrflush=%d aspmsurvey=%d "
          "hs=%d hs_suspend=%d auto_ds=%d ps_mode=%d uapsd=%d aspm_parent=%d",
          /* The values below are AFTER the tune-file overrides, so this line is
           * the record of what the boot actually ran with. */
          (int)fSoftc.reBatch, (int)fSoftc.rePsMode, (int)fSoftc.reChanRegion,
          n, (int)fSoftc.reDesc36, (int)fSoftc.htSelfIe,
          (int)fSoftc.htCfg, (int)fSoftc.wmmIe, (int)fSoftc.fastJoin,
          (unsigned)(fSoftc.scanDwellMs ? fSoftc.scanDwellMs : 60),
          (unsigned)fSoftc.rxbaMode, (int)fSoftc.rxAuto,
          (unsigned)fSoftc.frzProbeMs, (int)fSoftc.tuneFileSeen,
          (unsigned)fSoftc.fwDumpBudget, (unsigned)fSoftc.fwDumpTestMs,
          (unsigned)fSoftc.frzStallSec, (unsigned)fSoftc.resetMode,
          (int)fSoftc.fwShutdownOn, (int)fSoftc.memProbeOn,
          (int)fSoftc.restartEnabled, (int)fSoftc.pmcsrForce,
          (unsigned)fSoftc.linkPeriodMs, (int)(fSoftc.scanRefreshOff == 0),
          (int)fSoftc.memScanOn, (unsigned)fSoftc.memScanPeriodMs,
          (unsigned)fSoftc.memScanCaptureMs, (unsigned)fSoftc.memScanDump,
          (unsigned)fSoftc.memScanStableMin, fSoftc.memScanBase,
          (unsigned)fSoftc.memScanWindow, (unsigned)fSoftc.memScanGapMs,
          (unsigned)(fSoftc.memScanChunks * MW_MEMSCAN_CHUNK_WORDS),
          (int)fSoftc.ptrFlush,
          (int)(fSoftc.aspmSurveyOff == 0),
          (int)fSoftc.hsOn, (int)fSoftc.hsSuspendOn,
          (int)fSoftc.autoDsOn, (int)fSoftc.psModeOn, (int)fSoftc.uapsdOn,
          (int)fSoftc.aspmParentOnly);
}

/*
 * Sleep-cookie probe and wake, ported from mwifiex pcie.c:
 *   - pcie.c:268-292  mwifiex_pcie_ok_to_access_hw(): chip usable only when the
 *     cookie still reads FW_AWAKE_COOKIE;
 *   - pcie.c:650-692  mwifiex_pm_wakeup_card(): write FIRMWARE_READY_PCIE to
 *     fw_status (SCRATCH_3) and poll the host interrupt, 15 tries at 500 us and
 *     then 35 tries at 10 ms. That second, slower phase is the 88W8897 fix
 *     (upstream commit series "Work around firmware bugs on 88W8897 chip"):
 *     this firmware sometimes ignores a wakeup entirely, and the short loop
 *     alone gives up while the card is still waking.
 *
 * Called only when the cookie says the card is asleep. The earlier PROBE C
 * wrote fw_status unconditionally after a timeout and made things worse; the
 * missing precondition was exactly this check.
 */
bool
Marvell8897::mwFwAsleep()
{
    if (fSoftc.sleepCookie == NULL)
        return false;
    const UInt32 cookie =
        *(volatile UInt32 *)fSoftc.sleepCookie->getBytesNoCopy();
    return cookie != MW8897_FW_AWAKE_COOKIE;
}

bool
Marvell8897::mwWakeCard()
{
    if (!fSoftc.hwEnabled || fSoftc.radioDegraded)
        return false;

    for (int i = 0; i < 15; i++) {
        hwWrite(MW8897_SCRATCH_3, MW8897_FW_READY);
        if (hwRead(MW8897_HOST_INT_STATUS) != 0)
            return true;
        IODelay(500);
    }
    for (int i = 0; i < 35; i++) {
        hwWrite(MW8897_SCRATCH_3, MW8897_FW_READY);
        if (hwRead(MW8897_HOST_INT_STATUS) != 0)
            return true;
        IOSleep(10);
    }
    return false;
}

/*
 * DIS_AUTO_PS, twice: BITMAP_STA_PS (0x10) then BITMAP_AUTO_DS (0x01).
 * mwifiex sends them as two commands (sta_ioctl.c:824-828) and the firmware
 * expects one bitmap per request, so this mirrors that instead of OR-ing them.
 * A failure stops the second command and is not fatal: the radio must still
 * come up when only the power hint is unsupported.
 */
bool
Marvell8897::mwReDisablePs()
{    static const UInt16 bitmaps[2] = { 0x0010, 0x0001 };

    for (UInt32 i = 0; i < 2; i++) {
        MwPsModeCmd ps;
        ps.action    = 0x00FE;          /* DIS_AUTO_PS (fw.h:436) */
        ps.ps_bitmap = bitmaps[i];
        MwCmdReply resp;
        UInt16 size = 0, result = 0;
        if (!hwSendCommand(HOSTCMD_PS_MODE_ENH, 1, sizeof(ps), &ps, 300,
                           resp, &size, &result)) {
            MWLOG("ps: DIS_AUTO_PS bitmap=0x%04x got no response", bitmaps[i]);
            return false;
        }
        MWLOG("ps: DIS_AUTO_PS bitmap=0x%04x result=0x%04x",
              bitmaps[i], result);
        if (result != 0)
            return false;
    }
    return true;
}

/* ------------------------------------------------------------------ */
/* P7 power management (2026-11-24)                                   */
/*                                                                    */
/* A deliberately small port of mwifiex's firmware power state: the    */
/* host-side cookie/wake primitives already exist (mwWakeCard,         */
/* mwFwAsleep, mwCompleteSleepConfirm); this layer adds the state, the   */
/* Host Sleep commands, Auto Deep Sleep and 802.11 PS, all behind tune */
/* keys that default to 0. With every key at 0 mwPsTick/mwPsEvent are  */
/* no-ops and the only PS traffic remains mwReDisablePs().             */
/* ------------------------------------------------------------------ */

static const char *
mwPsName(UInt32 state)
{
    switch (state) {
    case MW_PS_AWAKE:             return "awake";
    case MW_PS_SLEEP_PENDING:     return "sleep-pending";
    case MW_PS_SLEEP_CONFIRM:     return "sleep-confirm";
    case MW_PS_SLEEP:             return "sleep";
    case MW_PS_WAKE_PENDING:      return "wake-pending";
    case MW_PS_RECOVERY_REQUIRED: return "recovery";
    default:                      return "?";
    }
}

void
Marvell8897::mwPsSetState(UInt32 state, const char *why)
{
    bool changed = false;
    if (fSoftc.psLock != NULL)
        IOLockLock(fSoftc.psLock);
    if (fSoftc.psState != state) {
        fSoftc.psState = state;
        fSoftc.psStateMs = mwAbsMs();
        fSoftc.psTransitions++;
        changed = true;
    }
    if (fSoftc.psLock != NULL)
        IOLockUnlock(fSoftc.psLock);
    if (changed && (fSoftc.psTransitions <= 8 ||
                    (fSoftc.psTransitions & 0x3f) == 0))
        MWLOG("psm: state=%s (%s)", mwPsName(state), why ? why : "?");
}

void
Marvell8897::mwPsReset(const char *why)
{
    if (fSoftc.psLock != NULL)
        IOLockLock(fSoftc.psLock);
    fSoftc.psState = MW_PS_AWAKE;
    fSoftc.psStateMs = mwAbsMs();
    fSoftc.hsConfigured = 0;
    fSoftc.hsActivated = 0;
    fSoftc.hsActPending = 0;
    fSoftc.psModeApplied = 0;
    fSoftc.autoDsEnables = 0;
    fSoftc.autoDsFails = 0;
    if (fSoftc.psLock != NULL)
        IOLockUnlock(fSoftc.psLock);
    if (fSoftc.hsOn || fSoftc.autoDsOn || fSoftc.psModeOn)
        MWLOG("psm: reset to awake (%s) hs=%u auto_ds=%u ps_mode=%u",
              why ? why : "?", (unsigned)fSoftc.hsOn,
              (unsigned)fSoftc.autoDsOn, (unsigned)fSoftc.psModeOn);
}

/*
 * Event bookkeeping. Called from hwPollEventsOwned() with no command in flight;
 * the actual command work (HS activate) is queued for mwPsTick() because the
 * event drain also runs inside hwSendCommand()'s wait loop.
 */
void
Marvell8897::mwPsEvent(UInt32 eid)
{
    switch (eid) {
    case 0x00a:                     /* EVENT_PS_AWAKE */
        fSoftc.psAwakeEvents++;
        if (!fSoftc.psModeOn && !fSoftc.autoDsOn)
            break;
        mwPsSetState(MW_PS_AWAKE, "PS_AWAKE");
        break;
    case 0x00b:                     /* EVENT_PS_SLEEP */
        fSoftc.psSleepEvents++;
        if (!fSoftc.psModeOn && !fSoftc.autoDsOn)
            break;
        if (fSoftc.psState == MW_PS_AWAKE)
            mwPsSetState(MW_PS_SLEEP_PENDING, "PS_SLEEP");
        break;
    case 0x010:                     /* EVENT_DEEP_SLEEP_AWAKE */
        fSoftc.psDeepAwake++;
        fSoftc.autoDsAwakes++;
        if (fSoftc.autoDsOn)
            mwPsSetState(MW_PS_AWAKE, "DEEP_SLEEP_AWAKE");
        break;
    case 0x047:                     /* EVENT_HS_ACT_REQ */
        fSoftc.hsActReqs++;
        if (fSoftc.hsOn && !fSoftc.hsActivated)
            fSoftc.hsActPending = 1;
        break;
    default:
        break;
    }
}

/*
 * Service-thread work. Runs with no HostCmd in flight (the caller checks),
 * so it is the only place that may turn a queued event into a command.
 */
void
Marvell8897::mwPsTick()
{
    if (!fSoftc.hsOn && !fSoftc.autoDsOn && !fSoftc.psModeOn)
        return;
    if (fSoftc.resumeReinit || fSoftc.cmdInFlight || fSoftc.radioDegraded)
        return;

    if (fSoftc.sta.scan || fSoftc.refreshPending || fSoftc.chipGate || mwCommandBusy()) return;
    if (fSoftc.hsActPending) {
        fSoftc.hsActPending = 0;
        (void)mwHsActivate();
    }

    /*
     * Auto Deep Sleep is enabled once per association, after the firmware link
     * exists. A failure is not retried every tick: one attempt, then the flag
     * stays cold until the next association resets it.
     */
    if (fSoftc.autoDsOn && fSoftc.assocAid != 0 &&
        fSoftc.autoDsEnables == 0 && fSoftc.autoDsFails == 0)
        (void)mwAutoDsSet(true);

    /*
     * 802.11 PS follows net80211's F_PMGTON. The HAL only translates the flag;
     * it never decides on its own when to sleep (design §5.2).
     */
    if (fSoftc.psModeOn && fSoftc.assocAid != 0) {
        const UInt32 want =
            (fSoftc.ic.ic_flags & IEEE80211_F_PMGTON) ? 1u : 0u;
        if (want != fSoftc.psModeApplied)
            (void)mwPsModeSet(want != 0);
    }

    // init.c:283-290 and cmdevt.c:298-362: submit a real SLEEP_CONFIRM.
    // Use the same wire owner as normal commands, including sequence checks.
    if (fSoftc.psState == MW_PS_SLEEP_PENDING && mwSleepAllowed()) {
        const UInt16 body[] = { MwSleepConfirm, MwResponseNeeded };
        MwCmdReply reply;
        UInt16 size, result;
        mwPsSetState(MW_PS_SLEEP_CONFIRM, "confirm pending");
        if (!hwSendCommand(HOSTCMD_PS_MODE_ENH, MwSleepConfirm, sizeof(body),
                           body, 2000, reply, &size, &result) || result)
            mwPsSetState(MW_PS_AWAKE, "confirm not completed");
    }

    if (fSoftc.psState == MW_PS_SLEEP_CONFIRM) {
        const UInt64 age = mwAbsMs() - fSoftc.psStateMs;
        if (age >= 2000u) {
            MWLOG("psm: sleep confirm timed out after %u ms, waking",
                  (unsigned)age);
            if (mwWakeCard()) {
                mwPsSetState(MW_PS_AWAKE, "confirm timeout, wake ok");
            } else {
                fSoftc.psRecoveries++;
                mwPsSetState(MW_PS_RECOVERY_REQUIRED,
                             "confirm timeout, wake failed");
                MWLOG("psm: firmware did not wake; PS stays off for this boot");
                fSoftc.psModeOn = 0;
                fSoftc.autoDsOn = 0;
            }
        }
    }
}

/*
 * Host Sleep, mwifiex sta_cmd.c:333-395 / fw.h:1339-1360.
 * Configure sends conditions 0 (HS_CFG_COND_DEF) and the PS-in-HS TLV; the
 * firmware answers with EVENT_HS_ACT_REQ, and mwHsActivate() completes it.
 */
bool
Marvell8897::mwHsEnable()
{
    if (!fSoftc.hsOn)
        return false;
    MwHsCfgFull hs;
    memset(&hs, 0, sizeof(hs));
    hs.cfg.action     = 0x0001;             /* HS_CONFIGURE                  */
    hs.cfg.conditions = 0;                  /* HS_CFG_COND_DEF               */
    hs.cfg.gpio       = 0xFF;               /* HS_CFG_GPIO_DEF               */
    hs.cfg.gap        = 0xFF;               /* HS_CFG_GAP_DEF                */
    hs.tlv.type       = 0x01B5;             /* TLV_TYPE_PS_PARAMS_IN_HS      */
    hs.tlv.len        = 8;
    hs.tlv.hsWakeInterval = 100;            /* HS_DEF_WAKE_INTERVAL          */
    hs.tlv.hsInactTimeout = 50;             /* HS_DEF_INACTIVITY_TIMEOUT     */

    MwCmdReply resp;
    UInt16 size = 0, result = 0;
    if (!hwSendCommand(HOSTCMD_HS_CFG_ENH, 1, sizeof(hs), &hs, 1000,
                       resp, &size, &result)) {
        MWLOG("hs: configure got no response");
        return false;
    }
    fSoftc.hsConfigured = 1;
    MWLOG("hs: configured result=0x%04x", result);
    return result == 0;
}

bool
Marvell8897::mwHsActivate()
{
    if (!fSoftc.hsOn)
        return false;
    MwHsActCmd act;
    act.action   = 0x0002;                  /* HS_ACTIVATE                   */
    act.respCtrl = 0x0001;                  /* RESP_NEEDED                   */
    MwCmdReply resp;
    UInt16 size = 0, result = 0;
    if (!hwSendCommand(HOSTCMD_HS_CFG_ENH, 1, sizeof(act), &act, 1000,
                       resp, &size, &result)) {
        MWLOG("hs: activate got no response");
        return false;
    }
    if (result == 0) {
        fSoftc.hsActivated = 1;
        MWLOG("hs: activated");
    } else {
        MWLOG("hs: activate result=0x%04x", result);
    }
    return result == 0;
}

bool
Marvell8897::mwHsCancel()
{
    if (!fSoftc.hsOn)
        return false;
    MwHsCfgCmd hs;
    memset(&hs, 0, sizeof(hs));
    hs.action     = 0x0001;                 /* HS_CONFIGURE                  */
    hs.conditions = 0xFFFFFFFFu;            /* HS_CFG_CANCEL                 */
    hs.gpio       = 0xFF;
    hs.gap        = 0xFF;
    MwCmdReply resp;
    UInt16 size = 0, result = 0;
    if (!hwSendCommand(HOSTCMD_HS_CFG_ENH, 1, sizeof(hs), &hs, 1000,
                       resp, &size, &result)) {
        MWLOG("hs: cancel got no response");
        return false;
    }
    fSoftc.hsConfigured = 0;
    fSoftc.hsActivated = 0;
    fSoftc.hsCancelled++;
    MWLOG("hs: cancelled result=0x%04x", result);
    return result == 0;
}

/*
 * Auto Deep Sleep (PS_MODE_ENH EN/DIS_AUTO_PS, BITMAP_AUTO_DS) with the
 * deep_sleep_timeout TLV; mwifiex sta_cmd.c:2497-2504, cmdevt.c:1353-1378.
 */
bool
Marvell8897::mwAutoDsSet(bool on)
{
    if (!fSoftc.autoDsOn)
        return false;
    MwPsEnhCmd ps;
    memset(&ps, 0, sizeof(ps));
    ps.action   = on ? 0x00FF : 0x00FE;     /* EN_AUTO_PS / DIS_AUTO_PS      */
    ps.psBitmap = 0x0001;                   /* BITMAP_AUTO_DS                */
    UInt16 len = 4;
    if (on) {
        ps.tlv.ds.type = 0x0173;             /* TLV_TYPE_AUTO_DS_PARAM        */
        ps.tlv.ds.len = 2;
        ps.tlv.ds.deepSleepTimeout = 100;    /* DEEP_SLEEP_IDLE_TIME          */
        len = (UInt16)(4 + sizeof(ps.tlv.ds));
    }
    MwCmdReply resp;
    UInt16 size = 0, result = 0;
    if (!hwSendCommand(HOSTCMD_PS_MODE_ENH, 1, len, &ps, 1000,
                       resp, &size, &result) || result != 0) {
        fSoftc.autoDsFails++;
        MWLOG("autods: %s failed (result=0x%04x)", on ? "enable" : "disable",
              result);
        return false;
    }
    if (on) {
        fSoftc.autoDsEnables++;
        MWLOG("autods: enabled (idle_timeout=100)");
    } else {
        MWLOG("autods: disabled");
    }
    return true;
}

/*
 * 802.11 Power Save (PS_MODE_ENH EN/DIS_AUTO_PS, BITMAP_STA_PS) plus the
 * mwifiex PS parameter TLV. UAPSD is not enabled: the capability of this
 * firmware/AP pair is still unverified (design §5.2).
 */
bool
Marvell8897::mwPsModeSet(bool on)
{
    if (!fSoftc.psModeOn)
        return false;
    MwPsEnhCmd ps;
    memset(&ps, 0, sizeof(ps));
    ps.action   = on ? 0x00FF : 0x00FE;
    ps.psBitmap = 0x0010;                   /* BITMAP_STA_PS                 */
    UInt16 len = 4;
    if (on) {
        ps.tlv.ps.type = 0x0172;             /* TLV_TYPE_PS_PARAM             */
        ps.tlv.ps.len = sizeof(MwPsParam);
        /*
         * The seven parameters are the adapter defaults mwifiex starts with
         * (main.c:318-442): no null-packet interval, one DTIM, three missed
         * beacons, listen interval 1, ad-hoc wake 0, mode 0, delay 0.
         */
        ps.tlv.ps.param.nullPktInterval = 0;
        ps.tlv.ps.param.multipleDtims = 1;
        ps.tlv.ps.param.bcnMissTimeout = 3;
        ps.tlv.ps.param.localListenInterval = 1;
        ps.tlv.ps.param.adhocWakePeriod = 0;
        ps.tlv.ps.param.mode = 0;
        ps.tlv.ps.param.delayToPs = 0;
        len = (UInt16)(4 + sizeof(ps.tlv.ps));
    }
    MwCmdReply resp;
    UInt16 size = 0, result = 0;
    if (!hwSendCommand(HOSTCMD_PS_MODE_ENH, 1, len, &ps, 1000,
                       resp, &size, &result) || result != 0) {
        MWLOG("psmode: %s failed (result=0x%04x)", on ? "enable" : "disable",
              result);
        return false;
    }
    fSoftc.psModeApplied = on ? 1u : 0u;
    if (on) {
        fSoftc.psModeEnables++;
        MWLOG("psmode: enabled (STA_PS)");
    } else {
        fSoftc.psModeDisables++;
        MWLOG("psmode: disabled");
    }
    return true;
}

/*
 * CHAN_REGION_CFG get (Windows fn-chanregion; fw.h:2329 + sta_cmdresp.c:1126).
 *
 * Request body is the 2-byte action only. The reply is {u16 action} followed by
 * TLVs; the one that matters is 0x1ed (PROPRIETARY_TLV_BASE_ID + 237, channel
 * attribute config). This iteration only records and logs the list: rebuilding
 * ic_channels from the regdomain TLV is a separate change (mwifiex needs
 * mwifiex_create_custom_regdomain for that), and guessing at the payload would
 * be worse than the static table we already have.
 */
void
Marvell8897::mwReQueryChanRegion()
{
    MwChanRegionCmd cmd;
    cmd.action = 0x0000;                /* HostCmd_ACT_GEN_GET */

    MwCmdReply resp;
    UInt16 size = 0, result = 0;
    if (!hwSendCommand(HOSTCMD_CHAN_REGION_CFG, 1, sizeof(cmd), &cmd, 500,
                       resp, &size, &result)) {
        MWLOG("chanregion: get got no response");
        return;
    }
    if (result || resp.data() == NULL || size < 2) {
        MWLOG("chanregion: reply too short (%u)", size);
        return;
    }

    const UInt16 action = *(const UInt16 *)resp.data();
    UInt32 off = 2, n = 0, first = 0;
    while (off + 4 <= size && n < 16) {
        const UInt16 type = *(const UInt16 *)(resp.data() + off);
        const UInt16 len  = *(const UInt16 *)(resp.data() + off + 2);
        if ((UInt32)off + 4 + len > size)
            break;
        if (n == 0)
            first = type;
        MWLOG("chanregion: tlv=0x%04x len=%u", type, len);
        off += 4 + len;
        n++;
    }
    fSoftc.chanRegionTlvs = n;
    fSoftc.chanRegionFirstTlv = first;
    MWLOG("chanregion: action=0x%04x result=0x%04x tlvs=%u first=0x%04x",
          action, result, n, first);
}

bool
Marvell8897::mwPublishMac()
{
    struct ieee80211com *ic = &fSoftc.ic;
    IOEthernetController *ctl = getController();
    if (!ctl || fSoftc.scanStop || !fSoftc.macValid) return false;
    IEEE80211_ADDR_COPY(ic->ic_myaddr, fSoftc.mac);
    if_setlladdr(&ic->ic_ac.ac_if, fSoftc.mac);
    // IOEthernetController captures getHardwareAddress when attaching.
    // Check both OSData properties on initial publication and on reinit.
    if (!ctl->setProperty(kIOMACAddress, fSoftc.mac, ETHER_ADDR_LEN)) return false;
    if (!ic->ic_ac.ac_if.iface && !itlwm_attach_ready(ctl)) return false;
    IOEthernetInterface *iface = ic->ic_ac.ac_if.iface;
    if (!iface || !iface->setProperty(kIOMACAddress, fSoftc.mac, ETHER_ADDR_LEN))
        return false;
    auto matches = [this](IOService *service) {
        OSObject *property = service->copyProperty(kIOMACAddress);
        OSData *data = OSDynamicCast(OSData, property);
        const bool ok = data && data->getLength() == ETHER_ADDR_LEN &&
            !memcmp(data->getBytesNoCopy(), fSoftc.mac, ETHER_ADDR_LEN);
        if (property) property->release();
        return ok;
    };
    fSoftc.registryMacReady = matches(ctl) && matches(iface);
    if (!fSoftc.registryMacReady) return false;
    ifnet_t ifn = iface->getIfnet();
    for (unsigned i = 0; i < MwBootPasses && !ifn && !fSoftc.scanStop; ++i) {
        IOSleep(MwBootInterval);
        fSoftc.bootIfWaitMs += MwBootInterval;
        ifn = iface->getIfnet();
    }
    if (!ifn || fSoftc.scanStop) return false;
    UInt8 current[ETHER_ADDR_LEN] = {};
    errno_t e = ifnet_lladdr_copy_bytes(ifn, current, sizeof(current));
    if (e || !IEEE80211_ADDR_EQ(current, fSoftc.mac))
        e = ifnet_set_lladdr(ifn, fSoftc.mac, ETHER_ADDR_LEN);
    fSoftc.bsdMacReady = !e && !ifnet_lladdr_copy_bytes(ifn, current, sizeof(current)) &&
                         IEEE80211_ADDR_EQ(current, fSoftc.mac);
    return fSoftc.bsdMacReady;
}

/*
 *   DMA -> firmware -> ready -> rings/desc_details -> GET_HW_SPEC.
 * Skipping rings is not an option: P3 and Linux both send DESC_DETAILS first.
 */
bool
Marvell8897::hwRadioBringUp()
{
    mwReReadBootArgs();
    mwPsReset("radio bring-up");
    /*
     * IEEE80211_C_PMGT is advertised only when ps_mode=1. The default stays
     * exactly 830bb4f3's caps (no PMGT), so net80211 cannot turn PS on by
     * itself.
     */
    if (fSoftc.psModeOn)
        fSoftc.ic.ic_caps |= IEEE80211_C_PMGT;
    else
        fSoftc.ic.ic_caps &= ~IEEE80211_C_PMGT;
    /* Cleared until the *whole* sequence (including FUNC_INIT/MAC/RECONF)
     * succeeds; the service loop treats radioUp as "the chip is usable". */
    fSoftc.radioUp = false;

    if (!fSoftc.hwEnabled) {
        /* First device I/O of the whole driver: BAR2 map + enables, done here so
         * attach() stays I/O-free (see the comment there). */
        if (!fSoftc.dev || !hwBringUp(fSoftc.dev)) {
            MWLOG("radio: BAR2 not available, cannot start firmware");
            return false;
        }
    }

    if (!fSoftc.cmdLock || !mwQuiesceCommands()) return false;

    /* Boot-only rail experiment: runs on the boot ROM, before any firmware
     * download, and only when the tune file says rail_test=1. */
    if (fSoftc.railTest && !fSoftc.railTestDone) {
        fSoftc.railTestDone = 1;
        MWLOG("rail: boot test armed (rail_test=1)");
        (void)mwGpioRailTest();
    }
    if (fSoftc.d3coldTest && !fSoftc.d3coldDone) {
        fSoftc.d3coldDone = 1;
        MWLOG("d3cold: boot test armed (d3cold=1)");
        (void)mwAcpiD3coldTest();
    }

    if (fSoftc.fwDma == NULL)
        fSoftc.fwDma  = hwAllocDma(MW8897_DMA_BUF);
    if (fSoftc.cmdDma == NULL)
        fSoftc.cmdDma = hwAllocDma(MW8897_DMA_BUF);
    if (fSoftc.rspDma == NULL)
        fSoftc.rspDma = hwAllocDma(MW8897_UPLD_SIZE);
    if (!fSoftc.fwDma || !fSoftc.cmdDma || !fSoftc.rspDma) {
        MWLOG("radio: DMA allocation failed");
        return false;
    }
    /*
     * Map the command/response/firmware buffers before anything uses them: the
     * firmware download itself is a DMA (SCRATCH_0 + the block address), so a
     * physical address there is exactly what produced the VT-d faults.
     */
    /* Stage 1: fw/cmd/rsp stay physical (see hwSetupRings). */

    mwStaSession(NULL);
    if (!hwDownloadFirmware())  return false;
    if (!hwWaitFirmwareReady()) return false;
    mwResumeCommands(true);
    if (!hwSetupRings())        return false;

    MwCmdReply resp;
    UInt16 size = 0, result = 0;
    if (!hwSendCommand(HOSTCMD_GET_HW_SPEC, 0, sizeof(MwHwSpec), NULL, 500,
                       resp, &size, &result)) {
        MWLOG("radio: GET_HW_SPEC got no response");
        return false;
    }
    if (result || resp.data() == NULL || size < sizeof(MwHwSpec)) {
        MWLOG("radio: GET_HW_SPEC response too short (%u)", size);
        return false;
    }
    const MwHwSpec *s = (const MwHwSpec *)resp.data();
    if ((s->permanent_addr[0] & 1) || IEEE80211_ADDR_EQ(etheranyaddr, s->permanent_addr))
        return false;
    const UInt32 fw = s->fw_release_number;
    snprintf(fSoftc.firmwareVersion, sizeof(fSoftc.firmwareVersion), "%u.%u.%u.p%u",
             (fw >> 16) & 255, (fw >> 8) & 255, fw & 255, fw >> 24);
    fSoftc.regionCode = s->region_code;
    fSoftc.antennas = s->number_of_antenna & 15;
    memcpy(fSoftc.mac, s->permanent_addr, 6);
    fSoftc.macValid = true;
    fSoftc.sta.hwHtCap = s->dot_11n_dev_cap;
    fSoftc.sta.fwApi = (UInt8)(s->fw_release_number >> 16);
    MWLOG("radio: hw_spec if_ver=0x%04x ver=0x%04x fw=0x%08x ant=%u cap=0x%08x",
          s->hw_if_version, s->version, s->fw_release_number,
          s->number_of_antenna, s->fw_cap_info);
    /*
     * What the firmware says it can do. `fw_cap_info` alone cannot answer "is
     * this a 2x2 40 MHz part, or did it come up 1SS/20 MHz", and that decides
     * the ceiling regardless of what the host asks for.
     */
    MWLOG("radio: hw_spec 11n_dev_cap=0x%08x mcs_support=0x%02x "
          "11ac_dev_cap=0x%08x 11ac_mcs=0x%08x mp_end_port=%u mgmt_bufs=%u",
          s->dot_11n_dev_cap, s->dev_mcs_support,
          s->dot_11ac_dev_cap, s->dot_11ac_mcs_support,
          s->mp_end_port, s->mgmt_buf_count);
    MWLOG("radio: MAC %02x:%02x:%02x:%02x:%02x:%02x",
          fSoftc.mac[0], fSoftc.mac[1], fSoftc.mac[2],
          fSoftc.mac[3], fSoftc.mac[4], fSoftc.mac[5]);

    /*
     * 802.11ac (VHT) capability.
     *
     * The HAL never told net80211 that this chip does VHT, so the interface was
     * reported as Wi-Fi 4 and the association request carried the AP's own VHT
     * Capabilities IE (echoed from the scan descriptor) instead of ours. iwm
     * does the opposite - it sets IEEE80211_F_VHTON plus its own caps - and that
     * is what makes the UI say "Wi-Fi 5" and the rate menu offer 80 MHz.
     *
     * Conservative on purpose: 80 MHz, 2 spatial streams, short GI at 80 MHz,
     * RX LDPC, TX STBC, 11454-byte MPDU. Anything the AP does not support is
     * negotiated down by it.
     */
    {
        struct ieee80211com *ic = &fSoftc.ic;
        /*
         * OFF by default since 2026-11-02 (owner: target 802.11n, the AC half
         * is not implemented). Advertising VHT here only produced an 80 MHz
         * association the firmware never reached, while the plain 11n 40 MHz
         * path is what is being tuned. mw8897.vht=1 restores the block below.
         */
        if (!fSoftc.vhtOn) {
            MWLOG("radio: VHT advertising off (mw8897.vht=1 enables it); "
                  "association stays 802.11n");
        } else {
            ic->ic_flags |= IEEE80211_F_VHTON;
            /*
             * The capability word comes from the firmware, not from a constant.
             *
             * mwifiex copies GET_HW_SPEC's dot_11ac_dev_cap into
             * usr_dot_11ac_dev_cap_a, clearing only the SU/MU beamformer, MU
             * beamformee and sounding-dimension bits
             * (cmdevt.c:1540-1558, fw.h:326-330). Same here: it is the chip
             * that knows which MCS/width/LDPC combinations it can do, and the
             * hand-written constant this block used before (11454|RXLDPC|SGI80|
             * TXSTBC) is a subset of it - measured 0x33c179b0, which also
             * carries the 80 MHz and 256-QAM related bits the constant lacked.
             *
             * MCS map: low 16 bits are RX, high 16 bits are TX
             * (GET_DEVRXMCSMAP / GET_DEVTXMCSMAP, fw.h:320-321). Measured
             * 0xfffafffa = MCS 0-9 on 2 streams, everything above 2SS unused.
             */
            const UInt32 bfReset =
                (UInt32)(IEEE80211_VHTCAP_SU_BEAMFORMER_CAPABLE |
                         IEEE80211_VHTCAP_MU_BEAMFORMER_CAPABLE |
                         IEEE80211_VHTCAP_MU_BEAMFORMEE_CAPABLE |
                         IEEE80211_VHTCAP_SOUNDING_DIMENSIONS_MASK);
            UInt32 caps = s->dot_11ac_dev_cap & ~bfReset;
            if (caps == 0) {
                /* Firmware did not report 11ac: keep the conservative set so a
                 * missing GET_HW_SPEC field cannot disable VHT silently. */
                caps = (UInt32)(IEEE80211_VHTCAP_MAX_MPDU_LENGTH_11454 |
                                IEEE80211_VHTCAP_SUPP_CHAN_WIDTH_NONE |
                                IEEE80211_VHTCAP_RXLDPC |
                                IEEE80211_VHTCAP_SHORT_GI_80 |
                                IEEE80211_VHTCAP_TXSTBC);
                MWLOG("radio: firmware reported no 11ac capability, using the "
                      "built-in conservative set (0x%08x)", caps);
            }
            /* 80 MHz is the widest this chip and this driver support. */
            caps &= ~(UInt32)(IEEE80211_VHTCAP_SUPP_CHAN_WIDTH_MASK);
            caps &= ~3u; // VHT MPDU 3895, fits one 4096-byte DMA buffer
            ic->ic_vhtcaps = caps;
            if (s->dot_11ac_mcs_support != 0) {
                ic->ic_vht_rx_mcs_map = (UInt16)(s->dot_11ac_mcs_support & 0xFFFF);
                ic->ic_vht_tx_mcs_map = (UInt16)(s->dot_11ac_mcs_support >> 16);
            } else {
                ic->ic_vht_rx_mcs_map = 0xfffa;   /* MCS 0-9 on 2 streams */
                ic->ic_vht_tx_mcs_map = 0xfffa;
            }
            ic->ic_vht_rx_highest = 0;
            ic->ic_vht_tx_highest = 0;
            /*
             * VHT MCS bitmaps for net80211's rate control, the same shape as
             * iwm_setup_vht_rates() (mac80211.cpp:500-512): MCS 0-9 on each of
             * the two streams. The 8897 firmware picks the data-frame rate,
             * but a VHT-enabled build with an empty VHT rate set is internally
             * inconsistent (ieee80211_ra.c:131-160, 680-700 read these).
             */
            memset(ic->ic_vht_sup_mcs, 0, sizeof(ic->ic_vht_sup_mcs));
            ic->ic_vht_sup_mcs[0] = 0x03FF;   /* MCS 0-9 */
            ic->ic_vht_sup_mcs[1] = 0x03FF;   /* MCS 0-9, 2 streams */
            fSoftc.vhtCapsEffective = ic->ic_vhtcaps;
            MWLOG("radio: VHT enabled (caps=0x%08x from fw 0x%08x, rx_mcs=0x%04x, "
                  "tx_mcs=0x%04x)", ic->ic_vhtcaps, s->dot_11ac_dev_cap,
                  ic->ic_vht_rx_mcs_map, ic->ic_vht_tx_mcs_map);
        }
    }

    /*
     * The firmware's own KEY API version.
     *
     * mwifiex picks the v1 or v2 layout for HostCmd 0x005E purely from this:
     * the GET_HW_SPEC reply carries TLV_TYPE_API_REV (0x01c7) entries, and the
     * one with api_id == KEY_API_VER_ID (1) supplies major/minor
     * (cmdevt.c:1545-1600, sta_cmd.c:975-990). Blindly sending v2 on
     * 2026-10-30 killed the data path, so read the answer instead of guessing.
     * Published as mw8897.keyApi for ioreg, because unified log loses boots.
     */
    {
        const UInt32 fixed = sizeof(MwHwSpec);
        UInt32 off = fixed;
        UInt32 guard = 0;
        while (off + 4 <= size && guard++ < 16) {
            const UInt16 t = *(const UInt16 *)(resp.data() + off);
            const UInt16 l = *(const UInt16 *)(resp.data() + off + 2);
            if ((UInt32)off + 4 + l > size)
                break;
            if (t == 0x01C7 && l >= 4) {
                const UInt16 api = *(const UInt16 *)(resp.data() + off + 4);
                const UInt8 maj = resp.data()[off + 6];
                const UInt8 min = resp.data()[off + 7];
                MWLOG("radio: api_rev api_id=%u ver=%u.%u", api, maj, min);
                /*
                 * GET_HW_SPEC carries several api_rev entries; the first one on
                 * this firmware is api_id 4 (channel report, measured 21:43).
                 * Only api_id 1 (KEY_API_VER_ID) governs the key layout.
                 */
                if (api == 2) fSoftc.sta.fwApi = maj;
                if (api == 1) {
                    char val[32];
                    UInt32 n = 0;
                    val[n++] = (char)('0' + (maj / 10));
                    val[n++] = (char)('0' + (maj % 10));
                    val[n++] = '.';
                    val[n++] = (char)('0' + (min % 10));
                    val[n] = '\0';
                    if (fSoftc.dev != NULL)
                        fSoftc.dev->setProperty("mw8897.keyApi", val, (int)n);
                }
            } else {
                MWLOG("radio: hw_spec tlv type=0x%04x len=%u", t, l);
            }
            off += 4 + l;
        }
    }

    /*
     * The three commands P3 sends before any scan (Marvell8897.cpp:1718-1743).
     * Without them the firmware is still in its post-boot state and a scan is
     * not a legal request - which is what produced the boot hang on 2026-10-28
     * 23:57 (the "Profile[0]: mode:7 ..." lines are firmware-side output, absent
     * from both mwifiex and the firmware's plain strings, i.e. an abnormal path).
     */
    if (!hwSendCommand(HOSTCMD_FUNC_INIT, 1, 0, NULL, 500, resp, &size, &result)) {
        MWLOG("radio: FUNC_INIT got no response");
        return false;
    }
    MWLOG("radio: func_init result=0x%04x", result);
    if (result) return false;

    fSoftc.bsdMacReady = fSoftc.registryMacReady = false;
    MwMacAddrCmd macCmd;
    macCmd.action = 1;
    memcpy(macCmd.mac, fSoftc.mac, 6);
    if (!hwSendCommand(HOSTCMD_MAC_ADDRESS, 1, sizeof(macCmd), &macCmd, 500,
                       resp, &size, &result)) {
        MWLOG("radio: MAC_ADDRESS got no response");
        return false;
    }
    if (result || !mwPublishMac()) return false;

    MwTxBufCfg txb;
    txb.action    = 1;
    txb.buff_size = 4096;
    if (!hwSendCommand(HOSTCMD_RECONF_TX_BUFF, 1, sizeof(txb), &txb, 500,
                       resp, &size, &result)) {
        MWLOG("radio: RECONF_TX_BUFF got no response");
        return false;
    }
    const UInt16 txCap = !result && resp.data() && size >= 4 ? mwBaLE16(resp.data() + 2) : 0;
    if (!mwStaInit(txCap)) {
        MWLOG("radio: STA capability negotiation transport failed");
        return false;
    }
    MWLOG("radio: reconf_tx result=0x%04x size=%u", result, (unsigned)txCap);

    /*
     * 11n transmit configuration, HostCmd 0x00CD.
     *
     * This HAL has never sent it - the whole 11n story was carried by the HT
     * information elements in the association request - and mwifiex sends it as
     * the last step of station init, before any association (sta_cmd.c:2522-2527
     * -> mwifiex_cmd_11n_cfg, 11n.c:268-284). Body is
     * {action, ht_tx_cap, ht_tx_info, misc_config} as three/four LE u16
     * (fw.h:1732-1737); MWIFIEX_FW_DEF_HTTXCFG = BIT(1)|BIT(4)|BIT(5)|BIT(6)
     * (fw.h:280-289) = 20/40 MHz + greenfield + short GI at 20 and 40 MHz.
     *
     * Without it the firmware's own HT transmit configuration stays at whatever
     * its default is, which is the prime suspect for a link that carries
     * traffic at 25 Mbit/s on a 2x2 11ac radio while the USB adapter on the same
     * AP does 168 Mbit/s (measured 2026-11-02).
     *
     * Advisory: a refusal must not abort the bring-up. mw8897.ht_cfg=0 skips it.
     */
    if (fSoftc.htCfg) {
        Mw11nCfg ht;
        ht.action      = 1;          /* HostCmd_ACT_GEN_SET (fw.h:456) */
        ht.ht_tx_cap   = 0x0072;     /* MWIFIEX_FW_DEF_HTTXCFG */
        ht.ht_tx_info  = 0;
        ht.misc_config = 0;          /* 11ac only; 0 = no VHT misc config */
        if (!hwSendCommand(HOSTCMD_11N_CFG, 1, sizeof(ht), &ht, 500,
                           resp, &size, &result)) {
            MWLOG("radio: 11N_CFG got no response (HT TX stays at fw default)");
        } else {
            MWLOG("radio: 11n_cfg cap=0x%04x info=0x%04x result=0x%04x",
                  ht.ht_tx_cap, ht.ht_tx_info, result);
        }
    } else {
        MWLOG("radio: 11N_CFG skipped (mw8897.ht_cfg=0)");
    }

    /*
     * Windows-RE batch. Both are advisory: a chip that refuses the power hint
     * or the region query must still reach the scan, so neither aborts here.
     */
    if (fSoftc.rePsMode && !mwReDisablePs())
        MWLOG("radio: PS_MODE_ENH not accepted; continuing with firmware default");
    if (fSoftc.reChanRegion)
        mwReQueryChanRegion();

    /* Only now is the chip fully initialised (fw + rings + HW spec + init
     * commands). Setting this earlier left radioUp=1 when FUNC_INIT or
     * MAC_ADDRESS failed, which let the service loop touch a half-dead chip. */
    fSoftc.radioUp = true;
    return true;
}

/*
 * MAC_CONTROL. Port of P3 enableDataPath (Marvell8897.cpp:2094-2113): publish
 * the RX read pointer together with the TX write pointer, then tell the
 * firmware to enable RX+TX with Ethernet II framing.
 */
/*
 * MAC_CONTROL. Port of P3 enableDataPath (Marvell8897.cpp:2094-2113): publish
 * the RX read pointer together with the TX write pointer, then tell the
 * firmware to enable RX+TX with Ethernet II framing.
 */
bool
Marvell8897::hwEnableDataPath()
{
    /* Same shadow form as hwPublishPtrs(): never take the TX half from the
     * register (see the note there). */
    hwWrite(MW8897_TX_RX_PTR, fSoftc.txWr | (fSoftc.rxRd & 0x7FF));
    IOSleep(2);

    UInt32 action = 0x1 | 0x2 | 0x10 | 0x80;   /* RX|TX|ETHERII|PROMISCUOUS */
    MwCmdReply resp;
    UInt16 size = 0, result = 0;
    if (!hwSendCommand(HOSTCMD_MAC_CONTROL, 1, sizeof(action), &action, 1000,
                       resp, &size, &result)) {
        MWLOG("radio: MAC_CONTROL got no response");
        return false;
    }
    MWLOG("radio: mac_ctrl action=0x%x result=0x%04x", action, result);
    return result == 0;
}

/* ------------------------------------------------------------------ */
/* MarvellHalService                                                     */
/* ------------------------------------------------------------------ */

bool
Marvell8897::attach(IOPCIDevice *device)
{
    struct ieee80211com *ic;
    struct _ifnet *ifp;

    if (!device || !mw8897_match(device)) {
        MWLOG("attach: not an 88W8897 (vendor 0x%04x device 0x%04x)",
              device ? device->configRead16(kIOPCIConfigVendorID) : 0,
              device ? device->configRead16(kIOPCIConfigDeviceID) : 0);
        return false;
    }

    /*
     * Idempotence guard. bzero() below would wipe a live ieee80211com and the
     * second if_attach()/ieee80211_ifattach() would re-register nodes on top of
     * the existing ones - a use-after-free/panic, not a clean failure. A second
     * attach() therefore returns the previous result.
     */
    if (fSoftc.attached) {
        MWLOG("attach: already attached, ignoring duplicate call");
        return true;
    }

    bzero(&fSoftc, sizeof(fSoftc));
    fSoftc.dev = device;
    device->setProperty("AirportMarvell-Commit", GIT_COMMIT);
    device->setProperty("AirportMarvell-Build", AIRPORTMARVELL_BUILD);

    /*
     * NO hardware access happens in attach() any more.
     *
     * BAR2 mapping, memory/bus-master enable and even the four scratch-register
     * reads are all done by the radio thread (hwRadioBringUp -> hwBringUp).
     * Rationale, measured twice: both boot hangs (23:43 and 23:57) were a
     * synchronous register access on the kext-loading thread against a chip that
     * had stopped answering. Keeping the boot path free of device I/O means the
     * worst case is a stuck thread and an interface without a radio - never a
     * machine that will not start.
     */
    ic  = &fSoftc.ic;
    ifp = &ic->ic_ac.ac_if;

    // No provisional station address. The background worker registers the
    // interface only when both GET_HW_SPEC and MAC_ADDRESS have succeeded.
    ic->ic_phytype  = IEEE80211_T_OFDM;
    ic->ic_opmode   = IEEE80211_M_STA;
    ic->ic_state    = IEEE80211_S_INIT;
    ic->ic_caps     = IEEE80211_C_WEP |
                      IEEE80211_C_RSN |
                      IEEE80211_C_SCANALL |
                      IEEE80211_C_SCANALLBAND |
                      IEEE80211_C_SHSLOT |
                      IEEE80211_C_SHPREAMBLE;

    ic->ic_sup_rates[IEEE80211_MODE_11B] = ieee80211_std_rateset_11b;
    ic->ic_sup_rates[IEEE80211_MODE_11G] = ieee80211_std_rateset_11g;
    ic->ic_sup_rates[IEEE80211_MODE_11A] = ieee80211_std_rateset_11a;

    /*
     * Channels must exist before ieee80211_ifattach()/media_init(): see the
     * note on mwChanInit() in the header. Without this the driver still works
     * as an interface but throws away every beacon it receives.
     */
    mwChanInit();

    /*
     * 11n capabilities, and this is the piece that was missing from day one.
     *
     * The driver never filled ic_htcaps, so ieee80211_node.c:2386
     *     ni->ni_htcaps &= le16toh(ni->ni_ic->ic_htcaps | ...)
     * masked every node's HT capability to zero: no HT rates in ni_htrates,
     * no 40 MHz in the node's channel width (ieee80211_proto.c:585-588), no
     * QoS data frames from ieee80211_encap(), and the link reported itself as
     * 802.11a. The values match the HT Capabilities element mwAssociate()
     * builds (2x2, 20/40, SM power save disabled, short GI both widths, LDPC,
     * TX STBC, 3839-byte A-MSDU).
     */
    ic->ic_htcaps = (u_int16_t)(IEEE80211_HTCAP_LDPC |
                                IEEE80211_HTCAP_CBW20_40 |
                                (IEEE80211_HTCAP_SMPS_DIS <<
                                 IEEE80211_HTCAP_SMPS_SHIFT) |
                                IEEE80211_HTCAP_SGI20 |
                                IEEE80211_HTCAP_SGI40 |
                                IEEE80211_HTCAP_TXSTBC |
                                (1u << IEEE80211_HTCAP_RXSTBC_SHIFT));
    /*
     * Rate/MCS tables net80211 derives from ic_sup_mcs were never filled, and
     * VHT's setup_vhtcaps() zeroes RXSTBC unless ic_htcaps carries an RXSTBC
     * field (ieee80211_node.c:2578-2595). iwm sets these in
     * iwm_setup_ht_rates() (mac80211.cpp:289-310); the 8897 fw reports
     * RXSTBC1 in dot_11n_dev_cap, so advertise it here as well.
     *
     * ic_ampdu_params is upstream's value: 64 KB max A-MPDU, 4 us minimum
     * MPDU spacing (mac80211.cpp:4908).
     */
    ic->ic_tx_mcs_set = IEEE80211_TX_MCS_SET_DEFINED;
    memset(ic->ic_sup_mcs, 0, sizeof(ic->ic_sup_mcs));
    ic->ic_sup_mcs[0] = 0xff;            /* MCS 0-7  */
    ic->ic_sup_mcs[1] = 0xff;            /* MCS 8-15 */
    ic->ic_ampdu_params = (UInt8)(IEEE80211_AMPDU_PARAM_SS_4 | 0x3);
    ic->ic_flags |= IEEE80211_F_HTON;
    MWLOG("attach: HT enabled (htcaps=0x%04x, mcs=0x%02x%02x ampdu=0x%02x, "
          "20/40 + SGI20/40 + 2SS)", (unsigned)ic->ic_htcaps,
          ic->ic_sup_mcs[1], ic->ic_sup_mcs[0], ic->ic_ampdu_params);

    ic->ic_ibss_chan = &ic->ic_channels[0];
    ic->ic_max_rssi  = 100;      /* dBm scale is fixed up once RSSI exists */

    snprintf(ifp->if_xname, IFNAMSIZ, "%s", MW8897_NAME);
    ifp->if_softc   = &fSoftc;
    ifp->if_flags   = IFF_BROADCAST | IFF_SIMPLEX | IFF_MULTICAST;
    ifp->if_ioctl   = mw8897_ioctl;
    ifp->if_start   = mw8897_start;
    ifp->if_watchdog = mw8897_watchdog;

    /*
     * Order matters and is the same as iwn: if_attach() first, then
     * ieee80211_ifattach(ifp, controller) which stores the controller in
     * ifp->controller and initialises crypto/nodes/proto, then
     * ieee80211_media_init().
     */
    if_attach(ifp);
    ieee80211_ifattach(ifp, getController());
    ieee80211_media_init(ifp);

    /*
     * Readiness gate is set only now, and only after all three calls returned.
     *
     * The ifm_cur check is a diagnostic, not a fix: ieee80211_begin_scan()
     * dereferences ic->ic_media.ifm_cur->ifm_media unconditionally
     * (ieee80211_node.c:884), and ieee80211_media_init() is what installs it.
     * iwn calls exactly the same pair, so a NULL here would mean the media
     * setup itself failed and the interface must not be brought up.
     */
    fSoftc.attached = true;
    if (ic->ic_media.ifm_cur == NULL) {
        MWLOG("attach: WARNING ic_media.ifm_cur is NULL -> scans would fault");
    }

    /*
     * Direct check that the channel table produced a usable active set: this is
     * the exact bitmap ieee80211_recv_probe_resp() tests every beacon against.
     */
    {
        UInt32 avail = 0, active = 0;
        for (int i = 1; i <= IEEE80211_CHAN_MAX; i++) {
            if (ic->ic_channels[i].ic_flags)
                avail++;
            if (isset(ic->ic_chan_active, i))
                active++;
        }
        MWLOG("attach: channels avail=%u active=%u curmode=%d (ch1 active=%d ch44=%d)",
              avail, active, (int)ic->ic_curmode,
              isset(ic->ic_chan_active, 1) ? 1 : 0,
              isset(ic->ic_chan_active, 44) ? 1 : 0);
    }

    MWLOG("attach: net80211 attached (ic=%p ifp=%p mac=%02x:%02x:%02x:%02x:%02x:%02x ifm_cur=%p)",
          ic, ifp, ic->ic_myaddr[0], ic->ic_myaddr[1], ic->ic_myaddr[2],
          ic->ic_myaddr[3], ic->ic_myaddr[4], ic->ic_myaddr[5],
          (void *)ic->ic_media.ifm_cur);

    /*
     * Last statement of attach(): hand the radio to its own thread. attach()
     * therefore returns within milliseconds no matter what the chip does next,
     * which is the property both boot hangs were missing.
     */
    sMwInstance = this;
    fSoftc.savedNewState = ic->ic_newstate;
    ic->ic_newstate = &Marvell8897::mwNewState;
    MWLOG("attach: ic_newstate hooked (scan is answered by the firmware now)");
    mwAttachInterrupt(device);
    return true;
}

void
Marvell8897::detach(IOPCIDevice *device)
{
    (void)device;
    fSoftc.scanStop = true;
    if (fSoftc.scanThread) {
        // Stop the publication worker before detaching its interface.
        for (unsigned waited = 0; waited < 2000 &&
             !__atomic_load_n(&fSoftc.scanExited, __ATOMIC_ACQUIRE); waited += 10)
            IOSleep(10);
        if (!fSoftc.scanExited) {
            MWLOG("detach: retaining HAL while the radio worker exits");
            return;
        }
        thread_deallocate(fSoftc.scanThread);
        fSoftc.scanThread = NULL;
    }

    /*
     * Guard first: ieee80211_ifdetach() tears down nodes/crypto/proto and must
     * never run on a struct that was never attached (it would free zeroed or
     * stale pointers). It also must not run twice.
     */
    if (!fSoftc.attached && fSoftc.bar2Map == NULL) {
        MWLOG("detach: nothing to do (never attached)");
        return;
    }
    /*
     * C3b: stop delivering frames BEFORE net80211 goes away. The service thread
     * calls ieee80211_input()/if_input(), which dereference the com and the
     * ifnet that ieee80211_ifdetach() is about to tear down.
     */
    const bool svcExited = hwStopServiceThread();
    if (!svcExited) return;
    mwStaSession(NULL);
    mwDetachInterrupt();
    /*
     * Tell the AP we are leaving before the chip goes quiet.
     *
     * Measured 2026-10-30: reboots left the phone's SoftAP holding the previous
     * association for our MAC because nothing ever sent a deauth, and the next
     * boot then associated (status 0) while the AP answered nothing - no DHCP
     * OFFER, no ARP reply for its own gateway - which is what a stale STA entry
     * with old keys looks like from our side. The service thread has stopped,
     * so this owns the chip; one bounded command on the way down costs ~1 s and
     * is skipped when the firmware never reported an association.
     */
    if (svcExited && fSoftc.radioUp && fSoftc.assocAid != 0) {
        MwDeauthCmd da;
        memset(&da, 0, sizeof(da));
        struct ieee80211com *dic = &fSoftc.ic;
        if (dic->ic_bss != NULL)
            memcpy(da.mac_addr, dic->ic_bss->ni_bssid, 6);
        da.reason_code = 3;         /* IEEE80211_REASON_AUTH_LEAVE */
        MwCmdReply dresp;
        UInt16 dsize = 0, dres = 0;
        const bool dok = hwSendCommand(HOSTCMD_802_11_DEAUTHENTICATE, 1,
                                       (UInt16)sizeof(da), &da, 1000,
                                       dresp, &dsize, &dres);
        MWLOG("detach: deauth -> %s (result=0x%04x aid=0x%04x)",
              dok ? "ok" : "timeout", dres, fSoftc.assocAid);
    }
    if (!mwQuiesceCommands()) {
        MWLOG("detach: HostCmd still active, retaining DMA and BAR");
        return;
    }
    if (fSoftc.attached) {
        ieee80211_ifdetach(&fSoftc.ic.ic_ac.ac_if);
        fSoftc.attached = false;
        fSoftc.enabled = false;
    }
    /*
     * Reverse order of hwBringUp(): drop bus mastering and memory decoding
     * before unmapping, so no descriptor can be fetched from an address space
     * we are about to release (P3 does the same at Marvell8897.cpp:4004-4017).
     */
    if (fSoftc.hwEnabled && fSoftc.dev != NULL) {
        fSoftc.dev->setBusMasterEnable(false);
        fSoftc.dev->setMemoryEnable(false);
        fSoftc.hwEnabled = false;
    }
    hwUnmapAllDma();
    if (fSoftc.bar2Map) {
        fSoftc.bar2Map->release();
        fSoftc.bar2Map = NULL;
        fSoftc.regs = NULL;
        fSoftc.regLen = 0;
    }
    /*
     * DMA buffers are released last: the firmware has already been quiesced by
     * dropping bus mastering above, so no descriptor can be fetched while these
     * pages go away. Every pointer is NULLed so a second detach() cannot
     * double-release.
     */
    {
        mwRxReorReset();
        if (fSoftc.rxStage) {
            IOFree(fSoftc.rxStage, MwRxSlots * MW8897_RX_BUF_SIZE);
            fSoftc.rxStage = NULL;
        }
        if (fSoftc.txWork) {
            bzero(fSoftc.txWork, sizeof(MwTxBatch));
            IOFree(fSoftc.txWork, sizeof(MwTxBatch));
            fSoftc.txWork = NULL;
        }
        IOBufferMemoryDescriptor **slots[] = {
            &fSoftc.fwDma, &fSoftc.cmdDma, &fSoftc.rspDma,
            &fSoftc.txRing, &fSoftc.rxRing, &fSoftc.evtRing,
            &fSoftc.evtBufs, &fSoftc.rxBufs, &fSoftc.txBufs,
            &fSoftc.sleepCookie
        };
        for (unsigned i = 0; i < sizeof(slots) / sizeof(slots[0]); i++) {
            if (*slots[i]) {
                (*slots[i])->release();
                *slots[i] = NULL;
            }
        }
    }
    fSoftc.radioUp = false;
    fSoftc.macValid = false;
    fSoftc.savedNewState = NULL;
    if (sMwInstance == this)
        sMwInstance = NULL;
    fSoftc.dev = NULL;
    /* C3b: the service thread is gone by now, so nobody can take this lock. */
    if (fSoftc.chPtrLock) {
        IOLockFree(fSoftc.chPtrLock);
        fSoftc.chPtrLock = NULL;
    }
    if (fSoftc.rxSleepLock) {
        IOLockFree(fSoftc.rxSleepLock);
        fSoftc.rxSleepLock = NULL;
    }
    MWLOG("detach: done");
}

IOReturn
Marvell8897::enable(IONetworkInterface *netif)
{
    struct _ifnet *ifp = &fSoftc.ic.ic_ac.ac_if;

    /* An enable() before attach() would put IFF_UP on an unbuilt ifnet. */
    if (!fSoftc.attached) {
        MWLOG("enable: refused, net80211 not attached yet");
        return kIOReturnNotReady;
    }
    if (ifp->if_flags & IFF_UP) {
        MWLOG("enable: already up");
        return kIOReturnSuccess;
    }
    ifp->if_flags |= IFF_UP;
    fSoftc.enabled = true;
    fSoftc.ifEnables++;
    mwPublishStatus();
    /*
     * If the radio never came up (or a restart left it down), start it now.
     *
     * enable() is what macOS calls when the interface is brought back - after a
     * power-state transition, and this machine also runs this driver on battery
     * where the PCIe function can lose its firmware state. Until now enable()
     * only set IFF_UP and trusted the boot-time radio thread, so an interface
     * whose radio had died stayed "up" but could not scan or associate, which
     * looks exactly like "on battery it cannot connect to any AP".
     *
     * scanThread != NULL means the boot bring-up is still running (radioUp only
     * becomes true when it finishes), so that case must not start a second one.
     */
    if (!fSoftc.radioUp && !fSoftc.radioDegraded && fSoftc.scanThread == NULL) {
        if (hwStartScanThread()) {
            fSoftc.ifRadioRestarts++;
            MWLOG("enable: radio was not up and no thread was running, "
                  "radio thread started again");
        } else {
            MWLOG("enable: radio was not up and the radio thread would not start");
        }
    } else if (fSoftc.radioUp && fSoftc.rePsMode) {
        /* The firmware re-arms its own power save across a power transition;
         * re-assert DIS_AUTO_PS so the link does not come back dozing. */
        if (mwReDisablePs())
            mwTrace("ps-off on enable");
    }
    MWLOG("enable: IFF_UP set (netif=%p), radioUp=%d", netif,
          fSoftc.radioUp ? 1 : 0);
    return kIOReturnSuccess;
}

IOReturn
Marvell8897::disable(IONetworkInterface *netif)
{
    struct _ifnet *ifp = &fSoftc.ic.ic_ac.ac_if;

    if (!fSoftc.attached) {
        MWLOG("disable: refused, net80211 not attached yet");
        return kIOReturnNotReady;
    }
    ifp->if_flags &= ~IFF_UP;
    fSoftc.enabled = false;
    fSoftc.ifDisables++;
    mwPublishStatus();
    MWLOG("disable: IFF_UP cleared (netif=%p)", netif);
    return kIOReturnSuccess;
}

void
Marvell8897::free()
{
    MWLOG("free");
    if (fSoftc.cmdLock) {
        IOLockFree(fSoftc.cmdLock);
        fSoftc.cmdLock = NULL;
    }
    MarvellHalService::free();
}

/* ------------------------------------------------------------------ */
/* ItlDriverController                                               */
/* ------------------------------------------------------------------ */

void
Marvell8897::clearScanningFlags()
{
    /* No scan state yet; net80211 owns ic_scan_* in stage B. */
}

IOReturn
Marvell8897::setMulticastList(IOEthernetAddress *addr, int count)
{
    (void)addr;
    (void)count;
    return kIOReturnSuccess;
}

/*
 * WPA2-PSK supplicant.
 *
 * Kept in the same translation unit on purpose: the Xcode target only lists
 * Marvell8897.cpp/FwImage.cpp, and these are the same crypto/handshake sources
 * P3 already proved on this hardware (kext/Marvell8897/Wpa*.cpp). Including
 * them here keeps the build file unchanged; they define only free functions
 * with C linkage.
 *
 * Association security and the Apple 802.1X bridge live in WpaNative.cpp.
 */
#include "wpa/WpaCrypto.cpp"
#include "wpa/WpaHandshake.cpp"
#include "wpa/WpaSupp.cpp"
#include "wpa/WpaNative.cpp"
