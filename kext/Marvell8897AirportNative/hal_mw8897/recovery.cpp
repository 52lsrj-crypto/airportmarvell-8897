// SPDX-License-Identifier: GPL-2.0-only
// macOS recovery and restart handling copyright (c) 2026 Xiufeng-dev

#include "Internal.hpp"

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

enum { MW_FW_BOOTROM = 0, MW_FW_ALIVE = 1, MW_FW_ABSENT = 2 };

const char *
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

IOReturn
Marvell8897::mwPcieHardReset()
{
    if (fSoftc.dev == NULL || fSoftc.regs == NULL)
        return kIOReturnNotReady;

    const UInt32 scr3Before = hwRead(MW8897_SCRATCH_3);
    MWLOG("reset: CPU_INTR_RESET start (scr3 before=0x%08x)", scr3Before);

    hwWrite(MW8897_HOST_INT_MASK, 0);
    hwWrite(MW8897_CPU_INT_EVENT, 0);
    fSoftc.dev->setBusMasterEnable(false);
    fSoftc.dev->setMemoryEnable(false);
    IOSleep(20);

    hwWrite(MW8897_CPU_INT_EVENT, MW8897_CPU_INTR_RESET_PULSE);
    IOSleep(10);
    hwWrite(MW8897_CPU_INT_EVENT, 0);
    IOSleep(200);

    fSoftc.dev->setMemoryEnable(true);
    fSoftc.dev->setBusMasterEnable(true);
    IOSleep(20);
    hwWrite(MW8897_HOST_INT_MASK, MW8897_HOST_INTR_MASK);

    const UInt32 probe = hwRead(MW8897_SCRATCH_3);
    if (probe == 0xFFFFFFFFu) {
        MWLOG("reset: CPU_INTR_RESET failed (scr3=0x%08x, BAR dead)", probe);
        return kIOReturnNoDevice;
    }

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

/* Consecutive wakeup failures that mean the firmware is not coming back. */

const char *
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

const char *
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
