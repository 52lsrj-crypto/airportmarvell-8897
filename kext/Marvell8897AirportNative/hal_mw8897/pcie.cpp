// SPDX-License-Identifier: GPL-2.0-only
// Linux mwifiex (pcie.c): Copyright 2011-2020 NXP
// macOS port and integration copyright (c) 2026 Xiufeng-dev

#include "Internal.hpp"

UInt32
Marvell8897::hwRead(UInt32 offset)
{

    if (fSoftc.radioDegraded)
        return 0xffffffffu;
    if (fSoftc.regs == NULL || offset + 4 > (UInt32)fSoftc.regLen)
        return 0xffffffffu;
    return fSoftc.regs[offset / 4];
}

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

    (void)fSoftc.regs[offset / 4];
    __sync_synchronize();
}

bool
Marvell8897::hwBringUp(IOPCIDevice *device)
{
    /* A failed (re-)map must not leave the stale "enabled" flag behind. */
    fSoftc.hwEnabled = false;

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

IOBufferMemoryDescriptor *
Marvell8897::hwAllocDma(UInt32 size)
{

    return IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
        kernel_task,
        kIOMemoryPhysicallyContiguous | kIODirectionOutIn | kIOMemoryUnshared,
        size, 0xFFFFFFFFULL);
}

// 8897 on this Surface uses the physically contiguous pool. Mapping these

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
