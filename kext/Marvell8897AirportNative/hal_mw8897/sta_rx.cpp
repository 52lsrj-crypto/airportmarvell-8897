// SPDX-License-Identifier: GPL-2.0-only
// Linux mwifiex (pcie.c, sta_rx.c): Copyright 2011-2020 NXP
// macOS port and integration copyright (c) 2026 Xiufeng-dev

#include "Internal.hpp"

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

    return hwPublishPtrs();
}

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

    UInt32 mlen = (!eapol && len < 60) ? 60 : len;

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

void
Marvell8897::mwRxEscalate()
{
    fSoftc.rxStallStreak = 0;
    fSoftc.rxStallTicks = 0;
    fSoftc.rxTxAtStall = fSoftc.txSent;

    if (!fSoftc.rxAuto) {
        fSoftc.rxHeld++;
        return;
    }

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
