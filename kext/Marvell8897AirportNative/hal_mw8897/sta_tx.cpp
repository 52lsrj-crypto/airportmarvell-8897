// SPDX-License-Identifier: GPL-2.0-only
// Linux mwifiex (pcie.c, sta_tx.c, 11n_aggr.c): Copyright 2011-2020 NXP
// macOS port and integration copyright (c) 2026 Xiufeng-dev

#include "Internal.hpp"

/* C3a: TX                                                            */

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
            return false;
        }
    } else {
        if (!frames || frames > MW8897_TX_BURST || fSoftc.txBudget < frames) {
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
    /*
     * Use the current net80211 address, not the burned-in one from GET_HW_SPEC:
     * airportd installs a private MAC (if_setlladdr -> ic_myaddr) and the AP
     * associates that address. Rewriting the source back to the hardware MAC
     * made every data frame come from a station the AP does not know, so DHCP
     * DISCOVERs went out and no OFFER ever came back.
     */
    IEEE80211_ADDR_COPY(p.eth + 6, fSoftc.ic.ic_myaddr);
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
