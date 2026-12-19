// Linux mwifiex (fw.h, main.h, wmm.c): Copyright 2011-2020 NXP
// macOS port and integration copyright (c) 2026 Xiufeng-dev
#pragma once
// Marvell 88W8897 infrastructure STA, adapted from Linux mwifiex
// 14f0bcf3021b. Units and ownership follow fw.h, main.h and wmm.c.
// No mbufs, sleeps, register accesses or implicit constructors here.
enum {
    MwTxHigh = 400, MwTxLow = 380, // main.h MAX_TX_PENDING, LOW_TX_PENDING
    MwTxNone = 4 * MwTxHigh, // one independent credit limit per AC
    MwTxMinBuffer = 2048, MwDefaultStreams = 2, // wmm.c:420, decl.h
    MwRateGet = 0x00d6, MwPowerGet = 0x001e, MwAmsduControl = 0x00df,
    MwGetWmm = 0x0071, MwRateScope = 0x0153, MwRateDrop = 0x0152,
    MwQueueStatus = 0x0110, MwPauseTlv = 0x0194,
    MwWmmChanged = 0x017, MwAmsduChanged = 0x042, MwTxPause = 0x055,
    MwPortRelease = 0x02b, MwChanSwitch = 0x050,
    MwScheduledMinMs = 15000, // cfg80211.c sched_scan_start
    MwWmmStatusBytes = 4 * (4 + 6) + 28, // fw.h host_cmd_ds_wmm_get_status
    MwTxAggregateBytes = 3839,
    MwRxPdBytes = 19, // fw.h packed struct rxpd
    MwScanMax = 38, MwScanDefault = 4, MwScanSpecific = 14, // scan.c:17-19
    MwScanGapTlv = 0x01c5, MwScanGapMs = 50, // fw.h, main.h
    MwStaScanIdle = 0, MwStaScanLegacy, MwStaScanExt, MwStaScanBg
};

struct MwRxDrops {
    enum Reason { aggregate, dma, descriptor, payload, ethernet, interface, snap, eapol, port, memory, stale, reasons };
    UInt32 total, byReason[reasons];
    void record(Reason why) { ++total; ++byReason[why]; }
};

// A UI request may finish from cache while the independent firmware
// refresh is still pending. Only the holder of this ticket can notify.
struct MwUiScan {
    UInt32 serial, owner, epoch, cached, completed, cancelled;
    UInt64 deadline;
    UInt32 begin(UInt32 session, UInt64 now) {
        const UInt32 id = __atomic_add_fetch(&serial, 1u, __ATOMIC_RELAXED);
        UInt32 empty = 0;
        if (!id || !__atomic_compare_exchange_n(&owner, &empty, id, false,
                                                __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE))
            return 0;
        epoch = session;
        deadline = now + 1500;
        return id;
    }
    UInt32 current() const { return __atomic_load_n(&owner, __ATOMIC_ACQUIRE); }
    bool waiting(UInt32 id, UInt32 session, UInt64 now, bool pending) const {
        return id && current()==id && epoch==session && pending && now<deadline;
    }
    bool finish(UInt32 id, bool cancel, bool cache) {
        if (!id || !__atomic_compare_exchange_n(&owner, &id, 0u, false,
                                                __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE))
            return false;
        if (cancel) ++cancelled;
        else {
            ++completed;
            if (cache) ++cached;
        }
        return true;
    }
};

struct MwWmm {
    UInt16 cost[4];
    UInt8 acm, disabled, required, admitted, status;
};

struct MwTxPacket {
    UInt16 len, next;
    UInt8 tid;
    UInt64 enqueuedUs;
    // Passively recognize empty TCP ACKs, including timestamp options.
    // Never inspect payload, retain addresses or change queue priority.
    // Data on a unicast TCP connection should elicit an ACK. ARP, UDP,
    // multicast, pure ACKs and fragmented or unparsed frames prove nothing.
    bool expectsAck() const {
        if (len < 54 || (eth[0] & 1)) return false;
        const UInt8 *ip = eth + 14;
        unsigned off, size;
        if (eth[12] == 8 && !eth[13] && ip[0] >> 4 == 4 && ip[9] == 6 &&
            !(ip[6] & 0x3f) && !ip[7]) {
            off = (ip[0] & 15u) * 4;
            size = ip[2] * 256u + ip[3];
        } else if (eth[12] == 0x86 && eth[13] == 0xdd && ip[0] >> 4 == 6 && ip[6] == 6) {
            off = 40;
            size = 40 + ip[4] * 256u + ip[5];
        } else return false;
        if (off < 20 || size > len - 14u || size < off + 20) return false;
        const unsigned hdr = (ip[off+12] >> 4) * 4u;
        return hdr >= 20 && size > off + hdr && !(ip[off+13] & 0x07);
    }
    bool pureAck() const {
        if (len < 14 + 20 + 20 || eth[12] != 8 || eth[13]) return false;
        const UInt8 *ip = eth + 14;
        const unsigned hdr = (ip[0] & 15) * 4;
        const unsigned total = ip[2] * 256u + ip[3];
        if (ip[0] >> 4 != 4 || ip[9] != 6 || (ip[6] & 0x3f) || ip[7] ||
            hdr < 20 || total < hdr + 20 || total > len - 14u) return false;
        const UInt8 *tcp = ip + hdr;
        return tcp[13] == 0x10 && (tcp[12] >> 4) >= 5 &&
            total == hdr + (tcp[12] >> 4) * 4u;
    }
    UInt8 eth[1520];
};

// wmm.c:808,1084,1229-1520, 11n_aggr.c:251-290. A single associated
// receiver, one persistent FIFO per TID. Only the output gate mutates it.
// Peek/commit retains every source MSDU across busy and aggregate retries.
struct MwTxBatch {
    MwTxPacket packets[MwTxNone], held;
    UInt8 aggregate[MwTxAggregateBytes];
    UInt16 head[8], tail[8], freeHead, depth, acDepth[4];
    UInt32 mask, epoch;
    UInt8 blocked, heldAc;
    bool heldValid;
    void reset(UInt32 session) {
        epoch = session;
        depth = mask = 0;
        blocked = 0;
        heldValid = false;
        for (unsigned t = 0; t < 8; ++t) head[t] = tail[t] = MwTxNone;
        for (unsigned i = 0; i < 4; ++i) acDepth[i] = 0;
        for (unsigned i = 0; i < MwTxNone; ++i) packets[i].next = i + 1;
        freeHead = 0;
    }
    // main.c:796, txrx.c:272. The macOS ingress is one FIFO. Retain
    // the first blocked packet without dropping or reordering that FIFO.
    bool accepts(UInt8 ac, const UInt32 *flight) {
        const UInt32 n = acDepth[ac] + flight[ac];
        if (n >= MwTxHigh) blocked |= 1u << ac;
        else if (n < MwTxLow) blocked &= ~(1u << ac);
        return !(blocked & (1u << ac));
    }
    bool ready(const UInt32 *flight) {
        return freeHead < MwTxNone && (!heldValid || accepts(heldAc, flight));
    }
    void push(UInt8 tid, UInt8 ac) {
        const UInt16 slot = freeHead;
        MwTxPacket &p = packets[slot];
        freeHead = p.next;
        p.next = MwTxNone;
        if (head[tid] == MwTxNone) head[tid] = slot;
        else packets[tail[tid]].next = slot;
        tail[tid] = slot;
        mask |= 1u << tid;
        ++depth;
        ++acDepth[ac];
    }
    void commit(UInt8 tid, UInt8 ac, UInt32 count) {
        for (UInt32 i = 0; i < count && head[tid] != MwTxNone; ++i) {
            const UInt16 slot = head[tid];
            head[tid] = packets[slot].next;
            packets[slot].next = freeHead;
            freeHead = slot;
            --depth;
            --acDepth[ac];
        }
        if (head[tid] == MwTxNone) {
            tail[tid] = MwTxNone;
            mask &= ~(1u << tid);
        }
    }
};

// One infrastructure peer per STA epoch. Direction slots 0..7 are RX,
// 8..15 TX. Only the service thread issues commands. Event callbacks may
// run inside the command pump, so retire an intent before sending it.
struct MwDataProgress {
    UInt64 txSince, rxSince, first, last;
    UInt32 txRead, reclaimed, rxRead, frames, count, tids;
    void reset() { txSince = rxSince = first = last = 0; count = tids = 0; }
    void submitted(UInt64 now, UInt8 tid) {
        if (!first || now < last || now-last > 3000) {
            first = now; count = tids = 0;
        }
        ++count;
        tids |= 1u << tid;
        last = now;
    }
    // Independent evidence: a stuck producer/consumer pair, or sustained
    // reply-bearing unicast with no intervening RX. A drained ring alone
    // never constitutes a timeout. Compare completions across pointer wrap.
    UInt32 observe(UInt64 now, UInt32 rd, UInt32 done, bool txPending,
                   UInt32 rx, UInt32 packets, bool rxPending, UInt32 limit) {
        if (!txPending || rd != txRead || done != reclaimed || now < txSince) txSince = 0;
        if (!rxPending || rx != rxRead || packets != frames || now < rxSince) rxSince = 0;
        if (packets != frames || rx != rxRead || now < last || now-last > 3000) {
            first = last = 0; count = tids = 0;
        }
        txRead = rd; reclaimed = done; rxRead = rx; frames = packets;
        if (txPending && !txSince) txSince = now;
        if (rxPending && !rxSince) rxSince = now;
        if (txSince && now-txSince >= limit) return 1;
        if (rxSince && now-rxSince >= limit) return 2;
        return first && now-first >= limit && count >= 8 && now-last <= 2000 ? 3 : 0;
    }
};

struct MwBaSession {
    UInt32 live, nested, seen, done, retried, retry, blocked, negotiating;
    UInt32 pending, failed, replacing, guarded;
    UInt8 packets[8], threshold[8], queue[8], attempts[16], replacement[8];
    UInt32 admitted;
    UInt64 retryAfter[8], due[16];
    UInt32 failures, exhausted, completed, conflicts;
    void reset() {
        live = nested = seen = done = retried = retry = blocked = negotiating = 0;
        pending = failed = replacing = guarded = admitted = 0;
        for (unsigned i=0; i<16; ++i) {
            attempts[i] = 0;
            due[i] = 0;
            if (i<8) {
                packets[i] = threshold[i] = queue[i] = 0;
                retryAfter[i] = 0;
                replacement[i] = 8;
            }
        }
    }
    void release(UInt8 tid, bool tx) {
        const unsigned slot = tid + (tx ? 8 : 0);
        const UInt32 bit = 1u << tid;
        pending &= ~(1u << slot);
        failed &= ~(1u << slot);
        attempts[slot] = 0;
        due[slot] = 0;
        if (!tx) return;
        if ((replacing & bit) && replacement[tid] < 8)
            admitted |= 1u << replacement[tid];
        replacement[tid] = 8;
        admitted &= ~bit;
        live &= ~bit;
        nested &= ~bit;
        done &= ~bit;
        seen &= ~bit;
        negotiating &= ~bit;
        retried &= ~bit;
        retry &= ~bit;
        packets[tid] = 0;
        retryAfter[tid] = 0;
        replacing &= ~bit;
    }
    void request(UInt8 tid, bool tx) {
        const UInt32 mask = 1u << (tid + (tx ? 8 : 0));
        if (!(failed & mask)) pending |= mask;
    }
    bool ready(UInt64 now) const {
        for (int i=0; i<16; ++i)
            if ((pending & (1u << i)) && now >= due[i]) return true;
        return false;
    }
    int take(UInt64 now) {
        for (int i=0; i<16; ++i) {
            if ((pending & (1u << i)) && now >= due[i]) {
                pending &= ~(1u << i);
                return i;
            }
        }
        return -1;
    }
    void rejected(unsigned slot, UInt64 now) {
        ++failures;
        const UInt32 mask = 1u << slot;
        if (++attempts[slot] >= 3) {
            ++exhausted;
            failed |= mask;
            pending &= ~mask;
            if (slot >= 8) {
                replacing &= ~(1u << (slot & 7));
                replacement[slot & 7] = 8;
            }
            return;
        }
        pending |= mask;
        due[slot] = now + 250u * attempts[slot];
    }
    UInt32 unavailable(UInt64 now) const {
        UInt32 mask = blocked | negotiating | ((failed | pending) >> 8);
        for (unsigned i=0; i<8; ++i)
            if (now < retryAfter[i]) mask |= 1u << i;
        return mask;
    }
};

struct MwSta {
    UInt32 logged, invalidations;
    MwBaSession ba;
    MwDataProgress baWatch, linkWatch;
    UInt32 progressFault, baFault, baAffected;
    UInt32 rxTag[51]; // MwRxSlots, checked by the HAL
    UInt32 epoch, queued, inFlight, peak, requeues, discarded, done;
    UInt32 acFlight[4], acDone[4];
    UInt32 hwHtCap, acStops[4], gateBusy, reschedules, baReplaced, maxAggregate;
    UInt8 streamLimit() const {
        const UInt8 count = fwApi == 15 ? (hwHtCap >> 18) & 15 : 0;
        return count ? count : (UInt8)MwDefaultStreams;
    }
    UInt64 wakeUs;
    UInt32 wakeCount, wakeWaitUs, ackCount, ackQueueUs, ackDone, ackDmaUs;
    struct Credit { UInt8 ac, count, acks; UInt64 postedUs; } credit[32];
    UInt8 peer[6];
    UInt16 txCap, fwLimit, rateMap[18], power;
    UInt8 fwApi, minPower, maxPower;
    UInt32 initMask, badTlv, wmmUpdates, pauseEvents, limitEvents;
    UInt32 staleRx, badRx, staleCmd, scanDeferred, scanCancelled;
    UInt32 scan, scanEpoch, scanStops, scanReports, scanRetry, abortScan;
    UInt32 bgArmed, scanChunks, scanBusy;
    UInt32 pendingWmm, paused, closing, pendingCsa, rxEpoch;
    UInt64 lastTransferMs, trafficWindowMs, quietUntilMs;
    UInt32 trafficPackets, scanLoadHolds;
    // A brief inter-burst TCP gap is not a safe time to arm 8897 BG_SCAN.
    // Only the PCIe service owner records traffic. The refresh worker only
    // reads the published deadline, including after acquiring the chip gate.
    void transferred(UInt64 now) {
        lastTransferMs = now;
        if (!trafficWindowMs || now < trafficWindowMs || now-trafficWindowMs >= 1000) {
            trafficWindowMs = now;
            trafficPackets = 0;
        }
        if (++trafficPackets >= 32)
            __atomic_store_n(&quietUntilMs, now + 2500, __ATOMIC_RELEASE);
    }
    bool underLoad(UInt64 now) const {
        return now < __atomic_load_n(&quietUntilMs, __ATOMIC_ACQUIRE);
    }
    UInt32 session() const { return __atomic_load_n(&epoch, __ATOMIC_ACQUIRE); }
    bool active(UInt32 e) const { return e == session() && !closing; }
    void account(UInt32 index, UInt8 ac, UInt8 n, UInt64 posted = 0,
                 UInt8 acks = 0, UInt64 enqueuedSum = 0) {
        credit[index].acks = acks;
        credit[index].postedUs = posted;
        ackCount += acks;
        ackQueueUs += (UInt32)(posted * acks - enqueuedSum);
        credit[index].ac = ac;
        credit[index].count = n;
        acFlight[ac] += n;
        inFlight += n;
    }
    void complete(UInt32 index, UInt64 now = 0) {
        Credit &entry = credit[index];
        if (entry.acks) {
            ackDone += entry.acks;
            ackDmaUs += (UInt32)((now - entry.postedUs) * entry.acks);
            entry.acks = 0;
        }
        acFlight[entry.ac] -= entry.count;
        acDone[entry.ac] += entry.count;
        inFlight -= entry.count;
        done += entry.count;
        entry.count = 0;
    }
    void clearRing() {
        for (unsigned i = 0; i < 32; ++i) credit[i].count = credit[i].acks = 0;
        for (unsigned i = 0; i < 4; ++i) acFlight[i] = 0;
        inFlight = 0;
    }
    // main.c:331,398-447. Only firmware scans with CHAN_GAP allow
    // normal data during a foreground sweep. BG_SCAN_CONFIG is autonomous.
    bool dataAllowed() const {
        return !closing && !paused && !pendingCsa &&
            (!scan || scan == MwStaScanBg || (scan == MwStaScanExt && fwApi == 15));
    }
    bool controlPending() const { return pendingCsa || ba.pending || pendingWmm; }
    bool sleepAllowed(bool commands, bool rx, bool tx, bool scanWanted) const {
        return !commands && !rx && !tx && !scanWanted && !closing && !controlPending() &&
               !queued && !inFlight && !scan && !bgArmed;
    }
    UInt16 aggregateLimit() const {
        UInt32 n = fwLimit < txCap ? fwLimit : txCap;
        // 11n.h:90, cfp.c:360. A fixed HT MCS 0/1 forbids A-MSDU.
        unsigned words = 0;
        for (unsigned i = 0; i < sizeof(rateMap)/sizeof(rateMap[0]); ++i)
            if (rateMap[i]) ++words;
        if (txCap <= MwTxMinBuffer || (words <= 1 && (rateMap[2] & 3))) return 0;
        // 11n_aggr.c:174-190. Only the subframes count against tx_buf_size.
        return (UInt16)(n < MwTxAggregateBytes ? n : MwTxAggregateBytes);
    }
};

// main.c:869 and cfg80211_classify8021d: VLAN PCP, IPv4 or IPv6 DSCP.
static inline UInt8 mwStaPriority(const UInt8 *eth, UInt32 len)
{
    if (!eth || len < 16) return 0;
    if (eth[12] == 0x81 && !eth[13]) return eth[14] >> 5;
    if (eth[12] == 8 && !eth[13]) return eth[15] >> 5;
    if (eth[12] == 0x86 && eth[13] == 0xdd)
        return (eth[14] >> 1) & 7;
    return 0;
}

static inline UInt16 mwStaLE16(const UInt8 *p)
{
    return (UInt16)(p[0] | ((UInt16)p[1] << 8));
}

// sta_event.c:369-406,487-525. Ignore other stations, reject malformed
// TLVs transactionally. A firmware resume never grants WPA authorization.
static inline bool mwStaPause(const UInt8 *p, UInt32 n, const UInt8 *peer, UInt32 &state)
{
    UInt32 next = state;
    while (n >= 4) {
        const UInt16 type = mwStaLE16(p), len = mwStaLE16(p + 2);
        if (len > n - 4) return false;
        if (type == MwPauseTlv) {
            if (len < 8) return false;
            if (!memcmp(peer, p + 4, 6)) next = p[10] ? 1 : 0;
        }
        n -= 4 + len;
        p += 4 + len;
    }
    if (n) return false;
    state = next;
    return true;
}

// PCIe bus header, sta_rx.c:189-218. Reject the descriptor before reading
// destination, QoS or sequence. BAR is a control record with no Ethernet body.
static inline UInt32 mwStaRxSize(const UInt8 *p, UInt32 capacity)
{
    if (!p || capacity < 4 + MwRxPdBytes) return 0;
    const UInt32 wire = mwStaLE16(p);
    if (wire < 4 + MwRxPdBytes || wire > capacity)
        return 0;
    const UInt32 len = mwStaLE16(p + 6), off = mwStaLE16(p + 8);
    const UInt16 type = mwStaLE16(p + 10);
    if (type == 0xe7 && !len) return wire;
    if (off < MwRxPdBytes || off > wire - 4 || len > wire - 4 - off ||
        (len < 14 && type != 0xe7)) return 0;
    return wire;
}
