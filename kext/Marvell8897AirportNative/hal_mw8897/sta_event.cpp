// SPDX-License-Identifier: GPL-2.0-only
// Linux mwifiex (sta_event.c, 11n_rxreorder.c): Copyright 2011-2020 NXP
// macOS port and integration copyright (c) 2026 Xiufeng-dev

#include "Internal.hpp"

// Marvell fw.h: packed LE fields, starting after the event cause.
// This observer never touches a reorder table from a command wait loop.
UInt16
mwBaLE16(const UInt8 *p)
{
    return (UInt16)(p[0] | ((UInt16)p[1] << 8));
}

void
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
bool
mwBaRetryable(bool sent, bool valid, UInt8 result, bool retried)
{
    return (!sent && !retried) || (valid && result == MW8897_BA_RESULT_TIMEOUT);
}

UInt32
mwTxBaCandidates(UInt32 seen, UInt32 done, UInt32 needReply)
{
    const UInt32 allowed = (1u << MW8897_BA_FIRST_VOICE_TID) - 1u;
    return seen & ~(done | needReply) & allowed;
}

bool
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

void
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
            const UInt32 ei = freeze.evtIdx & (MW_FRZ_EVT - 1);
            freeze.evtMs[ei] = (UInt32)(mwAbsMs() & 0xFFFFFFFFu);
            freeze.evtId[ei] = eid;
            freeze.evtLen[ei] = len;
            for (unsigned b = 0; b < 4; b++) {
                const UInt32 off = 8u + b * 4u;
                freeze.evtBody[ei][b] = (off + 4u <= len)
                    ? (UInt32)(buf[off] | (buf[off+1] << 8) |
                               (buf[off+2] << 16) | ((UInt32)buf[off+3] << 24))
                    : 0;
            }
            freeze.evtIdx = ei + 1;
            if (freeze.evtN < MW_FRZ_EVT)
                freeze.evtN++;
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
        if (eid == MW8897_EVENT_BG_SCAN_REPORT && fSoftc.bgScanActive &&
            fSoftc.scanLife.activeLive()) {
            fSoftc.bgScanReports++;
            MWLOG("scan: bg scan report event (len=%u)", len);
        }
        if (eid == MW8897_EVENT_BG_SCAN_STOPPED && fSoftc.bgScanActive &&
            fSoftc.scanLife.activeLive()) {
            fSoftc.bgScanStops++;
            MWLOG("scan: bg scan stopped event (len=%u)", len);
        }
        if (eid == MW8897_EVENT_EXT_SCAN && fSoftc.extScanActive &&
            fSoftc.scanLife.activeLive()) {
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
