// SPDX-License-Identifier: GPL-2.0-only
// Linux mwifiex (11n_rxreorder.c): Copyright 2011-2020 NXP
// macOS port and integration copyright (c) 2026 Xiufeng-dev

#include "Internal.hpp"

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
