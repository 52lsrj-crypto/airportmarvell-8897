// SPDX-License-Identifier: GPL-2.0-only
// Linux mwifiex (wmm.c): Copyright 2011-2020 NXP
// macOS port and integration copyright (c) 2026 Xiufeng-dev

#include "Internal.hpp"

// WMM ACI wire order: BE, BK, VI, VO. Order queues by average backoff,
// then by AC. All STA traffic has one receiver (the associated AP).
UInt8
mwAc(UInt8 tid)
{
    static const UInt8 ac[8] = {0,1,1,0,2,2,3,3};
    return ac[tid & 7];
}

bool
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

UInt8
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
bool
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

UInt8
mwWmmPick(const MwWmm &w, UInt32 mask)
{
    UInt8 best = 8;
    for (UInt8 t = 0; t < 8; ++t)
        if ((mask & (1u << t)) && (best == 8 || mwHigher(w, t, best))) best = t;
    return best;
}

// 11n.h:100-151. Admit at most one setup per service pass. An inferior
// request cannot stall scanning when all firmware streams are occupied.
UInt8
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
UInt8
mwBaThreshold(UInt64 ns)
{
    ns += (ns >> 32) + (ns >> 16);
    return MW8897_BA_SETUP_PACKET_OFFSET + (UInt8)ns % MW8897_BA_SETUP_MAX_PACKET_THRESHOLD;
}

UInt32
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
