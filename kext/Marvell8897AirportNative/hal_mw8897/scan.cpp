// SPDX-License-Identifier: GPL-2.0-only
// Linux mwifiex (scan.c): Copyright 2011-2020 NXP
// macOS port and integration copyright (c) 2026 Xiufeng-dev

#include "Internal.hpp"

// scan.c:451,613,982. Share the supported station channel plan across
// legacy, extended and scheduled scans. DFS channels always stay passive.
//
// The 16 passive DFS channels cost 110 ms each and are 63% of a full 2.8 s
// sweep, while almost no AP here lives on one. MwPlanNoDfs / MwPlanDfsOnly
// let the legacy scan split the sweep in two so a normal AP is found in ~1.2 s
// and the DFS pass is only paid for when it is actually needed.
enum {
    MwPlanAll = 0,
    MwPlanNoDfs,
    MwPlanDfsOnly,
};

static UInt32
mwStaChannels(MwChanParam *out, UInt32 overrideMs, UInt32 plan = MwPlanAll)
{
    static const UInt8 channels[] = {
        1,2,3,4,5,6,7,8,9,10,11,12,13, 36,40,44,48,52,56,60,64,
        100,104,108,112,116,120,124,128,132,136,140,144,149,153,157,161,165
    };
    static_assert(sizeof(channels) == MwScanMax, "8897 channel plan");
    UInt32 n = 0;
    for (UInt32 i = 0; i < MwScanMax; ++i) {
        const UInt8 ch = channels[i];
        const bool dfs = (ch >= 52 && ch <= 64) || (ch >= 100 && ch <= 144);
        if (plan == MwPlanNoDfs && dfs) continue;
        if (plan == MwPlanDfsOnly && !dfs) continue;
        out[n].radio_type = ch > 14;
        out[n].chan_number = ch;
        out[n].scan_mode = MW8897_DISABLE_CHAN_FILT | MW8897_HIDDEN_SSID_REPORT |
                           (dfs ? MW8897_PASSIVE_SCAN : 0);
        out[n].min_time = 0;
        out[n].max_time = (UInt16)((overrideMs ? overrideMs : 40) + (dfs ? 70 : 0));
        ++n;
    }
    return n;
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
    return fSoftc.scanLife.activeLive() && !s.abortScan && !fSoftc.commands.stopped && !fSoftc.radioDegraded &&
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
Marvell8897::hwScan(bool full, UInt32 expectedScanEpoch)
{
    (void)full;
    MwSta &sta = fSoftc.sta;
    if (sta.scan || (fSoftc.resumeReinit && !fSoftc.resumeInitActive) ||
        fSoftc.radioDegraded || fSoftc.commands.stopped) return false;
    IOLockLock(fSoftc.cmdLock);
    const bool refresh = expectedScanEpoch != ~0u;
    const bool started = (!refresh || fSoftc.scanLife.live(expectedScanEpoch)) &&
        fSoftc.scanLife.start(refresh);
    IOLockUnlock(fSoftc.cmdLock);
    if (!started) { if (refresh) mwDeferRefresh(); return false; }
    const bool connected = fSoftc.assocAid && fSoftc.scanKeepLink && fSoftc.extScanOn;
    if (!mwStopScheduledScan() ||
        (!connected && fSoftc.assocAid && !mwDeauthCurrent())) {
        mwNotifyScan(false);
        IOLockLock(fSoftc.cmdLock);
        fSoftc.scanLife.stop();
        IOLockUnlock(fSoftc.cmdLock);
        return false;
    }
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
    // Empty/failed sweeps are terminal too. Keep the historical return value
    // (APs found) for join decisions; it is not WCL completion status.
    mwNotifyScan(fSoftc.scanLife.committed);
    sta.scan = MwStaScanIdle;
    IOLockLock(fSoftc.cmdLock);
    fSoftc.scanLife.stop();
    IOLockUnlock(fSoftc.cmdLock);
    mwSignalWork();
    return ok && live;
}

/*
 * One sweep of an explicit channel list: chunks of at most MwScanDefault
 * channels, each answered by HOSTCMD_802_11_SCAN. Returns false when the
 * sweep was aborted (firmware error, cancellation, budget) so the caller can
 * tell "no APs here" from "the sweep never finished".
 */
bool
Marvell8897::mwSweepChans(const MwChanParam *chans, UInt32 total, UInt64 start,
                          UInt32 *found)
{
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
    *found = count;
    return true;
}

/*
 * Is the network airportd currently wants to join part of the scan cache?
 * A wildcard scan (ic_des_esslen == 0) has nothing to verify.
 */
bool
Marvell8897::mwScanHasDesiredSsid()
{
    struct ieee80211com *ic = &fSoftc.ic;
    if (!ic->ic_des_esslen) return true;
    struct ieee80211_node *ni;
    RB_FOREACH(ni, ieee80211_tree, &ic->ic_tree) {
        if (ni->ni_esslen == ic->ic_des_esslen &&
            memcmp(ni->ni_essid, ic->ic_des_essid, ni->ni_esslen) == 0)
            return true;
    }
    return false;
}

bool
Marvell8897::mwScanLegacy(UInt64 start)
{
    MwChanParam chans[MwScanMax];
    fSoftc.ic.ic_state = IEEE80211_S_SCAN;
    /*
     * Two-stage sweep. The 22 non-DFS channels take ~1.2 s, the 16 passive
     * DFS channels another ~1.9 s. Scanning everything every time made the
     * Wi-Fi menu sit on "searching" for 2.8 s per sweep. The DFS pass is now
     * only run when the fast pass did not produce the network we are trying
     * to join (or produced nothing at all), so an AP on a DFS channel is
     * still found - it just costs one extra pass.
     */
    UInt32 total = mwStaChannels(chans, fSoftc.scanDwellMs, MwPlanNoDfs);
    UInt32 count = 0;
    if (!mwSweepChans(chans, total, start, &count)) return false;
    bool dfsPass = false;
    if (count == 0 || !mwScanHasDesiredSsid()) {
        const UInt32 nd = mwStaChannels(chans, fSoftc.scanDwellMs, MwPlanDfsOnly);
        UInt32 more = 0;
        if (!nd || !mwSweepChans(chans, nd, start, &more)) return false;
        count += more;
        total += nd;
        dfsPass = true;
    }
    MWLOG("scan: legacy sweep %s: %u APs, %u ch, %u ms",
          dfsPass ? "non-DFS + DFS" : "non-DFS only", (unsigned)count,
          (unsigned)total, (unsigned)(mwAbsMs() - start));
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
    if (!mwScanLive()) return 0;
    struct ieee80211com *ic = &fSoftc.ic;
    ic->ic_flags |= IEEE80211_F_ASCAN;
    fSoftc.scanAps = count;

    UInt32 nodes = 0, withSsid = 0;
    struct ieee80211_node *ni = NULL;
    RB_FOREACH(ni, ieee80211_tree, &ic->ic_tree) {
        nodes++;
        if (ni->ni_esslen)
            withSsid++;
        if (nodes <= 6 && fSoftc.apDump) {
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
    fSoftc.scanLife.committed = true;
    return count > 0;
}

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
    auto &desc = fSoftc.scanDescriptor;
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
            if (fSoftc.apDump)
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

void
Marvell8897::hwRefreshThreadEntry(void *param, wait_result_t code)
{
    (void)code;
    Marvell8897 *self = (Marvell8897 *)param;
    if (self) {
        if (!self->fSoftc.serviceStop) self->hwRefreshTask();
        __atomic_store_n(&self->fSoftc.refreshPending, 0u, __ATOMIC_RELEASE);
        self->mwSignalWork();
    }
}

// The equivalent of mwifiex scan_block plus local command arbitration.
// A quiet AP need not send ADDBA or carry any data to release a scan.
void
Marvell8897::mwScheduleScan()
{
    if (!fSoftc.scanLife.open() || fSoftc.serviceStop || fSoftc.refreshPending || fSoftc.joinPending || fSoftc.assocPending ||
        fSoftc.chipGate || fSoftc.sta.scan || fSoftc.sta.controlPending()) {
        /*
         * Diagnostic: an accepted WCL scan request dies here when one of these
         * latches is stuck. Log which one, at most one line per 5 s per reason.
         */
        static UInt64 lastMs;
        static UInt32 lastWhy;
        const UInt64 now = mwAbsMs();
        const UInt32 why = !fSoftc.scanLife.open() ? 1u : fSoftc.serviceStop ? 2u :
            fSoftc.refreshPending ? 3u : (fSoftc.joinPending || fSoftc.assocPending) ? 4u :
            fSoftc.chipGate ? 5u : fSoftc.sta.scan ? 6u : 7u;
        if (why != lastWhy || now - lastMs >= 5000) {
            lastWhy = why;
            lastMs = now;
            MWLOG("sched: blocked why=%u open=%u stop=%u rPending=%u join=%u assoc=%u "
                  "gate=%u staScan=%u ctl=%u wanted=%u/%u wcl=%u state=%u",
                  (unsigned)why, fSoftc.scanLife.open() ? 1u : 0u,
                  fSoftc.serviceStop ? 1u : 0u, (unsigned)fSoftc.refreshPending,
                  fSoftc.joinPending ? 1u : 0u, fSoftc.assocPending ? 1u : 0u,
                  fSoftc.chipGate ? 1u : 0u, (unsigned)fSoftc.sta.scan,
                  fSoftc.sta.controlPending() ? 1u : 0u, (unsigned)fSoftc.scanWanted,
                  (unsigned)fSoftc.refreshWanted,
                  fSoftc.ic.ic_wcl_scan_requested ? 1u : 0u,
                  (unsigned)fSoftc.ic.ic_state);
        }
        return;
    }
    bool bg = (fSoftc.ic.ic_flags & IEEE80211_F_BGSCAN) != 0;
    if (bg && (!fSoftc.assocAid || !fSoftc.extScanOn || fSoftc.scanRefreshOff)) {
        MWLOG("refresh: bg request demoted, assoc=%u extOn=%u refreshOff=%u",
              fSoftc.assocAid ? 1u : 0u, fSoftc.extScanOn ? 1u : 0u,
              (unsigned)fSoftc.scanRefreshOff);
        fSoftc.ic.ic_flags &= ~IEEE80211_F_BGSCAN;
        fSoftc.ic.ic_flags |= IEEE80211_F_ASCAN;
        ++fSoftc.bgReqs;
        bg = false;
    }
#ifdef AIRPORT_WCL
    /* airportd asks through WCL while the interface already sits in S_SCAN, so
     * no state transition reaches mwNewState: serve the request here. */
    if (!fSoftc.scanWanted && !fSoftc.refreshWanted &&
        fSoftc.ic.ic_wcl_scan_requested && fSoftc.ic.ic_state == IEEE80211_S_SCAN)
        fSoftc.scanWanted = 1;
#endif
    if (!bg && !fSoftc.scanWanted && !fSoftc.refreshWanted) {
        static UInt64 lastMs;
        const UInt64 now = mwAbsMs();
        if (fSoftc.ic.ic_wcl_scan_requested && now - lastMs >= 5000) {
            lastMs = now;
            MWLOG("sched: request with no work, bg=%u wcl=%u state=%u flags=%08x",
                  bg ? 1u : 0u, fSoftc.ic.ic_wcl_scan_requested ? 1u : 0u,
                  (unsigned)fSoftc.ic.ic_state, (unsigned)fSoftc.ic.ic_flags);
        }
        return;
    }
    /*
     * A desired ESSID used to veto the scan outright. airportd sets the
     * preferred SSID before it scans, so after Wi-Fi is switched off and on
     * again the interface sat in S_SCAN with ic_des_esslen != 0, every scan
     * request was dropped here and the scan cache never held the AP again -
     * the network list came back empty and the join could never complete.
     * joinPending/assocPending are already excluded above, so a directed scan
     * can be served normally. Do NOT log here: this runs on every service tick
     * (1-4 ms) and a single IOLog per tick floods the kernel log ring and
     * stalls the driver thread at boot.
     */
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
        /*
         * The request was refused outright (not deferred into refreshWanted).
         * Leaving scanWanted set made it sticky: mwScheduleScan is called on
         * every service tick, so the flag stayed 1 until an association, which
         * also kept mwSleepAllowed() false for the whole session.
         */
        mwDeferRefresh();
        return;
    }
    fSoftc.scanWanted = 0;
    // The accepted WCL request is retired only by completion/abort, not queueing.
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
    if (!fSoftc.scanLife.queuedLive()) {
        MWLOG("refresh: worker dropped, queue ticket stale (epoch=%u queued=%u)",
              fSoftc.scanLife.currentEpoch(), fSoftc.scanLife.queuedEpoch);
        return;
    }
    if (fSoftc.joinPending || fSoftc.assocPending) {
        mwDeferRefresh();
        MWLOG("refresh: aborted, a join/association is waiting for the chip");
        return;
    }
    const UInt32 gate = mwChipTake(&fSoftc, MW_GATE_REFRESH, 0, "refresh");
    if (gate == 0) {
        mwDeferRefresh();
        MWLOG("refresh: chip busy");
        return;
    }

    if (!fSoftc.scanLife.queuedLive()) {
        mwChipPut(&fSoftc, gate);
        return;
    }
    if (fSoftc.joinPending || fSoftc.assocPending) {
        mwDeferRefresh();
        mwChipPut(&fSoftc, gate);
        MWLOG("refresh: yielding to a connect in progress (join=%u assoc=%u des=%u)",
              fSoftc.joinPending, fSoftc.assocPending,
              (unsigned)fSoftc.ic.ic_des_esslen);
        return;
    }
    // A BA request or key transition may have arrived since queueing.
    if (mwRefreshBlocked()) {
        mwDeferRefresh();
        fSoftc.scanDeferrals++;
        mwChipPut(&fSoftc, gate);
        return;
    }
    const bool connected = (fSoftc.assocAid != 0);
    fSoftc.scanKeepLink = connected && fSoftc.extScanOn;
    const bool ok = hwScan(false, fSoftc.scanLife.queuedEpoch);
    fSoftc.scanKeepLink = false;
    mwChipPut(&fSoftc, gate);
    if (!fSoftc.scanLife.queuedLive()) return;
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
Marvell8897::mwBeginWclScan()
{
    IOLockLock(fSoftc.cmdLock);
    UInt32 ticket = fSoftc.scanLife.beginRequest();
    IOLockUnlock(fSoftc.cmdLock);
    return ticket;
}

void
Marvell8897::mwFinishWclScan(UInt32 ticket)
{
    IOLockLock(fSoftc.cmdLock);
    fSoftc.scanLife.finishRequest(ticket);
    IOLockUnlock(fSoftc.cmdLock);
}

bool
Marvell8897::mwAcceptWclScan(UInt32 ticket, const MwScanCompletion &event)
{
    IOLockLock(fSoftc.cmdLock);
    bool accepted = fSoftc.scanLife.accepts(ticket, event);
    IOLockUnlock(fSoftc.cmdLock);
    return accepted;
}

void
Marvell8897::mwNotifyScan(bool success)
{
#ifdef AIRPORT_WCL
    MwScanCompletion event = {};
    IOLockLock(fSoftc.cmdLock);
    bool notify = fSoftc.scanLife.completion(event, success);
    IOLockUnlock(fSoftc.cmdLock);
    // handleWCLEvent synchronously hops to the interface gate. Never hold
    // cmdLock here: off/begin/finish are themselves interface-gated callers.
    if (notify && fSoftc.ic.ic_event_handler)
        (*fSoftc.ic.ic_event_handler)(&fSoftc.ic, IEEE80211_EVT_SCAN_DONE, &event);
#else
    (void)success;
#endif
}

void
Marvell8897::mwDeferRefresh()
{
    IOLockLock(fSoftc.cmdLock);
    if (fSoftc.scanLife.open() &&
        (!fSoftc.refreshPending || fSoftc.scanLife.retry()))
        fSoftc.refreshWanted = 1;
    else
        MWLOG("refresh: defer refused open=%u pending=%u retry=%u",
              fSoftc.scanLife.open() ? 1u : 0u, (unsigned)fSoftc.refreshPending,
              fSoftc.scanLife.retry() ? 1u : 0u);
    IOLockUnlock(fSoftc.cmdLock);
    mwSignalWork();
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
/*
 * Diagnostic: why a connected-state scan request never turned into a sweep.
 * Rate limited to one line per 5 s per reason so the service tick cannot
 * flood the kernel log ring.
 */
void
Marvell8897::mwLogRefreshWhy(UInt32 why)
{
    static UInt64 lastMs;
    static UInt32 lastWhy;
    const UInt64 now = mwAbsMs();
    if (why == lastWhy && now - lastMs < 5000) return;
    lastMs = now;
    lastWhy = why;
    const MwSta &sta = fSoftc.sta;
    MWLOG("refresh: blocked why=%u assoc=%u extOn=%u refreshOff=%u rPending=%u "
          "load=%u closing=%u paused=%u wmm=%u ba=%u csa=%u scan=%u queued=%u "
          "inflight=%u fenced=%u stopped=%u txPend=%u irq=%u cmdInFlight=%u addba=%u",
          (unsigned)why, fSoftc.assocAid ? 1u : 0u, (unsigned)fSoftc.extScanOn,
          (unsigned)fSoftc.scanRefreshOff, (unsigned)fSoftc.refreshPending,
          sta.underLoad(now) ? 1u : 0u, sta.closing ? 1u : 0u, sta.paused ? 1u : 0u,
          sta.pendingWmm ? 1u : 0u, sta.ba.pending ? 1u : 0u, sta.pendingCsa ? 1u : 0u,
          sta.scan ? 1u : 0u, sta.queued ? 1u : 0u, sta.inFlight ? 1u : 0u,
          fSoftc.commands.fenced ? 1u : 0u, fSoftc.commands.stopped ? 1u : 0u,
          fSoftc.txPending ? 1u : 0u, fSoftc.irq.pending() ? 1u : 0u,
          fSoftc.cmdInFlight ? 1u : 0u, (unsigned)fSoftc.addbaPending);
}

bool
Marvell8897::hwStartRefreshThread()
{
    // Associated sweeps use the keep-link path. A full scan remains
    // available before association and when changing networks.
    if (!MW8897_SCAN_REFRESH && fSoftc.assocAid != 0) {
        mwLogRefreshWhy(1);
        return false;       /* see MW8897_SCAN_REFRESH in the header */
    }
    if (fSoftc.scanRefreshOff) {
        mwLogRefreshWhy(2);
        return false;
    }
    if (fSoftc.assocAid != 0 && !fSoftc.extScanOn) {
        mwLogRefreshWhy(3);
        return false;
    }
    if (mwRefreshBlocked()) {
        if (!fSoftc.refreshWanted) {
            ++fSoftc.scanDeferrals;
            ++fSoftc.sta.scanDeferred;
        }
        fSoftc.refreshWanted = 1;
        mwLogRefreshWhy(4);
        return false;
    }
    if (fSoftc.assocAid != 0 && fSoftc.extScanHoldUntil != 0 &&
        mwAbsMs() < fSoftc.extScanHoldUntil) {
        mwLogRefreshWhy(5);
        return false;
    }
    if (!fSoftc.radioUp || !fSoftc.scanDone || fSoftc.radioDegraded) {
        mwLogRefreshWhy(6);
        return false;
    }
    if (fSoftc.refreshPending) {
        mwLogRefreshWhy(7);
        return false;
    }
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
            mwLogRefreshWhy(8);
            return false;
        }
    }
    if (fSoftc.assocAid != 0 && fSoftc.extScanGapMs != 0 &&
        fSoftc.lastExtScanMs != 0) {
        const UInt64 now = mwAbsMs();
        if (now >= fSoftc.lastExtScanMs &&
            (now - fSoftc.lastExtScanMs) < fSoftc.extScanGapMs) {
            fSoftc.refreshWanted = 1;
            mwLogRefreshWhy(9);
            return false;
        }
    }

    if (fSoftc.joinPending || fSoftc.assocPending) {
        mwLogRefreshWhy(10);
        return false;
    }

    /*
     * A preferred SSID must not block a scan. airportd sets the preferred
     * network before it asks for the list, so refusing here left the interface
     * with an empty network list after Wi-Fi was toggled off and on, and the
     * join that follows the scan could never start. The actual join and
     * association are gated by joinPending/assocPending above and at the top of
     * this function, so a directed scan is safe while one is merely preferred.
     */

    IOLockLock(fSoftc.cmdLock);
    if (fSoftc.refreshPending || !fSoftc.scanLife.queue()) {
        IOLockUnlock(fSoftc.cmdLock);
        return false;
    }
    fSoftc.refreshPending = 1;
    fSoftc.refreshWanted = 0;
    IOLockUnlock(fSoftc.cmdLock);

    thread_t th = NULL;
    const kern_return_t kr =
        kernel_thread_start(&Marvell8897::hwRefreshThreadEntry, this, &th);
    if (kr != KERN_SUCCESS || th == NULL) {
        mwDeferRefresh();
        __atomic_store_n(&fSoftc.refreshPending, 0u, __ATOMIC_RELEASE);
        MWLOG("refresh: kernel_thread_start failed 0x%x", kr);
        return false;
    }
    thread_deallocate(th);
    return true;
}

void
Marvell8897::mwChanInit()
{
    struct ieee80211com *ic = &fSoftc.ic;

    for (int ch = 1; ch <= 13; ch++) {
        struct ieee80211_channel *c = &ic->ic_channels[ch];
        c->ic_freq  = (u_int16_t)(2407 + ch * 5);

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

void
Marvell8897::mwFeedBeacon(const UInt8 *bss, UInt32 len, UInt8 rssi, UInt8 chan,
                        bool hasRsn)
{
    if (bss == NULL || len < 19 ||
        (fSoftc.scanLife.active && !mwScanLive()) || !fSoftc.scanLife.open())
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

    if (ielen <= MW8897_IE_CACHE_LEN) {
        UInt32 slot = MW8897_IE_CACHE_SLOTS;
        for (UInt32 i = 0; i < fSoftc.ieCount && i < MW8897_IE_CACHE_SLOTS; i++) {
            if (IEEE80211_ADDR_EQ(fSoftc.ieBssid[i], bss)) {
                slot = i;
                break;
            }
        }
        if (slot == MW8897_IE_CACHE_SLOTS) {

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
    if (!fSoftc.scanLife.open() ||
        (fSoftc.scanLife.active && !mwScanLive())) {
        mbuf_freem(m);
        ieee80211_release_node(ic, ni);
        return;
    }
    ieee80211_inputm(ifp, m, ni, &rxi, NULL);
    ieee80211_release_node(ic, ni);

    struct ieee80211_node *created = ieee80211_find_node(ic, bss);
    if (created != NULL) {
        IEEE80211_ADDR_COPY(created->ni_bssid, bss);

    } else {
        MWLOG("feed: no node found for %02x:%02x:%02x:%02x:%02x:%02x",
              bss[0], bss[1], bss[2], bss[3], bss[4], bss[5]);
    }
}

/*
 * Fullmac: the host never sees the AP's beacons, so net80211 and WCL only get
 * synthetic ones built from the last scan. Once associated, keep feeding the
 * associated BSS every second from the IE cache: WCL's join completion waits
 * for a first beacon from the joined BSSID (FirstBeacon + LinkStatus), and the
 * LQM/BEACON_INFO polls airportd runs afterwards need a fresh one as well.
 */
void
Marvell8897::mwFeedCachedBeacon()
{
    struct ieee80211com *ic = &fSoftc.ic;
    if (ic->ic_bss == NULL)
        return;
    const UInt8 *bssid = ic->ic_bss->ni_bssid;
    UInt32 slot = MW8897_IE_CACHE_SLOTS;
    for (UInt32 i = 0; i < fSoftc.ieCount && i < MW8897_IE_CACHE_SLOTS; i++) {
        if (IEEE80211_ADDR_EQ(fSoftc.ieBssid[i], bssid)) {
            slot = i;
            break;
        }
    }
    if (slot == MW8897_IE_CACHE_SLOTS || fSoftc.ieLen[slot] == 0 ||
        fSoftc.ieLen[slot] > MW8897_IE_CACHE_LEN)
        return;

    UInt8 desc[19 + MW8897_IE_CACHE_LEN];
    bzero(desc, 19);
    memcpy(desc, bssid, 6);
    const UInt16 interval = 100;
    const UInt16 cap = (UInt16)ic->ic_bss->ni_capinfo;
    memcpy(desc + 15, &interval, 2);
    memcpy(desc + 17, &cap, 2);
    memcpy(desc + 19, fSoftc.ieBuf[slot], fSoftc.ieLen[slot]);

    const int rssi = ic->ic_bss->ni_rssi;
    const UInt8 mag = (rssi > 0 && rssi < 100) ? (UInt8)(100 - rssi) : 48;
    UInt8 chan = 1;
    if (ic->ic_bss->ni_chan != NULL) {
        const int freq = (int)ic->ic_bss->ni_chan->ic_freq;
        if (freq >= 5000)
            chan = (UInt8)((freq - 5000) / 5);
        else if (freq == 2484)
            chan = 14;
        else if (freq >= 2412)
            chan = (UInt8)((freq - 2407) / 5);
    }
    mwFeedBeacon(desc, 19u + (UInt32)fSoftc.ieLen[slot], mag, chan,
                 fSoftc.ieRsn[slot] != 0);
}
