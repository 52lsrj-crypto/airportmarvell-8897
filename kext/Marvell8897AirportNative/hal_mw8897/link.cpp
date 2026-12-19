// SPDX-License-Identifier: GPL-2.0-only
// macOS link snapshots and reporting copyright (c) 2026 Xiufeng-dev

#include "Internal.hpp"

/*
 * net80211/iwm RSSI convention: the drivers store 100 + dBm (a 0..~100
 * percentage-style value) and the overlay converts back with -100 on the way
 * out. Anything outside a sane dBm range is clamped instead of wrapping.
 */
UInt8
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
