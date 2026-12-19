// Linux mwifiex (cfp.c, fw.h): Copyright 2011-2020 NXP
// macOS port and integration copyright (c) 2026 Xiufeng-dev
#pragma once

// 88W8897, 11ac format (fw.h:698,1321). Keep raw values for diagnostics.
// A zero rate is unavailable. Legacy index zero is a valid 1 Mbps rate.
struct MwPhyRate {
    UInt16 halfMbps, width;
    UInt8 index, info, format, nss, mcs, shortGi;
};

// mwifiex cfp.c:64-141,184-231 (14f0bcf3021b), in 500 kbit/s units.
// VHT rows per NSS: 160/80/40/20, long then short GI. HT: 40/20.
// Legacy OFDM index 4 follows cfg80211.c:1431 (same as index 5).
static inline MwPhyRate mwPhyRate(UInt8 index, UInt8 info)
{
    static const UInt8 legacy[] = {2,4,11,22,12,12,18,24,36,48,72,96,108};
    static const UInt16 ht[4][16] = {
        { 27, 54, 81, 108, 162, 216, 243, 270, 54, 108, 162, 216, 324, 432, 486, 540 },
        { 30, 60, 90, 120, 180, 240, 270, 300, 60, 120, 180, 240, 360, 480, 540, 600 },
        { 13, 26, 39, 52, 78, 104, 117, 130, 26, 52, 78, 104, 156, 208, 234, 260 },
        { 14, 28, 43, 57, 86, 115, 130, 144, 28, 57, 86, 115, 173, 231, 260, 288 },
    };
    static const UInt16 vht[16][10] = {
        { 117, 234, 351, 468, 702, 936, 1053, 1170, 1404, 1560 },
        { 130, 260, 390, 520, 780, 1040, 1170, 1300, 1560, 1734 },
        { 59, 117, 176, 234, 351, 468, 527, 585, 702, 780 },
        { 65, 130, 195, 260, 390, 520, 585, 650, 780, 867 },
        { 27, 54, 81, 108, 162, 216, 243, 270, 324, 360 },
        { 30, 60, 90, 120, 180, 240, 270, 300, 360, 400 },
        { 13, 26, 39, 52, 78, 104, 117, 130, 156, 0 },
        { 15, 29, 44, 58, 87, 116, 130, 145, 174, 0 },
        { 234, 468, 702, 936, 1404, 1872, 2106, 2340, 2808, 3120 },
        { 260, 520, 780, 1040, 1560, 2080, 2340, 2600, 3120, 3467 },
        { 117, 234, 351, 468, 702, 936, 1053, 1170, 1404, 1560 },
        { 130, 260, 390, 520, 780, 1040, 1170, 1300, 1560, 1734 },
        { 54, 108, 162, 216, 324, 432, 486, 540, 648, 720 },
        { 60, 120, 180, 240, 360, 480, 540, 600, 720, 800 },
        { 26, 52, 74, 104, 156, 208, 234, 260, 312, 0 },
        { 29, 58, 87, 116, 174, 230, 260, 289, 347, 0 },
    };
    MwPhyRate r = {};
    r.index = index;
    r.info = info;
    r.format = info & 3;
    if (!r.format) {
        if (index < sizeof(legacy)) r.halfMbps = legacy[index];
        return r;
    }
    const UInt8 bw = (info >> 2) & 3;
    r.width = 20u << bw;
    r.shortGi = (info >> 4) & 1;
    if (r.format == 1 && bw <= 1 && (index < 16 || (index == 32 && bw == 1))) {
        r.mcs = index;
        r.nss = index == 32 ? 1 : 1 + index / 8;
        r.halfMbps = index == 32 ? 12 + r.shortGi : ht[2 * (1 - bw) + r.shortGi][index];
    } else if (r.format == 2 && (index >> 4) < 2 && (index & 15) < 10) {
        r.nss = 1 + (index >> 4);
        r.mcs = index & 15;
        r.halfMbps = vht[8 * (r.nss - 1) + 2 * (3 - bw) + r.shortGi][r.mcs];
    }
    return r;
}

enum MwLinkQuery { MwSignalInfo, MwTxRate, MwDtim, MwGetLog, MwTxPower, MwLinkQueries };
enum { MwSignalCmd = 0x00a4, MwTxRateCmd = 0x007f, MwMibCmd = 0x0016,
       MwLogCmd = 0x000b, MwDtimOid = 3, MwMibRoom = 128, MwLogWords = 19 };
struct MwDtimRequest {
    UInt16 query, oid, capacity;
    UInt8 value[MwMibRoom];
};
static_assert(sizeof(MwDtimRequest) == 134, "SNMP_MIB GET size");

// fw.h host_cmd_ds_802_11_get_log. Values are firmware totals, not
// per-association deltas. Reserved word 12 is never exported.
enum MwLogField {
    MwMulticastTx, MwFailed, MwRetry, MwMultiRetry, MwDuplicate, MwRtsOk,
    MwRtsFail, MwAckFail, MwRxFrag, MwMulticastRx, MwFcs, MwTxFrames,
    MwLogReserved, MwIcv0, MwIcv1, MwIcv2, MwIcv3, MwBcnRx, MwBcnMiss
};

static inline int mwDbm(UInt16 raw)
{
    const int v = (short)raw;
    return (v < -127 || v > 127) ? 0 : v > 0 ? -v : v;
}

struct MwLink {
    UInt32 epoch, valid, errors[MwLinkQueries], updates[MwLinkQueries];
    UInt64 last[MwLinkQueries], txBytes, rxBytes, txPackets, rxPackets;
    MwPhyRate tx, rx;
    UInt16 signal[8]; // data then beacon, last then avg, RSSI/NF pairs
    UInt16 dtim, beacon, capability, txPower;
    UInt32 log[MwLogWords];
    char country[3];
    UInt8 source[6];
    int rxNoise, rxSnr;
    bool powerValid;
    bool has(unsigned q) const { return (valid & (1u << q)) != 0; }
    int level(bool noise) const {
        if (!has(MwSignalInfo)) return 0;
        // cfg80211 station signal uses beacon average, survey uses last NF.
        const UInt8 order[] = {6,4,2,0};
        for (unsigned i = 0; i < 4; ++i) {
            const int dbm = mwDbm(signal[order[noise ? (i ^ 1) : i] + noise]);
            if (dbm) return dbm;
        }
        return 0;
    }
    void reset(UInt32 session) {
        bzero(this, sizeof(*this));
        epoch = session;
    }
    void receive(const UInt8 *pd, const UInt8 *sa) {
        memcpy(source, sa, sizeof(source));
        rx = mwPhyRate(pd[11], pd[14]);
        rxSnr = (signed char)pd[12];
        rxNoise = mwDbm((UInt16)(signed char)pd[13]);
    }
    bool accept(UInt32 owner, unsigned q, const UInt8 *p, UInt32 len, UInt64 now) {
        if (owner != epoch || q >= MwLinkQueries) return false;
        valid &= ~(1u << q);
        bool ok = false;
        if (q == MwTxRate) {
            tx = (p && len >= 2) ? mwPhyRate(p[0],p[1]) : MwPhyRate{};
            ok = tx.halfMbps != 0;
        } else if (q == MwSignalInfo) {
            bzero(signal, sizeof(signal));
            if (p && len >= 22 && !mwStaLE16(p)) {
                for (unsigned i = 0; i < 8; ++i) {
                    signal[i] = mwStaLE16(p + 6 + 2*i);
                    if (!(i & 1) && mwDbm(signal[i])) ok = true;
                }
            }
        } else if (q == MwDtim) {
            dtim = 0;
            if (p && len >= 7 && !mwStaLE16(p) && mwStaLE16(p+2) == MwDtimOid) {
                const unsigned n = mwStaLE16(p+4);
                if (n && n <= len - 6) dtim = n == 1 ? p[6] : mwStaLE16(p+6);
                ok = dtim && dtim <= 255;
            }
        } else if (q == MwTxPower) {
            powerValid = p && len >= 6 && !mwStaLE16(p);
            txPower = powerValid ? mwStaLE16(p+2) : 0;
            ok = powerValid;
        } else if (q == MwGetLog) {
            bzero(log, sizeof(log));
            if (p && len >= sizeof(log)) {
                for (unsigned i = 0; i < MwLogWords; ++i)
                    if (i != MwLogReserved)
                        log[i] = mwStaLE16(p+4*i) | ((UInt32)mwStaLE16(p+4*i+2) << 16);
                ok = true;
            }
        }
        if (!ok) { ++errors[q]; return false; }
        valid |= 1u << q;
        ++updates[q];
        last[q] = now;
        return true;
    }
};

// decl.h:255, util.c:779, debugfs.c:263. Use the AC format of RxPD
// rather than the pre-AC HT40 bit test in cfp.c:507. Preserve the Linux
// histogram layout, with an extra bucket for unrepresentable rates.
struct MwLinkHistogram {
    enum { MaxSamples = 1048576, Other = 74 };
    UInt32 samples, rate[Other + 1], snr[256], noise[256], signal[256];

    void add(const MwPhyRate &r, int sn, int nf) {
        if (samples >= MaxSamples) bzero(this, sizeof(*this));
        ++samples;
        unsigned bin = Other;
        if (r.halfMbps) {
            if (!r.format) bin = r.index > 4 ? r.index - 1 : r.index;
            else if (r.format == 1 && r.mcs < 16)
                bin = (r.width == 40 ? 28 : 12) + r.mcs;
            else if (r.format == 2 && r.width <= 80)
                bin = 44 + 10 * ((r.info >> 2) & 3) + r.mcs;
        }
        ++rate[bin];
        if (sn >= -128 && sn <= 127) ++snr[sn + 128];
        if (nf < 0 && nf >= -128) {
            ++noise[nf + 128];
            if (sn + nf >= -128 && sn + nf <= 127) ++signal[sn + nf + 128];
        }
    }
};

// Linux cfp.c region_code_mapping_t. "ZZ" is itlwm's unknown-country marker.
static inline const char *mwFirmwareRegion(UInt16 code)
{
    switch (code) {
        case 0x10: return "US";
        case 0x20: return "CA";
        case 0x30: case 0x32: return "FR";
        case 0x31: return "ES";
        case 0x40: case 0x41: return "JP";
        case 0x50: return "CN";
        default: return "ZZ";
    }
}
