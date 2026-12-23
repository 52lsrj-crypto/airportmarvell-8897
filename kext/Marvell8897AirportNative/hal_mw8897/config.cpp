// SPDX-License-Identifier: GPL-2.0-only
// macOS driver configuration copyright (c) 2026 Xiufeng-dev

#include "Internal.hpp"

static bool
mwTuneRead(char *buf, UInt32 cap)
{
    if (buf == NULL || cap < 2)
        return false;
    buf[0] = '\0';

    vfs_context_t ctx = vfs_context_current();
    vnode_t vp = NULL;
    if (vnode_open(MW8897_TUNE_FILE, FREAD, 0, 0, &vp, ctx) != 0 || vp == NULL)
        return false;

    int total = 0;
    for (int tries = 0; tries < 4 && total < (int)cap - 1; tries++) {
        int resid = 0;
        const int want = (int)cap - 1 - total;
        const int err = vn_rdwr(UIO_READ, vp, buf + total, want, total,
                                UIO_SYSSPACE, IO_NODELOCKED,
                                vfs_context_ucred(ctx), &resid,
                                vfs_context_proc(ctx));
        if (err != 0)
            break;
        const int got = want - resid;
        if (got <= 0)
            break;
        total += got;
    }
    vnode_close(vp, FREAD, ctx);
    buf[total] = '\0';
    return total > 0;
}

/*
 * key=<decimal> lookup in the tune buffer. '#' starts a comment, a line without
 * the key's '=' is skipped, and a missing key returns dflt so a partial file
 * only changes what it actually names.
 */
static UInt32
mwTuneValue(const char *buf, const char *key, UInt32 dflt)
{
    if (buf == NULL || key == NULL)
        return dflt;
    const UInt32 keyLen = (UInt32)strlen(key);
    const char *p = buf;
    for (UInt32 lines = 0; lines < 64 && *p != '\0'; lines++) {
        while (*p == ' ' || *p == '\t' || *p == '\r')
            p++;
        if (*p == '\0')
            break;
        const char *eol = p;
        while (*eol != '\0' && *eol != '\n')
            eol++;
        if (*p != '#' && (UInt32)(eol - p) > keyLen + 1 &&
            strncmp(p, key, keyLen) == 0 && p[keyLen] == '=') {
            const char *q = p + keyLen + 1;

            bool hex = false;
            if (q + 1 < eol && q[0] == '0' && (q[1] == 'x' || q[1] == 'X')) {
                hex = true;
                q += 2;
            }
            UInt32 v = 0;
            bool any = false;
            for (; q < eol; q++) {
                UInt32 d;
                if (*q >= '0' && *q <= '9')
                    d = (UInt32)(*q - '0');
                else if (hex && *q >= 'a' && *q <= 'f')
                    d = (UInt32)(*q - 'a' + 10);
                else if (hex && *q >= 'A' && *q <= 'F')
                    d = (UInt32)(*q - 'A' + 10);
                else
                    break;
                v = hex ? (v << 4) | d : v * 10u + d;
                any = true;
            }
            return any ? v : dflt;
        }
        p = (*eol == '\n') ? eol + 1 : eol;
    }
    return dflt;
}

void
Marvell8897::mwReReadBootArgs()
{
    UInt32 batch = 1, ps = 1, chan = 1, evtbd = MW8897_MAX_EVT_BD_HW, d36 = 0;

    UInt32 restart = 0;   /* mw8897.restart=1 opts in */

    UInt32 resetMode = 1;

    UInt32 fwShutdown = 2;

    UInt32 pmcsrForce = 0;

    UInt32 htSelf = 1;
    /*
     * 11n enablement. `mw8897.ht_cfg=0` skips HostCmd 0x00CD and
     * `mw8897.wmm=0` drops the WMM IE from the association request, so one
     * binary can A/B the pair by boot-arg alone.
     */
    UInt32 htCfg = 1, wmm = 1;

    UInt32 vht = 0;

    // Separate overrides keep the 8897 firmware fallback available.
    UInt32 txBa = 2, txAmsdu = 2;

    UInt32 rxba = 0;
    // Local macOS scheduler setting from perf29: three 300 us waits
    // approximate one busy tick. This is not a firmware timeout.
    UInt32 rxAmsdu = 1, rxPulseUs = 300;

    UInt32 reorMs = 0;

    UInt32 rxauto = 0;

    UInt32 frzprobe = 0;

    UInt32 fwdump = 0, fwdumptest = 0;
    /*
     * memprobe=1 enables the HostCmd 0x0086 read at a declared data-path loss;
     * memprobetest=<ms> runs the same probe once on a healthy chip so the
     * plumbing (and the address table's expected values) is proven before it is
     * needed on a wedged one. Both off by default: the probe sends commands,
     * and it only makes sense because someone wants to look.
     */
    UInt32 memProbe = 0, memProbeTest = 0;

    UInt32 memScan = 0, memScanPeriod = 300000, memScanCapture = 15000;
    UInt32 memScanDump = 4, memScanStable = 2;

    UInt32 memScanBase = MW_MEMSCAN_BASE;

    UInt32 memScanWindow = 0, memScanGap = 0;
    /* memscan_words: words per pass (default the whole 64 KB window). */
    UInt32 memScanWords = MW_MEMSCAN_CHUNKS * MW_MEMSCAN_CHUNK_WORDS;

    UInt32 ptrFlush = 1, aspmSurvey = 1, aspmFix = 0;   /* aspm_fix default OFF: see mwAspmQuiesce */
    /* aspm_parent=1: E4, clear L1.1|L1.2 only on the immediate parent. */
    UInt32 aspmParent = 0;

    UInt32 railTest = 0;
    /* Test-only ACPI D3cold request (mwifiex quirk equivalent). */
    UInt32 d3cold = 0;
    /* PCIe FLR reset method / one-shot post-boot test. */
    UInt32 flr = 0, flrTest = 0;

    UInt32 frzstall = 0;

    UInt32 fastJoin = 1, dwellMs = 0;
    // Preserve rssi_ms as the station query interval. Zero disables polling.
    UInt32 rssiMs = 2000, scanRefresh = 1;
    /*
     * Connected (0x0107) scan: on by default. scan_ext=0 reverts this boot to
     * the old stand-down-while-associated behaviour; scan_gap_ms is the minimum
     * gap between two connected sweeps (airportd polls scans, and a sweep must
     * not turn into back-to-back off-channel time while traffic flows).
     */
    UInt32 scanExt = 2, scanGapMs = 2000, scanChunk = 38, apDump = 0;   /* 2 = BG_SCAN (default) */
    UInt32 scanBgInterval = 1000;  /* on-demand refresh: 1 s period is accepted by this fw */

    UInt32 hs = 0, hsSuspend = 0, autoDs = 0, psMode = 0, uapsd = 0;
    PE_parse_boot_argn("mw8897.re_batch", &batch, sizeof(batch));
    PE_parse_boot_argn("mw8897.re_psmode", &ps, sizeof(ps));
    PE_parse_boot_argn("mw8897.re_chanregion", &chan, sizeof(chan));
    PE_parse_boot_argn("mw8897.re_evtbd", &evtbd, sizeof(evtbd));
    PE_parse_boot_argn("mw8897.re_desc36", &d36, sizeof(d36));
    PE_parse_boot_argn("mw8897.ht_self", &htSelf, sizeof(htSelf));
    PE_parse_boot_argn("mw8897.ht_cfg", &htCfg, sizeof(htCfg));
    PE_parse_boot_argn("mw8897.wmm", &wmm, sizeof(wmm));
    PE_parse_boot_argn("mw8897.vht", &vht, sizeof(vht));
    PE_parse_boot_argn("mw8897.tx_ba", &txBa, sizeof(txBa));
    PE_parse_boot_argn("mw8897.rxba", &rxba, sizeof(rxba));
    /* Parsed here, before the tune block, because the tune file wins. */
    PE_parse_boot_argn("mw8897.resetmode", &resetMode, sizeof(resetMode));
    PE_parse_boot_argn("mw8897.fwshutdown", &fwShutdown, sizeof(fwShutdown));

    PE_parse_boot_argn("mw8897.restart", &restart, sizeof(restart));
    PE_parse_boot_argn("mw8897.pmcsrforce", &pmcsrForce, sizeof(pmcsrForce));
    /* Parsed before the tune block, so a tune-file key still wins. */
    PE_parse_boot_argn("mw8897.memscan", &memScan, sizeof(memScan));
    PE_parse_boot_argn("mw8897.memscan_period", &memScanPeriod,
                       sizeof(memScanPeriod));
    PE_parse_boot_argn("mw8897.memscan_capture", &memScanCapture,
                       sizeof(memScanCapture));
    PE_parse_boot_argn("mw8897.memscan_dump", &memScanDump, sizeof(memScanDump));
    PE_parse_boot_argn("mw8897.memscan_stable", &memScanStable,
                       sizeof(memScanStable));
    PE_parse_boot_argn("mw8897.memscan_base", &memScanBase, sizeof(memScanBase));
    PE_parse_boot_argn("mw8897.memscan_window", &memScanWindow,
                       sizeof(memScanWindow));
    PE_parse_boot_argn("mw8897.memscan_gap", &memScanGap, sizeof(memScanGap));
    PE_parse_boot_argn("mw8897.memscan_words", &memScanWords,
                       sizeof(memScanWords));
    PE_parse_boot_argn("mw8897.ptrflush", &ptrFlush, sizeof(ptrFlush));
    PE_parse_boot_argn("mw8897.aspm_fix", &aspmFix, sizeof(aspmFix));
    PE_parse_boot_argn("mw8897.aspm_parent", &aspmParent, sizeof(aspmParent));
    PE_parse_boot_argn("mw8897.rail_test", &railTest, sizeof(railTest));
    PE_parse_boot_argn("mw8897.d3cold", &d3cold, sizeof(d3cold));
    PE_parse_boot_argn("mw8897.flr", &flr, sizeof(flr));
    PE_parse_boot_argn("mw8897.flr_test", &flrTest, sizeof(flrTest));
    PE_parse_boot_argn("mw8897.hs", &hs, sizeof(hs));
    PE_parse_boot_argn("mw8897.hs_suspend", &hsSuspend, sizeof(hsSuspend));
    PE_parse_boot_argn("mw8897.auto_ds", &autoDs, sizeof(autoDs));
    PE_parse_boot_argn("mw8897.ps_mode", &psMode, sizeof(psMode));
    PE_parse_boot_argn("mw8897.uapsd", &uapsd, sizeof(uapsd));
    PE_parse_boot_argn("mw8897.aspmsurvey", &aspmSurvey, sizeof(aspmSurvey));

    char tune[1024];
    fSoftc.tuneFileSeen = mwTuneRead(tune, sizeof(tune));
    if (fSoftc.tuneFileSeen) {
        rxba     = mwTuneValue(tune, "rxba", rxba);
        rxAmsdu  = mwTuneValue(tune, "rx_amsdu", rxAmsdu);
        rxPulseUs = mwTuneValue(tune, "rx_pulse_us", rxPulseUs);
        reorMs   = mwTuneValue(tune, "reor_ms", reorMs);
        rxauto   = mwTuneValue(tune, "rxauto", rxauto);
        frzprobe = mwTuneValue(tune, "frzprobe", frzprobe);

        htCfg    = mwTuneValue(tune, "ht_cfg", htCfg);
        wmm      = mwTuneValue(tune, "wmm", wmm);
        htSelf   = mwTuneValue(tune, "ht_self", htSelf);
        vht      = mwTuneValue(tune, "vht", vht);
        txBa     = mwTuneValue(tune, "tx_ba", txBa);
        txAmsdu  = mwTuneValue(tune, "tx_amsdu", txAmsdu);
        fastJoin = mwTuneValue(tune, "fast_join", fastJoin);
        /* Firmware dump: bytes to pull on a declared data-path loss, and an
         * optional one-shot run on a healthy chip to prove the plumbing. */
        fwdump    = mwTuneValue(tune, "fwdump", fwdump);
        fwdumptest = mwTuneValue(tune, "fwdumptest", fwdumptest);
        frzstall  = mwTuneValue(tune, "frzstall", frzstall);
        /* Recovery method for a wedged RX: see mwRadioRestart / mwPmCycle. */
        resetMode = mwTuneValue(tune, "resetmode", resetMode);
        /* Orderly firmware stop before that reset: see mwFwShutdown. */
        fwShutdown = mwTuneValue(tune, "fwshutdown", fwShutdown);
        /* Automatic recovery ladder: see mwRadioRestart. */
        restart = mwTuneValue(tune, "restart", restart);
        pmcsrForce = mwTuneValue(tune, "pmcsrforce", pmcsrForce);
        /* HostCmd 0x0086 firmware-memory probe: see mwMemProbe. */
        memProbe     = mwTuneValue(tune, "memprobe", memProbe);
        memProbeTest = mwTuneValue(tune, "memprobetest", memProbeTest);
        /* Chunked ITCM scan: see mwMemScanTick. */
        memScan        = mwTuneValue(tune, "memscan", memScan);
        memScanPeriod  = mwTuneValue(tune, "memscan_period", memScanPeriod);
        memScanCapture = mwTuneValue(tune, "memscan_capture", memScanCapture);
        memScanDump    = mwTuneValue(tune, "memscan_dump", memScanDump);
        memScanStable  = mwTuneValue(tune, "memscan_stable", memScanStable);
        memScanBase    = mwTuneValue(tune, "memscan_base", memScanBase);
        memScanWindow  = mwTuneValue(tune, "memscan_window", memScanWindow);
        memScanGap     = mwTuneValue(tune, "memscan_gap", memScanGap);
        memScanWords   = mwTuneValue(tune, "memscan_words", memScanWords);
        ptrFlush       = mwTuneValue(tune, "ptrflush", ptrFlush);
        aspmSurvey     = mwTuneValue(tune, "aspmsurvey", aspmSurvey);
        aspmFix        = mwTuneValue(tune, "aspm_fix", aspmFix);
        aspmParent     = mwTuneValue(tune, "aspm_parent", aspmParent);
        railTest       = mwTuneValue(tune, "rail_test", railTest);
        d3cold         = mwTuneValue(tune, "d3cold", d3cold);
        flr            = mwTuneValue(tune, "flr", flr);
        flrTest        = mwTuneValue(tune, "flr_test", flrTest);
        /* RX-stall discriminator: see the declarations above. */
        rssiMs      = mwTuneValue(tune, "rssi_ms", rssiMs);
        scanRefresh = mwTuneValue(tune, "scan_refresh", scanRefresh);
        scanExt     = mwTuneValue(tune, "scan_ext", scanExt);
        scanGapMs   = mwTuneValue(tune, "scan_gap_ms", scanGapMs);
        scanChunk   = mwTuneValue(tune, "scan_chunk", scanChunk);
        apDump      = mwTuneValue(tune, "apdump", apDump);
        scanBgInterval = mwTuneValue(tune, "scan_bg_interval", scanBgInterval);
        /* P7: every feature has its own key and stays off unless asked for. */
        hs          = mwTuneValue(tune, "hs", hs);
        hsSuspend   = mwTuneValue(tune, "hs_suspend", hsSuspend);
        autoDs      = mwTuneValue(tune, "auto_ds", autoDs);
        psMode      = mwTuneValue(tune, "ps_mode", psMode);
        uapsd       = mwTuneValue(tune, "uapsd", uapsd);
    }
    PE_parse_boot_argn("mw8897.fast_join", &fastJoin, sizeof(fastJoin));
    PE_parse_boot_argn("mw8897.scan_dwell", &dwellMs, sizeof(dwellMs));
    /* Parsed before the tune block: the tune file wins, as everywhere else. */
    PE_parse_boot_argn("mw8897.rssi_ms", &rssiMs, sizeof(rssiMs));
    PE_parse_boot_argn("mw8897.scan_refresh", &scanRefresh, sizeof(scanRefresh));

    fSoftc.htSelfIe    = (htSelf != 0);
    fSoftc.htCfg       = (htCfg != 0);
    fSoftc.wmmIe       = (wmm != 0);
    fSoftc.vhtOn       = (vht != 0);
    fSoftc.txBaOn = txBa == 1 || (txBa == 2 && rxba == 1);
    fSoftc.txAmsduOn = txAmsdu == 1 || (txAmsdu == 2 && rxba == 1);
    fSoftc.rxAmsduOn   = rxAmsdu != 0;
    fSoftc.rxPulseUs = rxPulseUs >= 200 && rxPulseUs <= 500 ? rxPulseUs : 0;
    fSoftc.rxbaMode    = (UInt8)(rxba <= 2 ? rxba : 2);
    fSoftc.rxReorTimeoutMs = (reorMs >= 5u && reorMs <= 5000u) ? reorMs : 0;
    fSoftc.rxAuto      = (rxauto != 0);
    /* Probe window: 200 ms .. 30 min. Outside that range the value is a typo. */
    fSoftc.frzProbeMs  = (frzprobe >= 200u && frzprobe <= 1800000u) ? frzprobe : 0;
    /* Dump budget: 1 KB .. 64 KB (the static buffer's ceiling). */
    fSoftc.fwDumpBudget = (fwdump >= 1024u && fwdump <= MW8897_FW_DUMP_CAP)
                          ? fwdump : 0;
    fSoftc.fwDumpTestMs = (fwdumptest >= 1000u && fwdumptest <= 1800000u)
                          ? fwdumptest : 0;
    fSoftc.frzStallSec = (frzstall >= 10u && frzstall <= 1800u) ? frzstall : 0;
    fSoftc.memProbeOn = (memProbe != 0);
    fSoftc.memProbeTestMs = (memProbeTest >= 1000u && memProbeTest <= 1800000u)
                            ? memProbeTest : 0;
    /*
     * Chunked ITCM scan. 10 s .. 1 h between passes; a capture pass is capped
     * at 60 s because it runs before the link rebuild; memscan_dump is capped
     * at the 8 slots the log path uses; a chunk is a candidate once it has
     * been unchanged for memscan_stable passes (2 = unchanged in three).
     */
    fSoftc.memScanOn = (memScan != 0);
    fSoftc.memScanPeriodMs =
        (memScanPeriod >= 10000u && memScanPeriod <= 3600000u)
        ? memScanPeriod : 300000u;
    fSoftc.memScanCaptureMs =
        (memScanCapture >= 1000u && memScanCapture <= 60000u)
        ? memScanCapture : 15000u;
    fSoftc.memScanDump = (memScanDump >= 1u && memScanDump <= 8u)
                         ? memScanDump : 4u;
    fSoftc.memScanStableMin = (memScanStable >= 1u && memScanStable <= 16u)
                              ? memScanStable : 2u;
    /* 64 KB window: the base must be word aligned and leave room for it. */
    fSoftc.memScanBase = ((memScanBase & 3u) == 0 && memScanBase <= 0xFFFE0000u)
                         ? memScanBase : MW_MEMSCAN_BASE;
    fSoftc.memScanBaseBad = 0;
    /*
     * 0 = no windowing (one continuous pass). Otherwise a multiple of the
     * 64-word chunk, at most the whole 64 KB window.
     */
    fSoftc.memScanWindow = (memScanWindow >= MW_MEMSCAN_CHUNK_WORDS &&
                            memScanWindow <= MW_MEMSCAN_CHUNKS *
                                             MW_MEMSCAN_CHUNK_WORDS &&
                            (memScanWindow % MW_MEMSCAN_CHUNK_WORDS) == 0)
                           ? memScanWindow : 0;
    fSoftc.memScanGapMs = (memScanGap <= 10000u) ? memScanGap : 0;
    fSoftc.memScanPauseUntil = 0;
    fSoftc.memScanPassFails = 0;

    fSoftc.memScanChunks =
        (memScanWords >= MW_MEMSCAN_CHUNK_WORDS &&
         memScanWords <= MW_MEMSCAN_CHUNKS * MW_MEMSCAN_CHUNK_WORDS &&
         (memScanWords % MW_MEMSCAN_CHUNK_WORDS) == 0)
        ? (memScanWords / MW_MEMSCAN_CHUNK_WORDS)
        : MW_MEMSCAN_CHUNKS;
    fSoftc.memScanChunk = 0;
    fSoftc.memScanPass = 0;
    fSoftc.memScanLogged = 0;
    fSoftc.memScanStartMs = 0;
    fSoftc.memScanNextMs = 0;          /* first pass starts once the link is idle */
    fSoftc.memScanCandChunk = 0xFFFFFFFFu;
    fSoftc.memScanPubPass = 0;
    fSoftc.ptrFlush = (ptrFlush != 0);
    fSoftc.aspmSurveyOff = (aspmSurvey == 0) ? 1u : 0u;
    fSoftc.aspmFix = (aspmFix != 0);
    fSoftc.aspmParentOnly = (aspmParent != 0);
    fSoftc.aspmParentFixed = 0;
    fSoftc.railTest = (railTest != 0);
    fSoftc.d3coldTest = (d3cold != 0);
    fSoftc.flr = (flr != 0);
    fSoftc.flrTest = (flrTest != 0);
    fSoftc.aspmL1ssCap = 0xFFFFFFFFu;
    fSoftc.aspmL1ssCtl = 0xFFFFFFFFu;
    fSoftc.aspmParentL1ssCtl = 0xFFFFFFFFu;
    fSoftc.fastJoin    = (fastJoin != 0);
    fSoftc.scanDwellMs = (dwellMs >= 30 && dwellMs <= 500) ? dwellMs : 0;
    fSoftc.linkPeriodMs   = (rssiMs <= 3600000u) ? rssiMs : 2000u;
    fSoftc.linkLastMs     = 0;
    fSoftc.scanRefreshOff = (scanRefresh == 0) ? 1u : 0u;
    fSoftc.apDump         = (apDump != 0) ? 1u : 0u;
    fSoftc.extScanOn      = (scanExt != 0) ? 1u : 0u;
    fSoftc.extScanBg      = (scanExt == 2u) ? 1u : 0u;
    fSoftc.extScanGapMs   = (scanGapMs <= 60000u) ? scanGapMs : 2000u;
    // Coalesce repeated UI starts into one scheduled cycle (cfg80211.c).
    if (fSoftc.extScanBg && fSoftc.extScanGapMs < MwScheduledMinMs)
        fSoftc.extScanGapMs = MwScheduledMinMs;
    fSoftc.extScanChunk   = (scanChunk >= 1u && scanChunk <= 38u) ? scanChunk : 38u;
    fSoftc.bgScanIntervalMs = (scanBgInterval >= 1000u && scanBgInterval <= 60000u) ? scanBgInterval : 15000u;
    /*
     * P7: these keys only arm the feature. Nothing is sent from here; the
     * association / service paths below act on the flags, so a boot with all
     * five zero never reaches the new command builders.
     */
    fSoftc.hsOn        = (hs != 0) ? 1u : 0u;
    fSoftc.hsSuspendOn = (hsSuspend != 0) ? 1u : 0u;
    fSoftc.autoDsOn    = (autoDs != 0) ? 1u : 0u;
    fSoftc.psModeOn    = (psMode != 0) ? 1u : 0u;
    fSoftc.uapsdOn     = (uapsd != 0) ? 1u : 0u;
    fSoftc.psState     = MW_PS_AWAKE;
    fSoftc.psModeApplied = 0;
    fSoftc.reBatch      = (batch != 0);
    fSoftc.rePsMode     = fSoftc.reBatch && (ps != 0);
    fSoftc.reChanRegion = fSoftc.reBatch && (chan != 0);
    fSoftc.reDesc36     = fSoftc.reBatch && (d36 != 0);
    fSoftc.restartEnabled = restart != 0;

    fSoftc.resetMode = (UInt8)((resetMode >= 1 && resetMode <= 4) ? resetMode : 1);
    /*
     * fwshutdown: 0/1 are explicit; unset (2) follows the reset method. Judge
     * the validated mode, so `resetmode=99` silently falls back to the ladder
     * and takes the shutdown with it.
     */
    if (fwShutdown > 1)
        fwShutdown = (fSoftc.resetMode == 3 || fSoftc.resetMode == 4) ? 1 : 0;
    fSoftc.fwShutdownOn = (UInt8)((fwShutdown == 1) ? 1 : 0);
    fSoftc.pmcsrForce   = (UInt8)((pmcsrForce == 1) ? 1 : 0);
    fSoftc.resetFails = 0;

    UInt32 n = evtbd;
    if (!fSoftc.reBatch || n < MW8897_MAX_EVT_BD)
        n = MW8897_MAX_EVT_BD;
    if (n > MW8897_MAX_EVT_BD_HW)
        n = MW8897_MAX_EVT_BD_HW;
    fSoftc.evtBdCount = n;

    MWLOG("re: batch=%d ps=%d chanregion=%d evtbd=%u desc36=%d ht_self=%d "
          "ht_cfg=%d wmm=%d fast_join=%d dwell=%u rxba=%u rxauto=%d frzprobe=%u "
          "tune=%d fwdump=%u fwdumptest=%u frzstall=%u resetmode=%u fwshutdown=%d "
          "memprobe=%d restart=%d pmcsrforce=%d rssi_ms=%u scan_refresh=%d "
          "memscan=%d memscan_period=%u memscan_capture=%u memscan_dump=%u "
          "memscan_stable=%u memscan_base=0x%08x memscan_window=%u "
          "memscan_gap=%u memscan_words=%u ptrflush=%d aspmsurvey=%d "
          "hs=%d hs_suspend=%d auto_ds=%d ps_mode=%d uapsd=%d aspm_parent=%d",
          /* The values below are AFTER the tune-file overrides, so this line is
           * the record of what the boot actually ran with. */
          (int)fSoftc.reBatch, (int)fSoftc.rePsMode, (int)fSoftc.reChanRegion,
          n, (int)fSoftc.reDesc36, (int)fSoftc.htSelfIe,
          (int)fSoftc.htCfg, (int)fSoftc.wmmIe, (int)fSoftc.fastJoin,
          (unsigned)(fSoftc.scanDwellMs ? fSoftc.scanDwellMs : 60),
          (unsigned)fSoftc.rxbaMode, (int)fSoftc.rxAuto,
          (unsigned)fSoftc.frzProbeMs, (int)fSoftc.tuneFileSeen,
          (unsigned)fSoftc.fwDumpBudget, (unsigned)fSoftc.fwDumpTestMs,
          (unsigned)fSoftc.frzStallSec, (unsigned)fSoftc.resetMode,
          (int)fSoftc.fwShutdownOn, (int)fSoftc.memProbeOn,
          (int)fSoftc.restartEnabled, (int)fSoftc.pmcsrForce,
          (unsigned)fSoftc.linkPeriodMs, (int)(fSoftc.scanRefreshOff == 0),
          (int)fSoftc.memScanOn, (unsigned)fSoftc.memScanPeriodMs,
          (unsigned)fSoftc.memScanCaptureMs, (unsigned)fSoftc.memScanDump,
          (unsigned)fSoftc.memScanStableMin, fSoftc.memScanBase,
          (unsigned)fSoftc.memScanWindow, (unsigned)fSoftc.memScanGapMs,
          (unsigned)(fSoftc.memScanChunks * MW_MEMSCAN_CHUNK_WORDS),
          (int)fSoftc.ptrFlush,
          (int)(fSoftc.aspmSurveyOff == 0),
          (int)fSoftc.hsOn, (int)fSoftc.hsSuspendOn,
          (int)fSoftc.autoDsOn, (int)fSoftc.psModeOn, (int)fSoftc.uapsdOn,
          (int)fSoftc.aspmParentOnly);
}
