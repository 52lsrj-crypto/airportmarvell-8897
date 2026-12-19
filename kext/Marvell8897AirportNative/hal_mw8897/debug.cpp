// SPDX-License-Identifier: GPL-2.0-only
// macOS diagnostics and capture support copyright (c) 2026 Xiufeng-dev

#include "Internal.hpp"

/*
 * Pointer history, sampled by the service loop. Cheap on purpose: everything it
 * needs is already in the softc except the two chip pointers, which the loop has
 * just read.
 */
void
Marvell8897::mwFreezeSample()
{
    const UInt32 i = freeze.histIdx & (MW_FRZ_HIST - 1);
    UInt32 flags = 0;
    if (fSoftc.cmdInFlight)      flags |= 1u;
    if (fSoftc.radioDegraded)    flags |= 2u;
    if (fSoftc.assocAid != 0)    flags |= 4u;
    if (fSoftc.linkLostPending)  flags |= 8u;

    freeze.hist[i][0] = (UInt32)(mwAbsMs() & 0xFFFFFFFFu);
    freeze.hist[i][1] = fSoftc.rxWr;
    freeze.hist[i][2] = fSoftc.rxRd;
    freeze.hist[i][3] = fSoftc.txWr;
    freeze.hist[i][4] = fSoftc.txRd;
    freeze.hist[i][5] = fSoftc.txSent;
    freeze.hist[i][6] = fSoftc.rxFrames;
    freeze.hist[i][7] = flags;
    freeze.histIdx = (i + 1);
    if (freeze.histN < MW_FRZ_HIST)
        freeze.histN++;
}

void
Marvell8897::mwFreezeCapture(const char *reason)
{
    static const UInt32 kRegs[] = {
        MW8897_SCRATCH_0, MW8897_SCRATCH_1, MW8897_SCRATCH_2, MW8897_SCRATCH_3,
        MW8897_CPU_INT_EVENT, MW8897_CPU_INT_STATUS,
        MW8897_HOST_INT_STATUS, MW8897_HOST_INT_MASK,
        MW8897_HOST_INT_STATUS_MASK,
        MW8897_RX_WR_PTR, MW8897_TX_RX_PTR,
        MW8897_SCRATCH_4,         /* 0xCD0 cmd/rsp address lo              */
        MW8897_SCRATCH_4 + 0x04,  /* 0xCD4                                 */
        MW8897_SCRATCH_4 + 0x08,  /* 0xCD8                                 */
        MW8897_SCRATCH_4 + 0x0C,  /* 0xCDC                                 */
        MW8897_SCRATCH_4 + 0x10,  /* 0xCE0                                 */
        MW8897_SCRATCH_4 + 0x14,  /* 0xCE4                                 */
        MW8897_SCRATCH_10,        /* 0xCE8 host event read pointer         */
        MW8897_SCRATCH_11,        /* 0xCEC firmware event write pointer    */
        MW8897_SCRATCH_12,        /* 0xCF0 driver-ready                    */
        MW8897_SCRATCH_12 + 0x08, /* 0xCF8                                 */
        MW8897_SCRATCH_15,        /* 0xCFC                                 */
        MW8897_SCRATCH_3          /* repeated on purpose: last in the dump */
    };

    if (freeze.seq >= 8)      /* bounded per boot: 8 freezes is already a lot */
        return;

    freeze.ms = mwAbsMs();
    freeze.regN = 0;
    for (unsigned i = 0; i < sizeof(kRegs) / sizeof(kRegs[0]) && i < MW_FRZ_REGS; i++) {
        freeze.regAddr[i] = kRegs[i];
        freeze.regVal[i]  = hwRead(kRegs[i]);
        freeze.regN++;
    }
    /*
     * Reason string, copied by hand: this path runs from the watchdog and must
     * not depend on printf formatting or allocate.
     */
    unsigned n = 0;
    if (reason != NULL) {
        while (reason[n] != '\0' && n + 1 < sizeof(freeze.reason)) {
            freeze.reason[n] = reason[n];
            n++;
        }
    }
    freeze.reason[n] = '\0';
    freeze.evtN = (freeze.evtN > MW_FRZ_EVT) ? MW_FRZ_EVT : freeze.evtN;
    __sync_synchronize();
    freeze.seq = freeze.seq + 1;
    MWLOG("freeze: snapshot #%u captured (%s, rxWr=0x%x txWr=0x%x rxFrames=%u txSent=%u)",
          (unsigned)freeze.seq, freeze.reason, fSoftc.rxWr, fSoftc.txWr,
          (unsigned)fSoftc.rxFrames, (unsigned)fSoftc.txSent);
    mwTrace("freeze snapshot");

    mwMemProbe(reason != NULL ? reason : "freeze");

    /*
     * Link power state at the moment of the capture: read-only config space,
     * and the one measurement that says whether ASPM L1/L1.x was in play.
     */
    mwAspmSurvey(reason != NULL ? reason : "freeze");

    /*
     * Chunked ITCM scan first (memscan=1): it asks the command CPU which words
     * changed, which is the one question the 0xCF4 dump cannot answer once the
     * firmware stops serving it. Read-only, bounded by memscan_capture ms.
     */
    mwMemScanCapture(reason != NULL ? reason : "freeze");

    /*
     * Firmware memory dump, last in the capture and before any rebuild: this is
     * the only moment when the chip still holds the state that killed it. Off
     * unless the tune file set fwdump=<bytes>, and bounded inside.
     */
    mwFwDumpCapture(reason != NULL ? reason : "freeze");
}

UInt32
Marvell8897::mwFwDumpRdwr(UInt8 doneFlag)
{
    if (hwRead(MW8897_SCRATCH_3) != MW8897_FW_READY)
        return 0;
    hwWrite(MW8897_FW_DUMP_CTRL, MW8897_FW_DUMP_HOST_READY);

    for (UInt32 tries = 0; tries < MW8897_FW_DUMP_POLL; tries++) {
        UInt8 ctrl = 0;
        if (!hwReadByte(MW8897_FW_DUMP_CTRL, &ctrl))
            return 0;
        if (ctrl == MW8897_FW_DUMP_DONE)
            return 1;
        if (doneFlag != 0 && ctrl == doneFlag)
            return 2;
        /*
         * mwifiex re-writes 0xEE whenever the firmware replaced the value with
         * something else (it consumed the previous handshake).
         */
        if (ctrl != MW8897_FW_DUMP_HOST_READY)
            hwWrite(MW8897_FW_DUMP_CTRL, MW8897_FW_DUMP_HOST_READY);
        IODelay(150);           /* mwifiex usleep_range(100, 200) */
    }
    return 0;
}

void
Marvell8897::mwFwDumpCapture(const char *why)
{
    fSoftc.fwDumpBytes = 0;
    fSoftc.fwDumpRegions = 0;
    fSoftc.fwDumpStatus = 0;
    fSoftc.fwdDumpCount = 0;
    for (UInt32 i = 0; i < 16; i++)
        fSoftc.fwdDumpSize[i] = 0;

    if (fSoftc.fwDumpBudget == 0 || fSoftc.fwDumpBudget > MW8897_FW_DUMP_CAP)
        return;

    const UInt64 t0 = mwAbsMs();
    UInt32 st = mwFwDumpRdwr(0);
    if (st != 1) {
        fSoftc.fwDumpStatus = 2;
        MWLOG("fwdump: firmware did not enter dump mode (%s)", why);
        mwTrace("fwdump fail");
        fSoftc.fwDumpSeq++;
        return;
    }

    UInt8 nreg = 0;
    if (!hwReadByte(MW8897_FW_DUMP_START, &nreg)) {
        fSoftc.fwDumpStatus = 2;
        fSoftc.fwDumpSeq++;
        return;
    }
    /* mwifiex: a count of 0 means one W8997-style single region. */
    const UInt32 regions = (nreg == 0) ? 1u : (UInt32)nreg;
    fSoftc.fwDumpRegions = regions;
    fSoftc.fwdDumpCount = nreg;      /* as returned, before the 0-means-1 rule */

    bool stopped = false;
    for (UInt32 idx = 0; idx < regions && !stopped; idx++) {
        UInt32 size = MW8897_FW_DUMP_MAX_MEMSIZE;
        if (nreg != 0) {
            if (mwFwDumpRdwr(0) != 1) {
                stopped = true;
                break;
            }
            size = 0;
            for (UInt32 i = 0; i < 4; i++) {
                UInt8 b = 0;
                if (!hwReadByte(MW8897_FW_DUMP_START + i, &b)) {
                    size = 0;
                    break;
                }
                size |= (UInt32)b << (i * 8);
            }
        }
        if (idx < 16)
            fSoftc.fwdDumpSize[idx] = size;
        if (size == 0) {
            /* "Firmware dump Finished!" - the documented end marker. */
            hwWrite(MW8897_FW_DUMP_CTRL, MW8897_FW_DUMP_READ_DONE);
            break;
        }

        const UInt8 done = (UInt8)(MW8897_FW_DUMP_DONE_BASE + idx);
        for (UInt32 round = 0; round < MW8897_FW_DUMP_ROUNDS; round++) {
            st = mwFwDumpRdwr(done);
            if (st == 0) {
                stopped = true;
                break;
            }
            for (UInt32 off = MW8897_FW_DUMP_START;
                 off <= MW8897_FW_DUMP_END; off++) {
                UInt8 b = 0;
                if (!hwReadByte(off, &b)) {
                    stopped = true;
                    break;
                }
                if (fSoftc.fwDumpBytes < fSoftc.fwDumpBudget &&
                    fSoftc.fwDumpBytes < MW8897_FW_DUMP_CAP)
                    dumpBytes[fSoftc.fwDumpBytes++] = b;
            }
            if (st == 2)                  /* region complete */
                break;
            if (fSoftc.fwDumpBytes >= fSoftc.fwDumpBudget) {
                stopped = true;           /* byte budget reached */
                break;
            }
            if ((mwAbsMs() - t0) >= MW8897_FW_DUMP_MS) {
                stopped = true;           /* wall-clock budget reached */
                break;
            }
        }
        if (stopped)
            break;
    }

    fSoftc.fwDumpStatus = (fSoftc.fwDumpBytes > 0) ? 1 : 2;
    fSoftc.fwDumpSeq++;
    MWLOG("fwdump: %u bytes from %u region(s), status=%u%s (%s)",
          (unsigned)fSoftc.fwDumpBytes, (unsigned)regions,
          (unsigned)fSoftc.fwDumpStatus, stopped ? ", truncated" : "", why);
    mwTrace("fwdump captured");
}

static const UInt32 kMwMemProbeAddr[16] = {
    0x00000, 0x00004,   /* 0xE59FF01C 0xE59FF01C  vector table (1c f0 9f e5) */
    0x00010, 0x00014,   /* 0xE59FF01C 0xE59FF01C                            */
    0x00030, 0x00034,   /* 0xFFD56CFC 0xFFD56D0C  relocated handler literals */
    0x01000, 0x02000,   /* 0x69DB6A5A 0x00000000                            */
    0x0239C, 0x04000,   /* 0x00000600 0x00800428                            */
    0x06000, 0x08000,   /* 0x000E8040 0x00000000                            */
    0x0C000, 0x0F000,   /* 0x06E80400 0x903636BF                            */
    0x0FFF0, 0x0FFFC    /* 0x07070707 0x00000000                            */
};

#define MW_MEMPROBE_WALL_MS   900u   /* whole probe (AGENTS rule 11)          */
#define MW_MEMPROBE_CMD_MS    150u   /* one MEM_ACCESS command                */
#define MW_MEMPROBE_MAX_FAIL  4u     /* stop before the channel looks dead    */

/*
 * One 0x0086 GET, counted nowhere: mwMemRead() wraps it for the 16-word probe
 * and the chunked scan counts its own reads, so the two instruments do not
 * pollute each other's counters in ioreg.
 */
bool
Marvell8897::mwMemReadEx(UInt32 addr, UInt32 *val)
{
    if (val != NULL)
        *val = 0xFFFFFFFFu;
    if (fSoftc.cmdDma == NULL || fSoftc.rspDma == NULL)
        return false;
    if (fSoftc.radioDegraded || fSoftc.cmdInFlight)
        return false;

    /* {u16 action, u16 reserved, u32 addr, u32 value} - fw.h:1910-1915 */
    UInt8 body[12];
    memset(body, 0, sizeof(body));
    *(UInt16 *)(body + 0) = 0;              /* HostCmd_ACT_GEN_GET (fw.h:455) */
    *(UInt32 *)(body + 4) = addr;
    *(UInt32 *)(body + 8) = 0;

    MwCmdReply resp;
    UInt16 size = 0, result = 0;
    if (!hwSendCommand(HOSTCMD_MEM_ACCESS, 0, sizeof(body), body,
                       MW_MEMPROBE_CMD_MS, resp, &size, &result))
        return false;
    if (resp.data() == NULL || size < sizeof(body) || result != 0)
        return false;
    if (val != NULL)
        *val = *(const UInt32 *)(resp.data() + 8);
    return true;
}

bool
Marvell8897::mwMemRead(UInt32 addr, UInt32 *val)
{
    if (mwMemReadEx(addr, val)) {
        fSoftc.memProbeOk++;
        return true;
    }
    fSoftc.memProbeFail++;
    return false;
}

void
Marvell8897::mwMemProbe(const char *why, bool force)
{
    if (!force && fSoftc.memProbeOn == 0)
        return;
    if (fSoftc.radioDegraded)
        return;

    const UInt64 t0 = mwAbsMs();
    fSoftc.memProbeSeq++;
    fSoftc.memProbeOk = 0;
    fSoftc.memProbeFail = 0;
    fSoftc.memProbeWhy = (why != NULL) ? why : "?";
    UInt32 n = 0;
    for (UInt32 i = 0; i < 16; i++) {
        if ((mwAbsMs() - t0) >= MW_MEMPROBE_WALL_MS)
            break;                          /* wall-clock budget, not a count */
        if (fSoftc.memProbeFail >= MW_MEMPROBE_MAX_FAIL)
            break;
        fSoftc.memAddr[i] = kMwMemProbeAddr[i];
        fSoftc.memVal[i] = 0xFFFFFFFFu;
        (void)mwMemRead(kMwMemProbeAddr[i], &fSoftc.memVal[i]);
        n++;
    }
    fSoftc.memProbeN = n;
    /*
     * One line with the first four words. Healthy, [0] must read 0xE59FF01C
     * (the ARM vector instruction 1c f0 9f e5): that single value proves the
     * command really reached firmware memory rather than echoing our buffer.
     */
    MWLOG("mem: probe #%u (%s) n=%u ok=%u fail=%u [0]=0x%08x [1]=0x%08x "
          "[2]=0x%08x [3]=0x%08x",
          (unsigned)fSoftc.memProbeSeq, fSoftc.memProbeWhy, (unsigned)n,
          (unsigned)fSoftc.memProbeOk, (unsigned)fSoftc.memProbeFail,
          fSoftc.memVal[0], fSoftc.memVal[1], fSoftc.memVal[2],
          fSoftc.memVal[3]);
    mwTrace("mem probe");
}

static inline UInt32
mwMemScanSeed(UInt32 chunk)
{
    return 0x811C9DC5u ^ chunk;
}

static inline UInt32
mwMemScanMix(UInt32 crc, UInt32 word)
{
    return (crc * 33u) ^ word;
}

/*
 * Read one chunk, compare it with the stored reference, log the word-level
 * difference and roll the reference forward.
 *
 * flags: 1 = may log the diff (up to memscan_dump chunks per pass), 2 = record
 * the first candidate's words for ioreg.
 * Return: 1 = complete, 0 = gave up (chip gate or repeated read failures),
 *        -1 = the caller's wall-clock budget ran out mid-chunk.
 */
int
Marvell8897::mwMemScanChunk(UInt32 chunk, UInt64 t0, UInt64 budgetMs,
                          UInt32 flags, UInt32 *diffWords)
{
    UInt32 cur[MW_MEMSCAN_CHUNK_WORDS];
    const UInt32 base = chunk * MW_MEMSCAN_CHUNK_WORDS;
    UInt32 crc = mwMemScanSeed(chunk);
    UInt32 fails = 0;
    UInt32 i = 0;

    if (diffWords != NULL)
        *diffWords = 0;
    while (i < MW_MEMSCAN_CHUNK_WORDS) {
        if (budgetMs != 0 && (mwAbsMs() - t0) >= budgetMs)
            return -1;
        if (fSoftc.cmdInFlight || fSoftc.radioDegraded)
            return 0;
        UInt32 val = 0;
        if (!mwMemReadEx(fSoftc.memScanBase + (base + i) * 4u, &val)) {

            fSoftc.memScanFail++;
            if (++fails >= MW_MEMSCAN_MAX_FAIL)
                return 0;
            IOSleep(1);
            /* Same word again: skipping it would look like a change. */
            continue;
        }
        fails = 0;
        fSoftc.memScanOk++;
        fSoftc.memScanWords++;
        cur[i] = val;
        crc = mwMemScanMix(crc, val);
        i++;
    }

    UInt32 diffs = 0;
    if (fSoftc.memScanPass != 0 && crc != fSoftc.memScanCrc[chunk]) {
        for (UInt32 k = 0; k < MW_MEMSCAN_CHUNK_WORDS; k++) {
            if (cur[k] != fSoftc.memScanRef[base + k])
                diffs++;
        }
    }
    if (diffWords != NULL)
        *diffWords = diffs;

    const UInt32 stable = fSoftc.memScanStable[chunk];
    const bool interesting = (stable >= fSoftc.memScanStableMin);
    if (diffs != 0) {
        /*
         * Recording (capture) is independent of the stability filter: an
         * unfiltered capture still has to publish something, otherwise a boot
         * with only one completed pass reports "cand=0" and the reader cannot
         * tell "nothing moved" from "nothing was compared". The most stable
         * changing chunk wins; the periodic pass never records (flags has no
         * bit 2).
         */
        if ((flags & 2u) != 0 &&
            (fSoftc.memScanCandChunk == 0xFFFFFFFFu ||
             stable > fSoftc.memScanCandStable)) {
            for (UInt32 k = 0; k < MW_MEMSCAN_CHUNK_WORDS; k++) {
                fSoftc.memScanCandBase[k] = fSoftc.memScanRef[base + k];
                fSoftc.memScanCandVal[k] = cur[k];
            }
            fSoftc.memScanCandChunk = chunk;
            fSoftc.memScanCandStable = stable;
        }
        /*
         * Logging stays filtered: printing the stack pages every pass is the
         * noise the stability counter exists to remove.
         */
        if ((flags & 1u) != 0 && interesting &&
            fSoftc.memScanLogged < fSoftc.memScanDump) {
            UInt32 shown = 0;
            fSoftc.memScanLogged++;
            MWLOG("memscan: chunk 0x%05x changed after %u stable passes "
                  "(diffs=%u of %u)",
                  (unsigned)(fSoftc.memScanBase + base * 4u),
                  (unsigned)stable, (unsigned)diffs,
                  (unsigned)MW_MEMSCAN_CHUNK_WORDS);
            for (UInt32 k = 0; k < MW_MEMSCAN_CHUNK_WORDS &&
                               shown < MW_MEMSCAN_LOG_WORDS; k++) {
                if (cur[k] == fSoftc.memScanRef[base + k])
                    continue;
                MWLOG("memscan:   0x%05x 0x%08x -> 0x%08x",
                      (unsigned)(fSoftc.memScanBase + (base + k) * 4u),
                      fSoftc.memScanRef[base + k], cur[k]);
                shown++;
            }
            if (diffs > shown)
                MWLOG("memscan:   ... %u more changed words in this chunk",
                      (unsigned)(diffs - shown));
        }
    }

    for (UInt32 k = 0; k < MW_MEMSCAN_CHUNK_WORDS; k++)
        fSoftc.memScanRef[base + k] = cur[k];
    fSoftc.memScanCrc[chunk] = crc;
    if (fSoftc.memScanPass == 0 || diffs != 0) {
        fSoftc.memScanStable[chunk] = 0;
    } else if (fSoftc.memScanStable[chunk] < 0xFFFFu) {
        fSoftc.memScanStable[chunk]++;
    }
    return 1;
}

/*
 * Paced pass: one chunk per service tick, and only while the link is quiet.
 *
 * The idle gate is the point. A chunk blocks this thread for the duration of 64
 * commands, and the RX drain shares this thread; gating on rxIdleTicks > 25
 * (~0.5 s without a frame) means a link that carries data is never slowed by
 * the instrument, while a link that has stopped delivering is exactly when it
 * runs. The scan pauses, it does not queue up: the next tick re-checks the gate.
 */
void
Marvell8897::mwMemScanTick()
{
    if (fSoftc.memScanOn == 0 || fSoftc.radioDegraded)
        return;
    if (fSoftc.memScanBaseBad != 0)
        return;                            /* window base unreadable */

    if ((fSoftc.memScanFail - fSoftc.memScanPassFails) >
        MW_MEMSCAN_PASS_FAIL_MAX) {
        fSoftc.memScanBaseBad = 1;
        MWLOG("memscan: %u read failures on base 0x%08x - scan disabled",
              (unsigned)(fSoftc.memScanFail - fSoftc.memScanPassFails),
              fSoftc.memScanBase);
        return;
    }
    if (fSoftc.memScanPauseUntil != 0) {   /* mid-pass gap between windows */
        if (mwAbsMs() < fSoftc.memScanPauseUntil)
            return;
        fSoftc.memScanPauseUntil = 0;
    }
    if (fSoftc.assocAid == 0 || fSoftc.enabled == 0 || fSoftc.cmdInFlight ||
        fSoftc.joinPending || fSoftc.assocPending)
        return;
    if (fSoftc.memScanChunk == 0 && fSoftc.memScanStartMs == 0 &&
        mwAbsMs() < fSoftc.memScanNextMs)
        return;                            /* pacing between passes */
    if (fSoftc.rxIdleTicks <= 25)
        return;                            /* real traffic first */

    if (fSoftc.memScanChunk == 0 && fSoftc.memScanStartMs == 0) {

        if (fSoftc.memScanBase != MW_MEMSCAN_BASE) {
            UInt32 probe = 0;
            if (!mwMemReadEx(fSoftc.memScanBase, &probe)) {
                fSoftc.memScanBaseBad = 1;
                MWLOG("memscan: base 0x%08x not readable, scan disabled for "
                      "this boot", fSoftc.memScanBase);
                return;
            }
            MWLOG("memscan: base 0x%08x readable, first word 0x%08x",
                  fSoftc.memScanBase, probe);
        }
        fSoftc.memScanStartMs = mwAbsMs();
        fSoftc.memScanChanged = 0;
        fSoftc.memScanLogged = 0;
        fSoftc.memScanPassFails = fSoftc.memScanFail;
        /*
         * memScanCandChunk is deliberately NOT cleared here: only a capture
         * pass writes it, and the 2 s publisher may not have seen the previous
         * one yet. Losing the wedge answer to a pass boundary would be silly.
         */
    }

    UInt32 diffs = 0;
    const int rc = mwMemScanChunk(fSoftc.memScanChunk, mwAbsMs(),
                                  MW_MEMSCAN_SLICE_MS, 1u, &diffs);
    if (rc != 1) {

        if (rc < 0)
            fSoftc.memScanStalls++;
        return;
    }
    if (diffs != 0)
        fSoftc.memScanChanged++;
    fSoftc.memScanChunk++;

    if (fSoftc.memScanGapMs != 0 && fSoftc.memScanWindow != 0 &&
        fSoftc.memScanChunk < fSoftc.memScanChunks &&
        (fSoftc.memScanChunk % (fSoftc.memScanWindow /
                                MW_MEMSCAN_CHUNK_WORDS)) == 0) {
        fSoftc.memScanPauseUntil = mwAbsMs() + (UInt64)fSoftc.memScanGapMs;
    }
    if (fSoftc.memScanChunk >= fSoftc.memScanChunks)
        mwMemScanPassDone();
}

void
Marvell8897::mwMemScanPassDone()
{
    UInt32 stableN = 0;
    for (UInt32 c = 0; c < fSoftc.memScanChunks; c++) {
        if (fSoftc.memScanStable[c] >= fSoftc.memScanStableMin)
            stableN++;
    }
    fSoftc.memScanPass++;
    fSoftc.memScanPassMs = mwAbsMs() - fSoftc.memScanStartMs;
    fSoftc.memScanStableN = stableN;
    fSoftc.memScanChunk = 0;
    fSoftc.memScanStartMs = 0;
    fSoftc.memScanNextMs = mwAbsMs() + (UInt64)fSoftc.memScanPeriodMs;

    mwAspmSurvey("memscan");
    MWLOG("memscan: pass #%u (base 0x%08x) done in %u ms, %u/%u chunks changed, "
          "%u stable>=%u, words=%u ok=%u fail=%u",
          (unsigned)fSoftc.memScanPass, fSoftc.memScanBase,
          (unsigned)fSoftc.memScanPassMs,
          (unsigned)fSoftc.memScanChanged, (unsigned)fSoftc.memScanChunks,
          (unsigned)stableN, (unsigned)fSoftc.memScanStableMin,
          (unsigned)fSoftc.memScanWords, (unsigned)fSoftc.memScanOk,
          (unsigned)fSoftc.memScanFail);
    mwTrace("memscan pass");
}

/*
 * Capture pass at a declared loss (or any diagnostic capture): re-read only the
 * chunks that had been quiet, and report the ones that moved.
 *
 * This runs before the rebuild touches the command channel, so it is the last
 * view of the firmware state that killed RX. It is bounded by memscan_capture
 * ms and by the read retry cap; on a wedged chip a command can cost its full
 * timeout, so an incomplete pass is expected and is reported as such rather
 * than silently looking like "nothing changed".
 */
void
Marvell8897::mwMemScanCapture(const char *why)
{
    if (fSoftc.memScanOn == 0 || fSoftc.radioDegraded ||
        fSoftc.memScanBaseBad != 0)
        return;
    if (fSoftc.memScanPass == 0) {
        MWLOG("memscan: capture (%s) skipped - no completed pass to compare",
              (why != NULL) ? why : "?");
        return;
    }
    /*
     * Capped at the freeze ring's own limit (8 per boot, freeze.seq >= 8): a
     * capture costs up to memscan_capture ms, so the instrument must never be
     * able to run longer than the recovery it precedes.
     */
    if (fSoftc.memScanCaptureN >= 8)
        return;
    if (fSoftc.assocAid == 0 || fSoftc.enabled == 0)
        return;

    /*
     * A command may be in flight (the RSSI poll shares this channel). Wait for
     * it, bounded: starting mid-command would read four failures and abort.
     */
    for (UInt32 wait = 0; wait < 20 && fSoftc.cmdInFlight; wait++)
        IOSleep(1);
    if (fSoftc.cmdInFlight)
        return;

    fSoftc.memScanCaptureN++;
    fSoftc.memScanCand = 0;
    fSoftc.memScanCandChunk = 0xFFFFFFFFu;
    fSoftc.memScanLogged = 0;

    UInt32 qualify = 0;
    for (UInt32 q = 0; q < fSoftc.memScanChunks; q++) {
        if (fSoftc.memScanStable[q] >= fSoftc.memScanStableMin)
            qualify++;
    }
    const bool scanAll = (qualify == 0);

    const UInt64 t0 = mwAbsMs();
    const UInt64 budget = (UInt64)fSoftc.memScanCaptureMs;
    const UInt32 fail0 = fSoftc.memScanFail;
    UInt32 scanned = 0, cand = 0, skipped = 0, gaveUp = 0;
    int partial = 0;

    UInt32 c = 0;
    while (c < fSoftc.memScanChunks) {
        if (!scanAll && fSoftc.memScanStable[c] < fSoftc.memScanStableMin) {
            skipped++;
            c++;
            continue;
        }
        UInt32 diffs = 0;
        const int rc = mwMemScanChunk(c, t0, budget, 3u, &diffs);
        if (rc < 0) {
            partial = 1;                   /* wall budget exhausted */
            break;
        }
        if (rc == 0) {
            /*
             * A command from another thread (join/assoc/restart) held the
             * channel, or the read kept failing. Retry the same chunk twice
             * with a gap; give up on the third so a dead chip cannot turn the
             * capture into the wedge.
             */
            if (++gaveUp >= 3) {
                partial = 2;
                break;
            }
            IOSleep(5);
            continue;
        }
        gaveUp = 0;
        scanned++;
        if (diffs != 0)
            cand++;
        c++;
    }
    fSoftc.memScanCand = cand;
    MWLOG("memscan: capture (%s) scanned=%u/%u cand=%u skipped=%u filtered=%d "
          "partial=%d fails=%u elapsed=%u ms budget=%u ms",
          (why != NULL) ? why : "?", (unsigned)scanned,
          (unsigned)(scanAll ? fSoftc.memScanChunks
                             : fSoftc.memScanChunks - skipped),
          (unsigned)cand, (unsigned)skipped, scanAll ? 0 : 1, partial,
          (unsigned)(fSoftc.memScanFail - fail0), (unsigned)(mwAbsMs() - t0),
          (unsigned)fSoftc.memScanCaptureMs);
    if (scanned == 0)
        MWLOG("memscan: capture (%s) read no chunk - not evidence of silence",
              (why != NULL) ? why : "?");
    mwTrace("memscan capture");
}

/*
 * Windows-driver batch, item 1/2: boot-arg parsing and PS_MODE_ENH.
 *
 * docs/WINDOWS-DRIVER-RE.md §3.1/§3.2. The Windows driver never lets the chip
 * stay in its own power-save state after association; our HAL had no PSM code
 * at all, and the post-assoc HostCmd deadlock (0x0003/0x0024/0x0006 all timing
 * out) is exactly what a sleeping firmware looks like. Every item is switchable
 * so a bad one can be isolated without a rebuild.
 */

void
Marvell8897::mwPublishStatus()
{
    if (fSoftc.dev == NULL)
        return;
    fSoftc.dev->setProperty("mw8897.switch.requests",
                            (unsigned long long)fSoftc.swRequests, 32);
    fSoftc.dev->setProperty("mw8897.deauth.ok",
                            (unsigned long long)fSoftc.swDeauthOk, 32);
    fSoftc.dev->setProperty("mw8897.deauth.fail",
                            (unsigned long long)fSoftc.swDeauthFail, 32);
    fSoftc.dev->setProperty("mw8897.keyremove",
                            (unsigned long long)fSoftc.swKeyRemove, 32);
    fSoftc.dev->setProperty("mw8897.endscan.declined",
                            (unsigned long long)fSoftc.swEndDeclined, 32);
    fSoftc.dev->setProperty("mw8897.endscan.selected",
                            (unsigned long long)fSoftc.swEndSelected, 32);

    fSoftc.dev->setProperty("mw8897.tx.kicks",
                            (unsigned long long)fSoftc.txKicks, 32);
    /* Wakes are rare by design: they only happen when the sleep cookie says the
     * firmware is dozing. A number close to tx.kicks would mean the cookie is
     * unreadable and the old per-frame doorbell behaviour is back. */
    fSoftc.dev->setProperty("mw8897.tx.wakes",
                            (unsigned long long)fSoftc.txWakes, 32);
    fSoftc.dev->setProperty("mw8897.tx.stallkicks",
                            (unsigned long long)fSoftc.txStallKicks, 32);
    fSoftc.dev->setProperty("mw8897.tx.batches",
                            (unsigned long long)fSoftc.txBatches, 32);
    fSoftc.dev->setProperty("mw8897.tx.ringfull",
                            (unsigned long long)fSoftc.txRingFull, 32);
    fSoftc.dev->setProperty("mw8897.tx.reclaims",
                            (unsigned long long)fSoftc.txReclaims, 32);
    fSoftc.dev->setProperty("mw8897.tx.stalled",
                            (unsigned long long)(fSoftc.txStalled ? 1 : 0), 32);
    fSoftc.dev->setProperty("mw8897.tx.pending",
                            (unsigned long long)fSoftc.txPending, 32);
    fSoftc.dev->setProperty("mw8897.tx.wr",
                            (unsigned long long)fSoftc.txWr, 32);
    fSoftc.dev->setProperty("mw8897.tx.rd",
                            (unsigned long long)fSoftc.txRd, 32);
    fSoftc.dev->setProperty("mw8897.tx.sent",
                            (unsigned long long)fSoftc.txSent, 32);
    /*
     * Submission cadence: the interval between mwStartTask entries and how many
     * frames each entry found. `gapmax` in the tens of milliseconds with
     * `found1` dominating means if_start is one frame per call and the whole
     * uplink is paced by whatever calls it.
     */
    fSoftc.dev->setProperty("mw8897.tx.gapms.max",
                            (unsigned long long)fSoftc.txGapMaxMs, 32);
    fSoftc.dev->setProperty("mw8897.tx.gapms.avg",
                            (unsigned long long)(fSoftc.txGapCount
                                ? fSoftc.txGapSumMs / fSoftc.txGapCount : 0), 32);
    fSoftc.dev->setProperty("mw8897.tx.found0",
                            (unsigned long long)fSoftc.txFound0, 32);
    fSoftc.dev->setProperty("mw8897.tx.found1",
                            (unsigned long long)fSoftc.txFound1, 32);
    fSoftc.dev->setProperty("mw8897.tx.foundN",
                            (unsigned long long)fSoftc.txFoundN, 32);
    /* PSM: asleep-vs-awake tick counts since association. A large asleep share
     * on a link that is moving traffic is the answer to "why is it slow". */
    fSoftc.dev->setProperty("mw8897.ps.asleep",
                            (unsigned long long)fSoftc.psAsleepTicks, 32);
    fSoftc.dev->setProperty("mw8897.ps.awake",
                            (unsigned long long)fSoftc.psAwakeTicks, 32);
    fSoftc.dev->setProperty("mw8897.ps.cookie",
                            (unsigned long long)(fSoftc.sleepCookie
                                ? *(volatile UInt32 *)fSoftc.sleepCookie->getBytesNoCopy()
                                : 0), 32);
    /* ADDBA: requests seen vs responses the firmware accepted. reqs rising with
     * rsp.ok flat means the AP asks for A-MPDU and we fail to answer. */
    fSoftc.dev->setProperty("mw8897.addba.reqs",
                            (unsigned long long)fSoftc.addbaReqs, 32);
    fSoftc.dev->setProperty("mw8897.addba.rsp_ok",
                            (unsigned long long)fSoftc.addbaRspOk, 32);
    fSoftc.dev->setProperty("mw8897.addba.rsp_fail",
                            (unsigned long long)fSoftc.addbaRspFail, 32);
    /* Policy refusals (rxba gate) and the mode itself: refused rising with
     * rsp_ok stable and rxba=2 means the AP keeps asking on a gated TID and
     * the link is running on TID 0 aggregation only. */
    fSoftc.dev->setProperty("mw8897.addba.refused",
                            (unsigned long long)fSoftc.addbaRefused, 32);
    // Publish one fixed-size copy at the existing status cadence. Never
    // allocate or log on packet arrival. See tools/ba_diag.py for field order.
    OSData *baSnapshot = OSData::withBytes(fSoftc.baDiag, sizeof(fSoftc.baDiag));
    if (baSnapshot) {
        fSoftc.dev->setProperty("mw8897.ba.v1", baSnapshot);
        baSnapshot->release();
    }
    fSoftc.dev->setProperty("mw8897.ba.invalid",
                            (unsigned long long)fSoftc.baInvalidEvent, 32);
    fSoftc.dev->setProperty("mw8897.ba.timeoutOverride",
                            (unsigned long long)fSoftc.rxReorTimeoutMs, 32);
    fSoftc.dev->setProperty("mw8897.perf.PulseUs", (unsigned long long)fSoftc.rxPulseUs, 32);
    fSoftc.dev->setProperty("mw8897.perf.Direct", (unsigned long long)fSoftc.rxDirect, 32);
    fSoftc.dev->setProperty("mw8897.perf.Passes", (unsigned long long)fSoftc.rxPasses, 32);
    fSoftc.dev->setProperty("mw8897.perf.Full", (unsigned long long)fSoftc.rxFull, 32);
    fSoftc.dev->setProperty("mw8897.perf.Peak", (unsigned long long)fSoftc.rxPeak, 32);
    fSoftc.dev->setProperty("mw8897.perf.CopySaved", (unsigned long long)fSoftc.rxCopySaved, 32);
    fSoftc.dev->setProperty("mw8897.perf.Early", (unsigned long long)fSoftc.rxEarly, 32);
    fSoftc.dev->setProperty("mw8897.perf.WorkUs", (unsigned long long)fSoftc.rxWorkUs, 32);
    fSoftc.dev->setProperty("mw8897.perf.TxNoReply", fSoftc.txBaNoReply, 32);
    fSoftc.dev->setProperty("mw8897.perf.TxRejected", fSoftc.txBaRejected, 32);
    fSoftc.dev->setProperty("mw8897.perf.TxRetries", fSoftc.txBaRetries, 32);
    fSoftc.dev->setProperty("mw8897.perf.ScanReady", (UInt32)mwWpaScanReady(), 32);
    fSoftc.dev->setProperty("mw8897.perf.ScanDeferred", fSoftc.scanDeferrals, 32);
    const MwSta &sta = fSoftc.sta;
    fSoftc.dev->setProperty("mw8897.sta.epoch", (unsigned long long)sta.epoch, 32);
    fSoftc.dev->setProperty("mw8897.sta.queued", (unsigned long long)sta.queued, 32);
    fSoftc.dev->setProperty("mw8897.sta.inFlight", (unsigned long long)sta.inFlight, 32);
    fSoftc.dev->setProperty("mw8897.sta.peak", (unsigned long long)sta.peak, 32);
    fSoftc.dev->setProperty("mw8897.sta.requeues", (unsigned long long)sta.requeues, 32);
    fSoftc.dev->setProperty("mw8897.sta.discarded", (unsigned long long)sta.discarded, 32);
    fSoftc.dev->setProperty("mw8897.sta.done", (unsigned long long)sta.done, 32);
    fSoftc.dev->setProperty("mw8897.sta.initMask", (unsigned long long)sta.initMask, 32);
    fSoftc.dev->setProperty("mw8897.sta.streams", (UInt32)sta.streamLimit(), 32);
    fSoftc.dev->setProperty("mw8897.sta.wakeCount", sta.wakeCount, 32);
    fSoftc.dev->setProperty("mw8897.sta.wakeWaitUs", sta.wakeWaitUs, 32);
    fSoftc.dev->setProperty("mw8897.sta.ackCount", sta.ackCount, 32);
    fSoftc.dev->setProperty("mw8897.sta.ackQueueUs", sta.ackQueueUs, 32);
    fSoftc.dev->setProperty("mw8897.sta.ackDone", sta.ackDone, 32);
    fSoftc.dev->setProperty("mw8897.sta.ackDmaUs", sta.ackDmaUs, 32);
    fSoftc.dev->setProperty("mw8897.sta.gateBusy", sta.gateBusy, 32);
    fSoftc.dev->setProperty("mw8897.sta.reschedules", sta.reschedules, 32);
    fSoftc.dev->setProperty("mw8897.sta.baReplaced", sta.baReplaced, 32);
    fSoftc.dev->setProperty("mw8897.sta.maxAggregate", sta.maxAggregate, 32);
    fSoftc.dev->setProperty("mw8897.sta.stopBE", sta.acStops[0], 32);
    fSoftc.dev->setProperty("mw8897.sta.stopBK", sta.acStops[1], 32);
    fSoftc.dev->setProperty("mw8897.sta.stopVI", sta.acStops[2], 32);
    fSoftc.dev->setProperty("mw8897.sta.stopVO", sta.acStops[3], 32);
    fSoftc.dev->setProperty("mw8897.sta.fwApi", (unsigned long long)sta.fwApi, 32);
    fSoftc.dev->setProperty("mw8897.sta.txCap", (unsigned long long)sta.txCap, 32);
    fSoftc.dev->setProperty("mw8897.sta.fwLimit", (unsigned long long)sta.fwLimit, 32);
    fSoftc.dev->setProperty("mw8897.sta.power", (unsigned long long)sta.power, 32);
    fSoftc.dev->setProperty("mw8897.sta.minPower", (unsigned long long)sta.minPower, 32);
    fSoftc.dev->setProperty("mw8897.sta.maxPower", (unsigned long long)sta.maxPower, 32);
    fSoftc.dev->setProperty("mw8897.sta.badTlv", (unsigned long long)sta.badTlv, 32);
    fSoftc.dev->setProperty("mw8897.sta.wmmUpdates", (unsigned long long)sta.wmmUpdates, 32);
    fSoftc.dev->setProperty("mw8897.sta.pauseEvents", (unsigned long long)sta.pauseEvents, 32);
    fSoftc.dev->setProperty("mw8897.sta.limitEvents", (unsigned long long)sta.limitEvents, 32);
    fSoftc.dev->setProperty("mw8897.sta.staleRx", (unsigned long long)sta.staleRx, 32);
    fSoftc.dev->setProperty("mw8897.sta.badRx", (unsigned long long)sta.badRx, 32);
    fSoftc.dev->setProperty("mw8897.sta.staleCmd", (unsigned long long)sta.staleCmd, 32);
    fSoftc.dev->setProperty("mw8897.sta.scanDeferred", (unsigned long long)sta.scanDeferred, 32);
    fSoftc.dev->setProperty("mw8897.sta.scanCancelled", (unsigned long long)sta.scanCancelled, 32);
    fSoftc.dev->setProperty("mw8897.sta.scanStops", (unsigned long long)sta.scanStops, 32);
    fSoftc.dev->setProperty("mw8897.sta.scanReports", (unsigned long long)sta.scanReports, 32);
    fSoftc.dev->setProperty("mw8897.sta.scanChunks", (unsigned long long)sta.scanChunks, 32);
    fSoftc.dev->setProperty("mw8897.sta.paused", (unsigned long long)sta.paused, 32);
    fSoftc.dev->setProperty("mw8897.sta.closing", (unsigned long long)sta.closing, 32);
    fSoftc.dev->setProperty("mw8897.sta.bgArmed", (unsigned long long)sta.bgArmed, 32);
    const MwPcie &irq = fSoftc.irq;
    fSoftc.dev->setProperty("mw8897.irq.msi", (unsigned long long)(fSoftc.msi != NULL), 32);
    fSoftc.dev->setProperty("mw8897.irq.messages", (unsigned long long)irq.messages, 32);
    fSoftc.dev->setProperty("mw8897.irq.wakes", (unsigned long long)irq.wakes, 32);
    fSoftc.dev->setProperty("mw8897.irq.snapshots", (unsigned long long)irq.snapshots, 32);
    fSoftc.dev->setProperty("mw8897.irq.tx", (unsigned long long)irq.tx, 32);
    fSoftc.dev->setProperty("mw8897.irq.rx", (unsigned long long)irq.rx, 32);
    fSoftc.dev->setProperty("mw8897.irq.events", (unsigned long long)irq.events, 32);
    fSoftc.dev->setProperty("mw8897.irq.cmd", (unsigned long long)irq.cmd, 32);
    fSoftc.dev->setProperty("mw8897.irq.invalid", (unsigned long long)irq.invalid, 32);
    fSoftc.dev->setProperty("mw8897.irq.reclaimed", (unsigned long long)irq.reclaimed, 32);
    fSoftc.dev->setProperty("mw8897.irq.badTxPtr", (unsigned long long)irq.badTxPtr, 32);
    fSoftc.dev->setProperty("mw8897.irq.badRxPtr", (unsigned long long)irq.badRxPtr, 32);
    fSoftc.dev->setProperty("mw8897.irq.queued", (unsigned long long)irq.queued, 32);
    fSoftc.dev->setProperty("mw8897.irq.peak", (unsigned long long)irq.peak, 32);
    fSoftc.dev->setProperty("mw8897.irq.pressure", (unsigned long long)irq.pressure, 32);
    fSoftc.dev->setProperty("mw8897.irq.retries", (unsigned long long)irq.retries, 32);
    const MwCmdQueue &cmdq = fSoftc.commands;
    fSoftc.dev->setProperty("mw8897.cmd.delegated", cmdq.delegated, 32);
    fSoftc.dev->setProperty("mw8897.cmd.inlineRuns", cmdq.inlineRuns, 32);
    fSoftc.dev->setProperty("mw8897.cmd.dispatched", cmdq.dispatched, 32);
    fSoftc.dev->setProperty("mw8897.cmd.aborted", cmdq.aborted, 32);
    fSoftc.dev->setProperty("mw8897.cmd.issued", (unsigned long long)cmdq.issued, 32);
    fSoftc.dev->setProperty("mw8897.cmd.completed", (unsigned long long)cmdq.completed, 32);
    fSoftc.dev->setProperty("mw8897.cmd.fwErrors", (unsigned long long)cmdq.fwErrors, 32);
    fSoftc.dev->setProperty("mw8897.cmd.badLength", (unsigned long long)cmdq.badLength, 32);
    fSoftc.dev->setProperty("mw8897.cmd.wrongId", (unsigned long long)cmdq.wrongId, 32);
    fSoftc.dev->setProperty("mw8897.cmd.wrongSeq", (unsigned long long)cmdq.wrongSeq, 32);
    fSoftc.dev->setProperty("mw8897.cmd.late", (unsigned long long)cmdq.late, 32);
    fSoftc.dev->setProperty("mw8897.cmd.unsolicited", (unsigned long long)cmdq.unsolicited, 32);
    fSoftc.dev->setProperty("mw8897.cmd.cancelled", (unsigned long long)cmdq.cancelled, 32);
    fSoftc.dev->setProperty("mw8897.cmd.queueTimeouts", (unsigned long long)cmdq.queueTimeouts, 32);
    fSoftc.dev->setProperty("mw8897.cmd.rejected", (unsigned long long)cmdq.rejected, 32);
    fSoftc.dev->setProperty("mw8897.cmd.timeoutsTotal", (unsigned long long)cmdq.timeouts, 32);
    fSoftc.dev->setProperty("mw8897.cmd.scanTimeouts", (unsigned long long)cmdq.scanTimeouts, 32);
    fSoftc.dev->setProperty("mw8897.cmd.recoveries", (unsigned long long)cmdq.recoveries, 32);
    fSoftc.dev->setProperty("mw8897.cmd.hardTimeouts", (unsigned long long)cmdq.hardTimeouts, 32);
    fSoftc.dev->setProperty("mw8897.cmd.lastTimeout", (unsigned long long)cmdq.lastTimeout, 32);
    fSoftc.dev->setProperty("mw8897.cmd.lastAction", (unsigned long long)cmdq.lastAction, 32);
    fSoftc.dev->setProperty("mw8897.cmd.lastSeq", (unsigned long long)cmdq.lastSeq, 32);
    fSoftc.dev->setProperty("mw8897.cmd.maxLatencyMs", (unsigned long long)cmdq.maxLatencyMs, 32);
    fSoftc.dev->setProperty("mw8897.cmd.peak", (unsigned long long)cmdq.peak, 32);
    fSoftc.dev->setProperty("mw8897.cmd.fenced", (unsigned long long)cmdq.fenced, 32);
    fSoftc.dev->setProperty("mw8897.cmd.recoveryPending", (unsigned long long)cmdq.recoveryPending, 32);

    fSoftc.dev->setProperty("mw8897.amsdu.ok", fSoftc.amsduRxOk, 32);
    fSoftc.dev->setProperty("mw8897.amsdu.bad", fSoftc.amsduRxBad, 32);
    fSoftc.dev->setProperty("mw8897.amsdu.frames", fSoftc.amsduRxFrames, 32);
    fSoftc.dev->setProperty("mw8897.rxba",
                            (unsigned long long)fSoftc.rxbaMode, 32);

    fSoftc.dev->setProperty("mw8897.rxauto",
                            (unsigned long long)fSoftc.rxAuto, 32);
    fSoftc.dev->setProperty("mw8897.rxheld",
                            (unsigned long long)fSoftc.rxHeld, 32);
    fSoftc.dev->setProperty("mw8897.frzprobe",
                            (unsigned long long)fSoftc.frzProbeMs, 32);
    fSoftc.dev->setProperty("mw8897.frzprobe.n",
                            (unsigned long long)fSoftc.frzProbeN, 32);
    fSoftc.dev->setProperty("mw8897.boot.ifWaitMs", (unsigned long long)fSoftc.bootIfWaitMs, 32);
    fSoftc.dev->setProperty("mw8897.mac.ready", (unsigned long long)fSoftc.bsdMacReady, 32);
    fSoftc.dev->setProperty("mw8897.tx.sourceCheck", (unsigned long long)fSoftc.txSourceCheck, 32);
    fSoftc.dev->setProperty("mw8897.rx.hostUnicast", (unsigned long long)fSoftc.rxHostUnicast, 32);
    fSoftc.dev->setProperty("mw8897.tune",
                            (unsigned long long)(fSoftc.tuneFileSeen ? 1 : 0), 32);
    mwPublishLink();
    fSoftc.dev->setProperty("mw8897.scan.refresh",
                            (unsigned long long)(fSoftc.scanRefreshOff ? 0 : 1), 32);
    fSoftc.dev->setProperty("mw8897.evt.psawake",
                            (unsigned long long)fSoftc.evtPsAwake, 32);
    fSoftc.dev->setProperty("mw8897.evt.pssleep",
                            (unsigned long long)fSoftc.evtPsSleep, 32);
    fSoftc.dev->setProperty("mw8897.evt.txpause",
                            (unsigned long long)fSoftc.evtTxPause, 32);
    fSoftc.dev->setProperty("mw8897.evt.hsact",
                            (unsigned long long)fSoftc.evtHsAct, 32);
    fSoftc.dev->setProperty("mw8897.evt.rxbasync",
                            (unsigned long long)fSoftc.evtRxbaSync, 32);
    fSoftc.dev->setProperty("mw8897.evt.portrelease",
                            (unsigned long long)fSoftc.evtPortRelease, 32);
    fSoftc.dev->setProperty("mw8897.evt.wmm",
                            (unsigned long long)fSoftc.evtWmm, 32);

    fSoftc.dev->setProperty("mw8897.ps.state",
                            (unsigned long long)fSoftc.psState, 32);
    fSoftc.dev->setProperty("mw8897.ps.transitions",
                            (unsigned long long)fSoftc.psTransitions, 32);
    fSoftc.dev->setProperty("mw8897.ps.events.sleep",
                            (unsigned long long)fSoftc.psSleepEvents, 32);
    fSoftc.dev->setProperty("mw8897.ps.events.awake",
                            (unsigned long long)fSoftc.psAwakeEvents, 32);
    fSoftc.dev->setProperty("mw8897.ps.events.deepawake",
                            (unsigned long long)fSoftc.psDeepAwake, 32);
    fSoftc.dev->setProperty("mw8897.ps.recoveries",
                            (unsigned long long)fSoftc.psRecoveries, 32);
    fSoftc.dev->setProperty("mw8897.hs.on",
                            (unsigned long long)fSoftc.hsOn, 32);
    fSoftc.dev->setProperty("mw8897.hs.suspend",
                            (unsigned long long)fSoftc.hsSuspendOn, 32);
    fSoftc.dev->setProperty("mw8897.hs.configured",
                            (unsigned long long)fSoftc.hsConfigured, 32);
    fSoftc.dev->setProperty("mw8897.hs.activated",
                            (unsigned long long)fSoftc.hsActivated, 32);
    fSoftc.dev->setProperty("mw8897.hs.cancelled",
                            (unsigned long long)fSoftc.hsCancelled, 32);
    fSoftc.dev->setProperty("mw8897.hs.actreq",
                            (unsigned long long)fSoftc.hsActReqs, 32);
    fSoftc.dev->setProperty("mw8897.hs.pending",
                            (unsigned long long)fSoftc.hsActPending, 32);
    fSoftc.dev->setProperty("mw8897.autods.on",
                            (unsigned long long)fSoftc.autoDsOn, 32);
    fSoftc.dev->setProperty("mw8897.autods.enables",
                            (unsigned long long)fSoftc.autoDsEnables, 32);
    fSoftc.dev->setProperty("mw8897.autods.awakes",
                            (unsigned long long)fSoftc.autoDsAwakes, 32);
    fSoftc.dev->setProperty("mw8897.autods.fails",
                            (unsigned long long)fSoftc.autoDsFails, 32);
    fSoftc.dev->setProperty("mw8897.psmode.on",
                            (unsigned long long)fSoftc.psModeOn, 32);
    fSoftc.dev->setProperty("mw8897.psmode.applied",
                            (unsigned long long)fSoftc.psModeApplied, 32);
    fSoftc.dev->setProperty("mw8897.psmode.enables",
                            (unsigned long long)fSoftc.psModeEnables, 32);
    fSoftc.dev->setProperty("mw8897.psmode.disables",
                            (unsigned long long)fSoftc.psModeDisables, 32);
    fSoftc.dev->setProperty("mw8897.psmode.uapsd",
                            (unsigned long long)fSoftc.uapsdOn, 32);

    fSoftc.dev->setProperty("mw8897.fwdump.seq",
                            (unsigned long long)fSoftc.fwDumpSeq, 32);
    fSoftc.dev->setProperty("mw8897.fwdump.status",
                            (unsigned long long)fSoftc.fwDumpStatus, 32);
    fSoftc.dev->setProperty("mw8897.fwdump.bytes",
                            (unsigned long long)fSoftc.fwDumpBytes, 32);
    fSoftc.dev->setProperty("mw8897.fwdump.regions",
                            (unsigned long long)fSoftc.fwDumpRegions, 32);
    fSoftc.dev->setProperty("mw8897.fwdump.budget",
                            (unsigned long long)fSoftc.fwDumpBudget, 32);
    /*
     * What the firmware claimed its dump was: the raw region count and the first
     * region lengths as hex "count:size0,size1,...". This is what explains a
     * wedged chip reporting 60 regions where a healthy one reported 9 - the byte
     * image alone cannot.
     */
    fSoftc.dev->setProperty("mw8897.fwdump.count",
                            (unsigned long long)fSoftc.fwdDumpCount, 32);
    {
        char desc[160];
        int n = 0;
        n += snprintf(desc + n, sizeof(desc) - n, "%u:",
                      (unsigned)fSoftc.fwdDumpCount);
        for (UInt32 i = 0; i < 16 && n < (int)sizeof(desc) - 12; i++) {
            if (fSoftc.fwdDumpSize[i] == 0 && i > 0)
                break;
            n += snprintf(desc + n, sizeof(desc) - n, "%s%u",
                          i ? "," : "", (unsigned)fSoftc.fwdDumpSize[i]);
        }
        fSoftc.dev->setProperty("mw8897.fwdump.desc", desc);
    }
    if (fSoftc.fwDumpBytes > 0 && dumpPublished != fSoftc.fwDumpSeq) {
        OSData *blob = OSData::withBytes(dumpBytes, fSoftc.fwDumpBytes);
        if (blob != NULL) {
            fSoftc.dev->setProperty("mw8897.fwdump.data", blob);
            blob->release();
            dumpPublished = fSoftc.fwDumpSeq;
        }
    }
    fSoftc.dev->setProperty("mw8897.addba.tx_ok",
                            (unsigned long long)fSoftc.txBaOk, 32);
    fSoftc.dev->setProperty("mw8897.addba.tx_fail",
                            (unsigned long long)fSoftc.txBaFail, 32);
    /*
     * tx_tids is now LIVE sessions, not attempts (it used to publish txBaDone,
     * which never shrank, so "1" could mean "asked once, refused").
     * tx_dead: watchdog disabled TX BA. tx_kills: the kill
     * switch fired. assoc.mode: ic_curmode after the protocol promotion
     * (net80211 enum: 5=A, 6=B, 7=G, 11=N, 12=AC, 13=AX).
     */
    fSoftc.dev->setProperty("mw8897.wmm.ht", (UInt32)fSoftc.txHt, 32);
    fSoftc.dev->setProperty("mw8897.wmm.limit", (UInt32)fSoftc.txAmsduLimit, 32);
    fSoftc.dev->setProperty("mw8897.wmm.txAgg", fSoftc.txAggregates, 32);
    fSoftc.dev->setProperty("mw8897.wmm.txSub", fSoftc.txSubframes, 32);
    fSoftc.dev->setProperty("mw8897.wmm.txNested", fSoftc.sta.ba.nested, 32);
    fSoftc.dev->setProperty("mw8897.ba.guardMask", sta.ba.guarded, 32);
    fSoftc.dev->setProperty("mw8897.ba.lastFault", sta.baFault, 32);
    fSoftc.dev->setProperty("mw8897.ba.lastAffected", sta.baAffected, 32);
    fSoftc.dev->setProperty("mw8897.link.progressFault", sta.progressFault, 32);
    fSoftc.dev->setProperty("mw8897.ba.replacing", sta.ba.replacing, 32);
    fSoftc.dev->setProperty("mw8897.scan.loadHolds", sta.scanLoadHolds, 32);
    fSoftc.dev->setProperty("mw8897.ba.delPending", sta.ba.pending, 32);
    fSoftc.dev->setProperty("mw8897.ba.delFailed", sta.ba.failed, 32);
    fSoftc.dev->setProperty("mw8897.ba.delErrors", sta.ba.failures, 32);
    fSoftc.dev->setProperty("mw8897.ba.delCompleted", sta.ba.completed, 32);
    fSoftc.dev->setProperty("mw8897.ba.delExhausted", sta.ba.exhausted, 32);
    fSoftc.dev->setProperty("mw8897.addba.tx_tids",
                            (unsigned long long)fSoftc.sta.ba.live, 32);
    fSoftc.dev->setProperty("mw8897.addba.tx_dead",
                            (unsigned long long)(fSoftc.txBaDead ? 1 : 0), 32);
    fSoftc.dev->setProperty("mw8897.addba.tx_kills",
                            (unsigned long long)fSoftc.txBaKills, 32);
    fSoftc.dev->setProperty("mw8897.assoc.mode",
                            (unsigned long long)fSoftc.assocMode, 32);
    /* ni_chw (0=20, 1=40, 2=80, ...) and the VHT capability word that was
     * actually advertised - the two values that say whether 802.11ac is live. */
    fSoftc.dev->setProperty("mw8897.assoc.chw",
                            (unsigned long long)fSoftc.assocChw, 32);
    fSoftc.dev->setProperty("mw8897.vht.caps",
                            (unsigned long long)fSoftc.vhtCapsEffective, 32);
    /*
     * Freeze snapshot, published only when a new one exists (the status publish
     * runs every 2 s; reallocating three OSData blocks each time would be pure
     * churn). The order matters for the reader: seq, then the three blobs.
     */
    if (freeze.seq != 0 && freeze.seq != freezePublished) {
        OSData *d;
        d = OSData::withBytes(freeze.regAddr, MW_FRZ_REGS * sizeof(UInt32));
        if (d != NULL) {
            fSoftc.dev->setProperty("mw8897.freeze.regaddr", d);
            d->release();
        }
        d = OSData::withBytes(freeze.regVal, MW_FRZ_REGS * sizeof(UInt32));
        if (d != NULL) {
            fSoftc.dev->setProperty("mw8897.freeze.regval", d);
            d->release();
        }
        d = OSData::withBytes(freeze.hist, MW_FRZ_HIST * 8u * sizeof(UInt32));
        if (d != NULL) {
            fSoftc.dev->setProperty("mw8897.freeze.hist", d);
            d->release();
        }
        {
            /* events packed as {ms, id, len, body0..3} */
            UInt32 ev[MW_FRZ_EVT][8];
            for (unsigned i = 0; i < MW_FRZ_EVT; i++) {
                ev[i][0] = freeze.evtMs[i];
                ev[i][1] = freeze.evtId[i];
                ev[i][2] = freeze.evtLen[i];
                for (unsigned b = 0; b < 4; b++)
                    ev[i][3 + b] = freeze.evtBody[i][b];
                ev[i][7] = 0;
            }
            d = OSData::withBytes(ev, sizeof(ev));
            if (d != NULL) {
                fSoftc.dev->setProperty("mw8897.freeze.evt", d);
                d->release();
            }
        }
        fSoftc.dev->setProperty("mw8897.freeze.seq",
                                (unsigned long long)freeze.seq, 32);
        fSoftc.dev->setProperty("mw8897.freeze.ms",
                                (unsigned long long)freeze.ms, 64);
        fSoftc.dev->setProperty("mw8897.freeze.nregs",
                                (unsigned long long)freeze.regN, 32);
        fSoftc.dev->setProperty("mw8897.freeze.nevt",
                                (unsigned long long)freeze.evtN, 32);
        fSoftc.dev->setProperty("mw8897.freeze.reason", freeze.reason);
        freezePublished = freeze.seq;
    }
    /*
     * HostCmd 0x0086 memory probe, published once per new probe.
     *
     * The comparison the reader should make is against the healthy words in the
     * kMwMemProbeAddr comment: [0] reading 0xE59FF01C after a wedge means the
     * command CPU could still read ITCM while the RX engine was dead, which is
     * the difference between "the firmware is gone" and "one engine is stuck".
     */
    if (fSoftc.memProbeSeq != 0 && fSoftc.memProbeSeq != fSoftc.memProbePubSeq) {
        OSData *d;
        d = OSData::withBytes(fSoftc.memAddr, sizeof(fSoftc.memAddr));
        if (d != NULL) {
            fSoftc.dev->setProperty("mw8897.memprobe.addr", d);
            d->release();
        }
        d = OSData::withBytes(fSoftc.memVal, sizeof(fSoftc.memVal));
        if (d != NULL) {
            fSoftc.dev->setProperty("mw8897.memprobe.val", d);
            d->release();
        }
        fSoftc.dev->setProperty("mw8897.memprobe.seq",
                                (unsigned long long)fSoftc.memProbeSeq, 32);
        fSoftc.dev->setProperty("mw8897.memprobe.n",
                                (unsigned long long)fSoftc.memProbeN, 32);
        fSoftc.dev->setProperty("mw8897.memprobe.ok",
                                (unsigned long long)fSoftc.memProbeOk, 32);
        fSoftc.dev->setProperty("mw8897.memprobe.fail",
                                (unsigned long long)fSoftc.memProbeFail, 32);
        if (fSoftc.memProbeWhy != NULL)
            fSoftc.dev->setProperty("mw8897.memprobe.why", fSoftc.memProbeWhy);
        fSoftc.memProbePubSeq = fSoftc.memProbeSeq;
    }
    /*
     * Chunked ITCM scan. The per-chunk arrays are published once per pass (2 KB
     * of OSData every 2 s would be pointless churn); the counters are cheap.
     */
    if (fSoftc.memScanOn != 0) {
        OSData *d;
        fSoftc.dev->setProperty("mw8897.memscan.on",
                                (unsigned long long)1, 32);
        fSoftc.dev->setProperty("mw8897.memscan.period",
                                (unsigned long long)fSoftc.memScanPeriodMs, 32);
        fSoftc.dev->setProperty("mw8897.memscan.pass",
                                (unsigned long long)fSoftc.memScanPass, 32);
        fSoftc.dev->setProperty("mw8897.memscan.words",
                                (unsigned long long)fSoftc.memScanWords, 32);
        fSoftc.dev->setProperty("mw8897.memscan.stalls",
                                (unsigned long long)fSoftc.memScanStalls, 32);
        fSoftc.dev->setProperty("mw8897.memscan.ok",
                                (unsigned long long)fSoftc.memScanOk, 32);
        fSoftc.dev->setProperty("mw8897.memscan.fail",
                                (unsigned long long)fSoftc.memScanFail, 32);
        fSoftc.dev->setProperty("mw8897.memscan.changed",
                                (unsigned long long)fSoftc.memScanChanged, 32);
        fSoftc.dev->setProperty("mw8897.memscan.stablen",
                                (unsigned long long)fSoftc.memScanStableN, 32);
        fSoftc.dev->setProperty("mw8897.memscan.captures",
                                (unsigned long long)fSoftc.memScanCaptureN, 32);
        fSoftc.dev->setProperty("mw8897.memscan.cand",
                                (unsigned long long)fSoftc.memScanCand, 32);
        if (fSoftc.memScanPass != 0 &&
            fSoftc.memScanPass != fSoftc.memScanPubPass) {
            d = OSData::withBytes(fSoftc.memScanCrc,
                                  sizeof(fSoftc.memScanCrc));
            if (d != NULL) {
                fSoftc.dev->setProperty("mw8897.memscan.crc", d);
                d->release();
            }
            d = OSData::withBytes(fSoftc.memScanStable,
                                  sizeof(fSoftc.memScanStable));
            if (d != NULL) {
                fSoftc.dev->setProperty("mw8897.memscan.stable", d);
                d->release();
            }
            fSoftc.memScanPubPass = fSoftc.memScanPass;
        }
        if (fSoftc.memScanCandChunk != 0xFFFFFFFFu) {
            /*
             * One chunk that had been stable and then moved: old and new words,
             * so the "which words changed" answer is readable from ioreg alone.
             */
            d = OSData::withBytes(fSoftc.memScanCandBase,
                                  sizeof(fSoftc.memScanCandBase));
            if (d != NULL) {
                fSoftc.dev->setProperty("mw8897.memscan.candbase", d);
                d->release();
            }
            d = OSData::withBytes(fSoftc.memScanCandVal,
                                  sizeof(fSoftc.memScanCandVal));
            if (d != NULL) {
                fSoftc.dev->setProperty("mw8897.memscan.candval", d);
                d->release();
            }
            fSoftc.dev->setProperty("mw8897.memscan.candchunk",
                                    (unsigned long long)fSoftc.memScanCandChunk,
                                    32);
        }
    }
    /*
     * PCIe link power state, read-only (mwAspmSurvey). `aspm` is Link Control
     * bits 1:0 (0 off, 1 L0s, 2 L1, 3 both); `l1ss` is 0xFFFFFFFF when the L1
     * substates capability is absent, otherwise its control word (bit0
     * PCIPM-L1.2, bit1 ASPM-L1.1, bit2 ASPM-L1.2).
     */
    if (fSoftc.aspmSurveyN != 0) {
        fSoftc.dev->setProperty("mw8897.aspm.surveys",
                                (unsigned long long)fSoftc.aspmSurveyN, 32);
        fSoftc.dev->setProperty("mw8897.aspm.lnkcap",
                                (unsigned long long)fSoftc.aspmDevLnkCap, 32);
        fSoftc.dev->setProperty("mw8897.aspm.lnkctl",
                                (unsigned long long)fSoftc.aspmDevLnkCtl, 32);
        fSoftc.dev->setProperty("mw8897.aspm.lnksta",
                                (unsigned long long)fSoftc.aspmDevLnkSta, 32);
        fSoftc.dev->setProperty("mw8897.aspm.lnkctl2",
                                (unsigned long long)fSoftc.aspmDevLnkCtl2, 32);
        fSoftc.dev->setProperty("mw8897.gpio.sbrg",
                                (unsigned long long)fSoftc.gpioSbrg, 32);
        fSoftc.dev->setProperty("mw8897.gpio.p12",
                                (unsigned long long)fSoftc.gpioP12, 32);
        fSoftc.dev->setProperty("mw8897.gpio.p15",
                                (unsigned long long)fSoftc.gpioP15, 32);
        fSoftc.dev->setProperty("mw8897.gpio.ok",
                                (unsigned long long)fSoftc.gpioOk, 32);
        fSoftc.dev->setProperty("mw8897.gpio.cycles",
                                (unsigned long long)fSoftc.gpioCycles, 32);
        fSoftc.dev->setProperty("mw8897.aspm.devcap2",
                                (unsigned long long)fSoftc.aspmDevCap2, 32);
        fSoftc.dev->setProperty("mw8897.aspm.l1sscap",
                                (unsigned long long)fSoftc.aspmL1ssCap, 32);
        fSoftc.dev->setProperty("mw8897.aspm.l1ssctl",
                                (unsigned long long)fSoftc.aspmL1ssCtl, 32);
        fSoftc.dev->setProperty("mw8897.aspm.parent.lnkctl",
                                (unsigned long long)fSoftc.aspmParentLnkCtl,
                                32);
        fSoftc.dev->setProperty("mw8897.aspm.parent.l1ssctl",
                                (unsigned long long)fSoftc.aspmParentL1ssCtl,
                                32);
    }
    fSoftc.dev->setProperty("mw8897.aspm.fix",
                            (unsigned long long)fSoftc.aspmFixed, 32);
    fSoftc.dev->setProperty("mw8897.aspm.parent.on",
                            (unsigned long long)fSoftc.aspmParentOnly, 32);
    fSoftc.dev->setProperty("mw8897.aspm.parent.fix",
                            (unsigned long long)fSoftc.aspmParentFixed, 32);
    /*
     * Recovery pipeline: where the last attempt stopped. Stages follow the
     * upstream names (quiesce -> stop-fw -> reset -> download -> data-path ->
     * mlme -> done/failed), so "the chip came back but the station never
     * rejoined" is distinguishable from "the reset did nothing".
     */
    if (fSoftc.restartStage != 0 || fSoftc.restarts != 0) {
        fSoftc.dev->setProperty("mw8897.restart.stage",
                                (unsigned long long)fSoftc.restartStage, 32);
        fSoftc.dev->setProperty("mw8897.restart.stage.name",
                                mwRstStageName(fSoftc.restartStage));
        fSoftc.dev->setProperty("mw8897.restart.stage.rc",
                                (unsigned long long)fSoftc.restartRc, 32);
        fSoftc.dev->setProperty("mw8897.restart.stage.ms",
                                (unsigned long long)fSoftc.restartStageMs, 32);
        fSoftc.dev->setProperty("mw8897.restart.trigger",
                                mwRstTrigName(fSoftc.restartTrig));
    }
    fSoftc.dev->setProperty("mw8897.wake.fails",
                            (unsigned long long)fSoftc.wakeFails, 32);
    fSoftc.dev->setProperty("mw8897.cmd.mismatch",
                            (unsigned long long)fSoftc.cmdMismatch, 32);
    /* Joins that skipped their rescan because the boot scan already had the
     * target (fast join). */
    fSoftc.dev->setProperty("mw8897.join.reused",
                            (unsigned long long)fSoftc.joinsReused, 32);
    fSoftc.dev->setProperty("mw8897.trace", fSoftc.swTrace,
                            (int)fSoftc.swTraceLen);
    mwWpaPublishStatus();
}

void
Marvell8897::mwTrace(const char *what)
{
    if (what == NULL)
        return;
    UInt32 n = fSoftc.swTraceLen;
    UInt32 len = 0;
    while (what[len] != '\0')
        len++;

    if (n + len + 4 > sizeof(fSoftc.swTrace)) {
        fSoftc.swTrace[0] = '\0';
        n = 0;
    }
    if (n != 0 && n + 2 < sizeof(fSoftc.swTrace)) {
        fSoftc.swTrace[n++] = ';';
        fSoftc.swTrace[n++] = ' ';
    }
    for (UInt32 i = 0; i < len && n + 1 < sizeof(fSoftc.swTrace); i++)
        fSoftc.swTrace[n++] = what[i];
    fSoftc.swTrace[n] = '\0';
    fSoftc.swTraceLen = n;
    mwPublishStatus();
}
