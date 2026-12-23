// SPDX-License-Identifier: GPL-2.0-only
// Linux mwifiex (cmdevt.c, pcie.c): Copyright 2011-2020 NXP
// macOS port and integration copyright (c) 2026 Xiufeng-dev

#include "Internal.hpp"

// pcie.c:2498-2573. The command scheduler under cmdLock consumes each
// snapshot once, in TX/RX/event/response order.
// The last bit is returned directly to that owner, never latched across
// commands. Ring probes also cover merged notifications and missed MSI.
UInt32
Marvell8897::mwDispatchPcie(bool probe)
{
    MwPcie &irq = fSoftc.irq;
    const UInt32 st = hwRead(MW8897_HOST_INT_STATUS);
    if (st == 0xffffffffu) { ++irq.invalid; return st; }
    if (st) {
        hwWrite(MW8897_HOST_INT_STATUS, ~st);
        ++irq.snapshots;
    }
    if (st & MW8897_HOST_INTR_DNLD_DONE) ++irq.tx;
    if (st & MW8897_HOST_INTR_UPLD_RDY) ++irq.rx;
    if (st & MW8897_HOST_INTR_EVENT_RDY) ++irq.events;
    if (st & MW8897_HOST_INTR_CMD_DONE) ++irq.cmd;
    if (fSoftc.radioUp && !fSoftc.resumeReinit) {
        if ((st & MW8897_HOST_INTR_DNLD_DONE) ||
            (probe && fSoftc.txWr != fSoftc.txRd)) mwTxReclaim();
        if (probe || (st & MW8897_HOST_INTR_UPLD_RDY)) mwCollectRx();
    }
    if (probe || (st & MW8897_HOST_INTR_EVENT_RDY)) {
        const UInt32 events = hwPollEventsOwned((st & MW8897_HOST_INTR_EVENT_RDY) != 0);
        if (fSoftc.sta.scan && (events || fSoftc.sta.abortScan || fSoftc.linkLostPending ||
            fSoftc.joinPending || fSoftc.assocPending))
            IOLockWakeup(fSoftc.cmdLock, &fSoftc.sta.scan, false);
    }
    return st;
}

static_assert(MwCmdUpload == MW8897_UPLD_SIZE && MwCmdBusBytes == MW8897_INTF_HDR &&
              MwCmdHeaderBytes == sizeof(MwHostCmdHdr) && MwCmdType == MW8897_TYPE_CMD,
              "HostCmd wire format");

// The releasing caller signals only the next submitter. A waiter never
// submits another thread's command or borrows its data after cancellation.
void
Marvell8897::mwCancelPendingLocked()
{
    MwCmdQueue &q = fSoftc.commands;
    for (UInt32 i = 0; q.count && i < MwCmdCapacity; ++i) {
        MwCmdNode *n = q.pending[q.count - 1];
        q.cancel(*n);
        IOLockWakeup(fSoftc.cmdLock, n, true);
    }
}

bool
Marvell8897::mwQuiesceCommands(UInt32 waitMs)
{
    IOLock *lock = fSoftc.cmdLock;
    if (!lock) return true;
    MwCmdQueue &q = fSoftc.commands;
    IOLockLock(lock);
    fSoftc.sta.abortScan = 1;
    q.stopped = true;
    mwAbortLocked();
    mwCancelPendingLocked();
    IOLockWakeup(lock, &fSoftc.sta.scan, false);
    uint64_t deadline;
    clock_interval_to_deadline(waitMs, kMillisecondScale, &deadline);
    if (q.activeUsers)
        IOLockSleepDeadline(lock, &q.activeUsers, deadline, THREAD_UNINT);
    const bool idle = !q.activeUsers && !q.current;
    IOLockUnlock(lock);
    return idle;
}

void
Marvell8897::mwResumeCommands(bool coldBoot)
{
    if (!fSoftc.cmdLock) return;
    IOLockLock(fSoftc.cmdLock);
    if (coldBoot) {
        fSoftc.commands.firmwareReady();
        fSoftc.cmdTimeouts = 0;
    }
    fSoftc.commands.stopped = false;
    IOLockUnlock(fSoftc.cmdLock);
}

bool
Marvell8897::hwSendCommand(UInt16 cmd, UInt16 action, UInt16 bodyLen,
                         const void *body, UInt32 timeoutMs,
                         MwCmdReply &reply, UInt16 *respSize, UInt16 *result)
{
    *respSize = 0;
    *result = 0xffffu;
    IOLock *lock = fSoftc.cmdLock;
    if (!reply.prepare() || !lock || !timeoutMs ||
        (cmd & ~MwCmdIdMask) || bodyLen > MW8897_DMA_BUF - MwCmdPrefix)
        return false;

    const UInt32 epoch = fSoftc.sta.session();
    MwCmdNode node = {};
    node.reply = &reply;
    node.epoch = epoch;
    node.tag.id = cmd;
    node.action = action;
    node.bodyLen = bodyLen;
    node.body = body;  // synchronous borrowed input, copied before publishing
    node.timeoutMs = timeoutMs;
    // cmdevt.c mwifiex_insert_cmd_to_pending_q uses the wire action.
    enum { DisPs = 2, DisAutoPs = 0xfe, HsActivate = 2 }; // fw.h
    const UInt16 op = body && bodyLen >= 2 ? mwCmdWord((const UInt8 *)body) : 0;
    node.urgent = (cmd == HOSTCMD_PS_MODE_ENH && fSoftc.psState != MW_PS_AWAKE &&
                   (op == DisPs || op == DisAutoPs)) ||
                  (cmd == HOSTCMD_HS_CFG_ENH && op == HsActivate);
    node.scan = cmd == HOSTCMD_802_11_SCAN || cmd == HOSTCMD_802_11_SCAN_EXT ||
        cmd == HOSTCMD_802_11_BG_SCAN_QUERY ||
        (cmd == HOSTCMD_802_11_BG_SCAN_CONFIG && fSoftc.scanLife.active);
    MwCmdQueue &q = fSoftc.commands;
    IOLockLock(lock);
    node.scanEpoch = fSoftc.scanLife.activeEpoch;
    if ((node.scan && !fSoftc.scanLife.live(node.scanEpoch)) ||
        (fSoftc.serviceStop && fSoftc.serviceThread) ||
        (cmd == HOSTCMD_PS_MODE_ENH && action == MwSleepConfirm && q.busy()) ||
        !q.enqueue(node)) {
        IOLockUnlock(lock);
        return false;
    }
    // main.c:382, cmdevt.c. Live callers only enqueue. Early boot,
    // teardown and the worker itself drive the same state machine inline.
    const bool delegated = fSoftc.radioUp && !fSoftc.resumeReinit && fSoftc.serviceThread && !fSoftc.serviceExited &&
        !fSoftc.serviceStop && current_thread() != fSoftc.serviceThread;
    uint64_t deadline;
    clock_interval_to_deadline(MwCmdWaitMs, kMillisecondScale, &deadline);
    if (delegated) {
        ++q.delegated;
        mwSignalWork();
    } else ++q.inlineRuns;
    for (UInt32 turn = 0; turn <= MwCmdWaitMs + MwCmdCapacity; ++turn) {
        if (node.state == MwCmdFinished || node.state == MwCmdCancelled) break;
        uint64_t now;
        clock_get_uptime(&now);
        if (now >= deadline || q.stopped) break;
        if (delegated) {
            IOLockSleepDeadline(lock, &node, deadline, THREAD_UNINT);
            continue;
        }
        mwCommandPassLocked(false);
        if (node.state == MwCmdFinished || node.state == MwCmdCancelled) break;
        if (q.current) {
            IOLockUnlock(lock);
            // Boot has no MSI. Live inline requests can wake on any MSI.
            if (fSoftc.serviceThread && !fSoftc.serviceStop) mwWaitWork(kMillisecondScale / kMicrosecondScale);
            else IOSleep(1);
            IOLockLock(lock);
        }
    }
    if (q.current == &node) mwAbortLocked();
    else if (q.cancel(node)) ++q.queueTimeouts;
    const bool ok = node.ok && node.state == MwCmdFinished && epoch == fSoftc.sta.session() &&
        (!node.scan || fSoftc.scanLife.live(node.scanEpoch));
    if (ok) {
        *respSize = reply.length();
        *result = reply.result();
    }
    if (--q.activeUsers == 0) IOLockWakeup(lock, &q.activeUsers, false);
    IOLockUnlock(lock);
    return ok;
}

// pcie.c: cmdrsp_addr_lo/hi are invalidated as ownership returns to the
// host. Nothing in the parser points at this storage after completion.
void
Marvell8897::mwReleaseReplyDma()
{
    hwWrite(MW8897_SCRATCH_4, 0);
    hwWrite(MW8897_SCRATCH_5, 0);
    bzero(fSoftc.rspDma->getBytesNoCopy(), MwCmdUpload);
    __sync_synchronize();
}

// pcie.c:616-642, 1830-1847. The firmware owns the first word
// during this exchange. No stale DIS_AUTO_PS reply may initiate it.
void
Marvell8897::mwCompleteSleepConfirm()
{
    hwWrite(MW8897_CPU_INT_EVENT, MW8897_CPU_INTR_SLEEP_CFM_DONE);
    volatile UInt32 *cookie = (volatile UInt32 *)fSoftc.rspDma->getBytesNoCopy();
    for (int i = 0; i < 100; ++i) { // MWIFIEX_MAX_DELAY_COUNT
        if (*cookie == MW8897_SLEEP_COOKIE) break;
        IODelay(20);
    }
    ++fSoftc.psSleepCfm;
    hwWrite(MW8897_HOST_INT_MASK, MW8897_HOST_INTR_MASK);
    mwPsSetState(MW_PS_SLEEP, "sleep confirm completed");
}

bool
Marvell8897::mwPostCommand(MwCmdNode &n)
{
    MwCmdQueue &q = fSoftc.commands;
    if (q.stopped || (fSoftc.resumeReinit && !fSoftc.resumeInitActive) ||
        fSoftc.radioDegraded || !fSoftc.hwEnabled || !fSoftc.cmdDma || !fSoftc.rspDma)
        return false;
    UInt8 *buf = (UInt8 *)fSoftc.cmdDma->getBytesNoCopy();
    UInt8 *rsp = (UInt8 *)fSoftc.rspDma->getBytesNoCopy();
    const UInt64 cpa = fSoftc.cmdAddr ? fSoftc.cmdAddr : fSoftc.cmdDma->getPhysicalAddress();
    const UInt64 rpa = fSoftc.rspAddr ? fSoftc.rspAddr : fSoftc.rspDma->getPhysicalAddress();
    const UInt32 len = MwCmdPrefix + n.bodyLen;
    if (!buf || !rsp || !cpa || !rpa || len > fSoftc.cmdDma->getLength() ||
        MwCmdUpload > fSoftc.rspDma->getLength()) return false;

    if (mwFwAsleep()) {
        if (!mwWakeCard()) {
            if (fSoftc.wakeFails < 0xffffu) ++fSoftc.wakeFails;
            if (fSoftc.wakeFails >= MW8897_WAKE_FAIL_RESET &&
                (fSoftc.hsOn || fSoftc.autoDsOn || fSoftc.psModeOn))
                mwPsSetState(MW_PS_RECOVERY_REQUIRED, "command wake failed");
            return false;
        }
        fSoftc.wakeFails = 0;
        if (fSoftc.hsOn || fSoftc.autoDsOn || fSoftc.psModeOn)
            mwPsSetState(MW_PS_AWAKE, "command wake");
    }
    if (q.stopped || (fSoftc.resumeReinit && !fSoftc.resumeInitActive)) return false;
    if (n.epoch != fSoftc.sta.session() ||
        (n.scan && !fSoftc.scanLife.live(n.scanEpoch))) return false;
    // cmdevt.c:1120. The last IRQ snapshot may have supplied RX or
    // woken the card between PS admission and posting the confirmation.
    if (n.tag.id == HOSTCMD_PS_MODE_ENH && n.action == MwSleepConfirm &&
        (q.count || fSoftc.psState != MW_PS_SLEEP_CONFIRM ||
         !fSoftc.sta.sleepAllowed(false, fSoftc.irq.pending() != 0,
                                 fSoftc.txPending != 0, fSoftc.refreshPending != 0)))
        return false;
    memset(buf, 0, len);
    *(UInt16 *)buf = (UInt16)len;
    *(UInt16 *)(buf + 2) = MW8897_TYPE_CMD;
    MwHostCmdHdr *h = (MwHostCmdHdr *)(buf + MW8897_INTF_HDR);
    h->command = n.tag.id;
    h->size = (UInt16)(MwCmdHeaderBytes + n.bodyLen);
    h->seq = n.tag.seq;
    if (n.body && n.bodyLen) memcpy(buf + MwCmdPrefix, n.body, n.bodyLen);
    memset(rsp, 0, MwCmdUpload);
    __sync_synchronize();
    n.started = mwAbsMs();
    n.expires = n.started + (n.timeoutMs < MwCmdTimeoutMs ? n.timeoutMs : MwCmdTimeoutMs);
    n.posted = true;
    hwWrite(MW8897_SCRATCH_4, (UInt32)rpa);
    hwWrite(MW8897_SCRATCH_5, (UInt32)(rpa >> 32));
    hwWrite(MW8897_SCRATCH_0, (UInt32)cpa);
    hwWrite(MW8897_SCRATCH_1, (UInt32)(cpa >> 32));
    hwWrite(MW8897_SCRATCH_2, len);
    ++q.issued;
    hwWrite(MW8897_CPU_INT_EVENT, MW8897_CPU_INTR_DOOR_BELL);

    return true;
}

// No command waiter may return while this object still refers to its
// stack node. Timeout leaves only the wire tag quarantined for late DMA.
void
Marvell8897::mwFinishLocked(bool success)
{
    MwCmdQueue &q = fSoftc.commands;
    MwCmdNode *n = q.current;
    if (!n) return;
    if (n->epoch != fSoftc.sta.session()) {
        ++fSoftc.sta.staleCmd;
        success = false;
    }
    n->ok = success;
    q.finish(*n);
    fSoftc.cmdInFlight = 0;
    IOLockWakeup(fSoftc.cmdLock, n, false);
    if (q.fenced || q.stopped) mwCancelPendingLocked();
    else if (q.count) mwSignalWork();
}

void
Marvell8897::mwAbortLocked()
{
    MwCmdQueue &q = fSoftc.commands;
    if (!q.current) return;
    MwCmdNode &n = *q.current;
    if (n.posted) {
        q.retire(n, n.started);
        ++fSoftc.cmdTimeouts;
    }
    ++q.aborted;
    mwFinishLocked(false);
}

bool
Marvell8897::mwCommandBusy()
{
    IOLock *lock = fSoftc.cmdLock;
    if (!lock || !IOLockTryLock(lock)) return true;
    const bool busy = fSoftc.commands.busy();
    IOLockUnlock(lock);
    return busy;
}

// One bounded pass consumes one PCIe snapshot, resolves the previous
// transaction and posts at most one successor. No waiter polls registers.
void
Marvell8897::mwCommandPassLocked(bool probe)
{
    MwCmdQueue &q = fSoftc.commands;
    if (q.stopped || (fSoftc.resumeReinit && !fSoftc.resumeInitActive) ||
        !fSoftc.hwEnabled || fSoftc.radioDegraded || !fSoftc.rspDma) {
        mwAbortLocked();
        mwCancelPendingLocked();
        return;
    }
    const bool poll = probe && (!fSoftc.msi || fSoftc.irq.paused ||
        mwAbsMs() >= fSoftc.irq.nextProbeMs);
    if (poll) fSoftc.irq.nextProbeMs = mwAbsMs() + MW8897_RX_TICK_MS;
    const UInt32 st = mwDispatchPcie(poll);
    if (st == 0xffffffffu) {
        mwAbortLocked();
        mwCancelPendingLocked();
        return;
    }
    if (st & MW8897_HOST_INTR_CMD_DONE) {
        __sync_synchronize();
        const UInt8 *rsp = (const UInt8 *)fSoftc.rspDma->getBytesNoCopy();
        if (q.current) {
            MwCmdNode &n = *q.current;
            MwCmdReply &reply = *n.reply;
            const MwCmdMatch match = reply.capture(rsp, MwCmdUpload, n.tag);
            if (match == MwCmdValid) {
                if (n.tag.id == HOSTCMD_PS_MODE_ENH && n.action == MwSleepConfirm &&
                    fSoftc.psState == MW_PS_SLEEP_CONFIRM && !reply.result())
                    mwCompleteSleepConfirm();
                mwReleaseReplyDma();
                ++q.completed;
                const UInt32 elapsed = (UInt32)(mwAbsMs() - n.started);
                if (elapsed > q.maxLatencyMs) q.maxLatencyMs = elapsed;
                fSoftc.cmdTimeouts = 0;
                if (reply.result()) ++q.fwErrors;
                mwFinishLocked(true);
            } else {
                if (match == MwCmdWrongId) ++q.wrongId;
                else if (match == MwCmdWrongSeq) ++q.wrongSeq;
                else ++q.badLength;
                ++fSoftc.cmdMismatch;
            }
        } else if (q.fenced && q.acceptLate(rsp, MwCmdUpload)) {
            mwReleaseReplyDma();
            fSoftc.cmdTimeouts = 0;
        } else {
            ++q.unsolicited;
            if (!q.fenced) ++fSoftc.psSpurious;
        }
    }
    if (q.current && mwAbsMs() >= q.current->expires) mwAbortLocked();
    if (!q.current && q.count && !q.fenced && !q.stopped) {
        MwCmdNode &next = *q.pending[0];
        if (q.claim(next)) {
            fSoftc.cmdInFlight = 1;
            if (probe) ++q.dispatched;
            if (!mwPostCommand(next)) mwFinishLocked(false);
        }
    }
}

void
Marvell8897::mwServicePcie()
{
    IOLock *lock = fSoftc.cmdLock;
    if (!lock || !IOLockTryLock(lock)) return;
    MwCmdQueue &q = fSoftc.commands;
    bool diagnose = false;
    if (!q.stopped && !fSoftc.resumeReinit && fSoftc.rspDma) {
        mwCommandPassLocked(true);
        if (q.fenced && !q.recoveryPending && mwAbsMs() >= q.recoveryAt) {
            ++q.hardTimeouts;
            q.recoveryPending = true;
            diagnose = true;
        }
    }
    IOLockUnlock(lock);
    if (diagnose) {
        mwTrace("HostCmd timed out");
        mwFreezeCapture("HostCmd timeout");
    }
}
