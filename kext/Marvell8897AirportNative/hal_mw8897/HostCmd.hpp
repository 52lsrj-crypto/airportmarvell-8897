// Linux mwifiex (cmdevt.c, main.h): Copyright 2011-2020 NXP
// macOS port and integration copyright (c) 2026 Xiufeng-dev
#pragma once

/*
 * Single-STA HostCmd core shared by the IOKit transport and offline replay.
 * See mwifiex/{cmdevt.c,sta_ioctl.c,fw.h,pcie.c}. All queue mutation is
 * under cmdLock. The synchronous caller owns its node and request until it
 * unlinks; the device sees only the dedicated PCIe DMA pair, never a node.
 */
enum {
    MwCmdCapacity = 50,       // ioctl.h MWIFIEX_NUM_OF_CMD_BUFFER
    MwCmdWaitMs = 12000,      // sta_ioctl.c mwifiex_wait_queue_complete
    MwCmdTimeoutMs = 10000,   // main.h MWIFIEX_TIMER_10S
    MwCmdReturn = 0x8000,
    MwCmdIdMask = 0x0fff,
    MwCmdSeqMask = 0x00ff,    // BSS number/type both zero on STA 0
    MwCmdBusBytes = 4,
    MwCmdHeaderBytes = 8,
    MwCmdPrefix = MwCmdBusBytes + MwCmdHeaderBytes,
    MwCmdType = 1,
    MwSleepConfirm = 5,       // fw.h SLEEP_CONFIRM
    MwResponseNeeded = 1,     // fw.h RESP_NEEDED
    MwCmdUpload = 2312,       // main.h MWIFIEX_UPLD_SIZE
};

// fw.h host_cmd_ds_802_11_rssi_info, sta_cmd.c:35 and init.c:82.
// All reserved bytes go on the wire, even for a GET.
struct MwRssiRequest {
    UInt16 action, ndata, nbcn;
    UInt16 reserved[9];
    UInt64 reserved1;
};
static_assert(sizeof(MwRssiRequest) == 32, "RSSI_INFO wire size");

static inline MwRssiRequest mwRssiGet()
{
    enum { DataAvg = 8, BeaconAvg = 8 }; // main.h DEFAULT_{DATA,BCN}_AVG_FACTOR
    MwRssiRequest req = {};
    req.ndata = DataAvg;
    req.nbcn = BeaconAvg;
    return req;
}

struct MwCmdTag {
    UInt16 id, seq;
};

enum MwCmdMatch { MwCmdValid, MwCmdMalformed, MwCmdWrongId, MwCmdWrongSeq };

static inline UInt16 mwCmdWord(const UInt8 *p)
{
    return (UInt16)(p[0] | ((UInt16)p[1] << 8));
}

static inline MwCmdMatch
mwCheckReply(const UInt8 *p, UInt32 available, MwCmdTag tag)
{
    if (!p || available < MwCmdPrefix) return MwCmdMalformed;
    const UInt32 wire = mwCmdWord(p);
    if (wire < MwCmdPrefix || wire > available || wire > MwCmdUpload ||
        mwCmdWord(p + 2) != MwCmdType) return MwCmdMalformed;
    const UInt16 id = mwCmdWord(p + 4);
    const UInt32 inner = mwCmdWord(p + 6);
    if (inner < MwCmdHeaderBytes || inner > wire - MwCmdBusBytes ||
        !(id & MwCmdReturn)) return MwCmdMalformed;
    if ((id & MwCmdIdMask) != tag.id) return MwCmdWrongId;
    if (mwCmdWord(p + 8) != tag.seq) return MwCmdWrongSeq;
    return MwCmdValid;
}

// A caller's response survives lock release, subsequent commands, and nested
// parsing. No large arrays on the kernel stack. Reuse only on explicit send.
class MwCmdReply {
    UInt8 *storage;
    bool valid;
    MwCmdReply(const MwCmdReply &) = delete;
    MwCmdReply &operator=(const MwCmdReply &) = delete;
public:
    MwCmdReply() : storage(NULL), valid(false) {}
    ~MwCmdReply() {
        if (storage) {
            bzero(storage, MwCmdUpload);
            IOFree(storage, MwCmdUpload);
        }
    }
    bool prepare() {
        valid = false;
        if (!storage) storage = (UInt8 *)IOMalloc(MwCmdUpload);
        return storage != NULL;
    }
    MwCmdMatch capture(const UInt8 *dma, UInt32 capacity, MwCmdTag tag) {
        valid = false;
        if (!storage || !dma || capacity < MwCmdPrefix) return MwCmdMalformed;
        const UInt32 length = mwCmdWord(dma);
        if (length < MwCmdPrefix || length > capacity || length > MwCmdUpload)
            return MwCmdMalformed;
        memcpy(storage, dma, length);
        const MwCmdMatch m = mwCheckReply(storage, length, tag);
        valid = m == MwCmdValid;
        return m;
    }
    const UInt8 *data() const { return valid ? storage + MwCmdPrefix : NULL; }
    UInt16 length() const {
        return valid ? (UInt16)(mwCmdWord(storage + 6) - MwCmdHeaderBytes) : 0;
    }
    UInt16 result() const { return valid ? mwCmdWord(storage + 10) : 0xffffu; }
};

enum MwCmdState { MwCmdNew, MwCmdPending, MwCmdCurrent, MwCmdFinished, MwCmdCancelled };
struct MwCmdNode {
    MwCmdTag tag;
    MwCmdState state;
    UInt16 action;
    UInt16 bodyLen;
    const void *body;
    UInt32 timeoutMs;
    bool scan, urgent;
    // The submitting frame stays asleep until detach from both queue and
    // current. All accesses to the node and its reply are under cmdLock.
    MwCmdReply *reply;
    UInt32 epoch, scanEpoch;
    UInt64 started, expires;
    bool posted, ok;
};

struct MwCmdQueue {
    MwCmdNode *pending[MwCmdCapacity];
    MwCmdNode *current;
    UInt32 count, peak;
    UInt32 delegated, inlineRuns, dispatched, aborted;
    bool busy() const { return current || count || fenced || stopped; }
    UInt16 sequence;
    volatile bool stopped;
    // A timed-out node is never kept by address. Only its wire identity
    // remains while ownership of the old DMA transaction is unresolved.
    bool fenced;
    MwCmdTag expired;
    UInt64 recoveryAt;
    UInt32 issued, completed, fwErrors, badLength, wrongId, wrongSeq;
    UInt32 late, unsolicited, cancelled, queueTimeouts, rejected, timeouts;
    UInt32 scanTimeouts, recoveries, hardTimeouts, lastTimeout, lastAction;
    UInt32 lastSeq, maxLatencyMs, activeUsers;
    volatile bool recoveryPending;

    bool enqueue(MwCmdNode &n) {
        if (stopped || fenced || n.state != MwCmdNew ||
            count + (current != NULL) >= MwCmdCapacity) {
            ++rejected;
            return false;
        }
        // Preserve FIFO within each class. Ordinary commands take priority
        // over queued scans, but never preempt the transaction on the wire.
        UInt32 i = count;
        if (n.urgent) {
            for (; i && !pending[i - 1]->urgent; --i) pending[i] = pending[i - 1];
        } else if (!n.scan) {
            for (; i && pending[i - 1]->scan; --i) pending[i] = pending[i - 1];
        }
        pending[i] = &n;
        ++count;
        ++activeUsers;
        if (count + (current != NULL) > peak) peak = count + (current != NULL);
        n.state = MwCmdPending;
        return true;
    }
    void remove(UInt32 i) {
        for (; i + 1 < count; ++i) pending[i] = pending[i + 1];
        pending[--count] = NULL;
    }
    bool claim(MwCmdNode &n) {
        if (current || stopped || fenced || !count || pending[0] != &n)
            return false;
        remove(0);
        current = &n;
        n.state = MwCmdCurrent;
        sequence = (UInt16)((sequence + 1u) & MwCmdSeqMask);
        n.tag.seq = sequence;
        return true;
    }
    bool cancel(MwCmdNode &n) {
        for (UInt32 i = 0; i < count; ++i) {
            if (pending[i] != &n) continue;
            remove(i);
            n.state = MwCmdCancelled;
            ++cancelled;
            return true;
        }
        return false;
    }
    bool finish(MwCmdNode &n) {
        if (current != &n || n.state != MwCmdCurrent) return false;
        n.state = MwCmdFinished;
        current = NULL;
        return true;
    }
    void retire(const MwCmdNode &n, UInt64 sentAt) {
        expired = n.tag;
        fenced = true;
        recoveryAt = sentAt + MwCmdTimeoutMs;
        lastTimeout = n.tag.id;
        lastSeq = n.tag.seq;
        lastAction = n.action;
        ++timeouts;
        if (n.scan) ++scanTimeouts;
    }
    bool acceptLate(const UInt8 *dma, UInt32 capacity) {
        if (!fenced || mwCheckReply(dma, capacity, expired) != MwCmdValid)
            return false;
        ++late;
        ++recoveries;
        fenced = recoveryPending = false;
        return true;
    }
    void firmwareReady() {
        // Only after an actual firmware boot, never a READY register probe.
        if (fenced) ++recoveries;
        fenced = recoveryPending = false;
    }
};

