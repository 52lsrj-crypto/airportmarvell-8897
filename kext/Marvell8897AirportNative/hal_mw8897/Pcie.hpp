// Linux mwifiex (pcie.c, pcie.h): Copyright 2011-2020 NXP
// macOS port and integration copyright (c) 2026 Xiufeng-dev
#pragma once

// PCIe 8897 only. See mwifiex pcie.c mwifiex_reg_8897 and main.h.
// RX has opposite phase at empty. TX has equal phase at empty.
enum {
    MwRxHigh = 50, MwRxLow = 20, // HIGH_RX_PENDING, LOW_RX_PENDING
    MwRxSlots = MwRxHigh + 1,
    MwRingDepth = 32,
    MwTxShift = 16,
    MwPhase = 0x400,
    MwIndex = MwPhase - 1,
    MwTxBits = (MwPhase | MwIndex) << MwTxShift,
};

static inline UInt32 mwTxDistance(UInt32 from, UInt32 to)
{
    from = (from & MwTxBits) >> MwTxShift;
    to = (to & MwTxBits) >> MwTxShift;
    const UInt32 a = from & MwIndex, b = to & MwIndex;
    if (a >= MwRingDepth || b >= MwRingDepth) return MwRingDepth + 1;
    return ((from ^ to) & MwPhase) ? MwRingDepth + b - a :
           b >= a ? b - a : MwRingDepth + 1;
}

struct MwPcie {
    UInt32 messages, wakes, snapshots, tx, rx, events, cmd, invalid;
    UInt32 reclaimed, badTxPtr, badRxPtr, queued, peak, pressure, retries;
    UInt32 txProgress, rxHead, rxTail;
    UInt64 nextProbeMs;
    bool paused;
    bool signalled; // rxSleepLock: MSI action only schedules work

    // One producer (the command dispatcher under cmdLock), one
    // consumer (service thread, outside all transport locks). A slot is
    // returned only after the last reader, including if_input, finishes.
    UInt32 pending() const {
        const UInt32 head = __atomic_load_n(&rxHead, __ATOMIC_ACQUIRE);
        const UInt32 tail = __atomic_load_n(&rxTail, __ATOMIC_ACQUIRE);
        return (tail + MwRxSlots - head) % MwRxSlots;
    }
    bool canCollect() {
        const UInt32 n = pending();
        if (paused && n <= MwRxLow) paused = false;
        if (n == MwRxHigh && !paused) {
            ++pressure;
            paused = true;
        }
        return !paused;
    }
    void publish() {
        const UInt32 depth = pending() + 1;
        if (depth > peak) peak = depth;
        ++queued;
        __atomic_store_n(&rxTail, (rxTail + 1) % MwRxSlots, __ATOMIC_RELEASE);
    }
    void consume() {
        __atomic_store_n(&rxHead, (rxHead + 1) % MwRxSlots, __ATOMIC_RELEASE);
    }
};
