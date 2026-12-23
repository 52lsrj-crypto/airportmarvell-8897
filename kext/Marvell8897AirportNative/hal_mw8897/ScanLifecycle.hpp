// SPDX-License-Identifier: GPL-2.0-only
#pragma once

// No IOKit dependency. HAL mutations are serialized by cmdLock; readers use
// acquire loads. Epoch is SCAN-only: never invalidate the associated STA.
struct MwScanCompletion {
    unsigned magic, ticket, epoch;
    bool success;
    enum { Magic = 0x4d575343 };
};
struct MwScanLifecycle {
    unsigned epoch, closed, serial, request, requestEpoch;
    unsigned active, activeEpoch, activeTicket, queuedEpoch;
    bool committed, emitted;
    unsigned currentEpoch() const { return __atomic_load_n(&epoch, __ATOMIC_ACQUIRE); }
    bool open() const { return !__atomic_load_n(&closed, __ATOMIC_ACQUIRE); }
    bool live(unsigned e) const { return open() && e == currentEpoch(); }
    unsigned beginRequest() {
        if (!open() || request) return 0;
        if (!++serial) ++serial;
        requestEpoch = currentEpoch();
        request = serial;
        return request;
    }
    void finishRequest(unsigned ticket) { if (request == ticket) request = 0; }
    void disable() {
        __atomic_store_n(&closed, 1u, __ATOMIC_RELEASE);
        __atomic_add_fetch(&epoch, 1u, __ATOMIC_ACQ_REL);
        request = 0;
        // Keep active ownership until its worker exits. Reopening must not
        // reuse scan buffers while the cancelled firmware transaction drains.
    }
    void enable() { __atomic_store_n(&closed, 0u, __ATOMIC_RELEASE); }
    bool queue() {
        if (!open()) return false;
        queuedEpoch = currentEpoch();
        return true;
    }
    bool queuedLive() const { return live(queuedEpoch); }
    bool start(bool attachRequest = true) {
        if (!open() || active) return false;
        activeEpoch = currentEpoch();
        activeTicket = attachRequest && request && requestEpoch == activeEpoch ? request : 0;
        committed = emitted = false;
        __atomic_store_n(&active, 1u, __ATOMIC_RELEASE);
        return true;
    }
    bool activeLive() const {
        return __atomic_load_n(&active, __ATOMIC_ACQUIRE) && live(activeEpoch);
    }
    bool completion(MwScanCompletion &out, bool success) {
        if (!activeLive() || !activeTicket || emitted) return false;
        emitted = true;
        out = { MwScanCompletion::Magic, activeTicket, activeEpoch, success };
        return true;
    }
    void stop() { __atomic_store_n(&active, 0u, __ATOMIC_RELEASE); }
    bool accepts(unsigned ticket, const MwScanCompletion &event) const {
        return ticket && event.magic == MwScanCompletion::Magic &&
            request == ticket && event.ticket == ticket && live(event.epoch);
    }
    // A queued worker can yield to a join, chip gate or key/BA traffic. It
    // must retain its intent, but cannot revive an intent cancelled by off.
    bool retry() const { return queuedLive(); }
};
