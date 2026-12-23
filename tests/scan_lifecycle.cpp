#include "../kext/Marvell8897AirportNative/hal_mw8897/ScanLifecycle.hpp"
#include <cassert>
#include <cstdio>

int main() {
    unsigned checks = 0;
    auto check = [&](bool value) { assert(value); ++checks; };
    MwScanLifecycle s = {};
    MwScanCompletion e = {};
    check(s.open());
    // Cold initialization must work even before IONetworkInterface enable.
    check(s.start(false));
    auto first = s.beginRequest();
    check(first != 0);
    check(!s.completion(e, true)); // boot scan cannot complete a later UI request
    s.stop();
    check(s.queue());
    check(s.start());
    check(s.completion(e, true));
    check(s.accepts(first, e));
    check(!s.completion(e, true)); // exactly one completion per physical sweep
    s.stop(); s.finishRequest(first);
    check(!s.accepts(first, e));
    // The old worker owns the buffers until it exits, even after fast off/on.
    auto old = s.beginRequest();
    check(s.queue() && s.start());
    unsigned epoch = s.currentEpoch();
    s.disable();
    check(!s.open() && !s.activeLive() && !s.retry());
    check(!s.beginRequest() && !s.queue());
    s.enable();
    auto fresh = s.beginRequest();
    check(fresh && fresh != old && epoch != s.currentEpoch());
    check(!s.start());
    check(!s.completion(e, true));
    check(!s.accepts(fresh, e));
    s.stop();
    check(s.queue() && s.retry());
    check(s.start());
    check(s.completion(e, false)); // failure ends request rather than 20s silence
    check(!e.success && s.accepts(fresh, e));
    s.stop(); s.finishRequest(fresh);
    // A cancelled UI request cannot be completed by its late result.
    auto cancelled = s.beginRequest();
    check(s.queue() && s.start());
    s.finishRequest(cancelled);
    auto next = s.beginRequest();
    check(next && next != cancelled);
    check(s.completion(e, true));
    check(!s.accepts(next, e));
    s.stop();
    check(s.queue() && s.start());
    check(s.completion(e, true)); // empty completed sweep uses success=true too
    check(e.success && s.accepts(next, e));
    s.stop(); s.finishRequest(next);
    // Deferred refresh keeps its epoch, but never revives a cancelled epoch.
    check(s.queue() && s.retry());
    s.disable(); s.enable();
    check(!s.retry());
    check(s.queue() && s.retry());
    check(s.start(false)); // join scan does not steal a UI scan's ticket
    check(!s.completion(e, true));
    s.stop();
    std::printf("PASS scan lifecycle: %u assertions (cold boot, single completion, off/on, old worker, cancellation, failure/empty, deferred retry, join isolation)\n", checks);
}
