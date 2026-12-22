// SPDX-License-Identifier: GPL-2.0-only
// Linux mwifiex (main.c): Copyright 2011-2020 NXP
// macOS port and integration copyright (c) 2026 Xiufeng-dev

#include "Internal.hpp"

void
Marvell8897::hwServiceThreadEntry(void *param, wait_result_t code)
{
    (void)code;
    Marvell8897 *self = (Marvell8897 *)param;
    if (self)
        self->hwServiceLoop();
}

bool
Marvell8897::mwDataAllowed()
{
    return fSoftc.radioUp && !fSoftc.radioDegraded && !fSoftc.resumeReinit &&
        !fSoftc.serviceStop && !fSoftc.restartPending && !fSoftc.linkLostPending &&
        !fSoftc.commands.stopped && !fSoftc.commands.fenced &&
        fSoftc.psState != MW_PS_SLEEP_CONFIRM && fSoftc.psState != MW_PS_WAKE_PENDING &&
        fSoftc.psState != MW_PS_RECOVERY_REQUIRED && !mwEnterpriseBlocked() && fSoftc.sta.dataAllowed();
}

bool
Marvell8897::mwSleepAllowed()
{
    return !mwEnterpriseBlocked() && !fSoftc.joinPending && !fSoftc.assocPending && !fSoftc.addbaPending &&
        !fSoftc.linkLostPending && !fSoftc.hsActPending && !fSoftc.chipGate &&
        fSoftc.sta.sleepAllowed(mwCommandBusy(), fSoftc.irq.pending() != 0, fSoftc.txPending != 0,
            fSoftc.refreshWanted || fSoftc.scanWanted || fSoftc.refreshPending ||
            (fSoftc.ic.ic_flags & IEEE80211_F_BGSCAN));
}

// main.c:248-478. One worker owns normal command dispatch, events, power
// and queue selection. Drop every transport lock before entering the stack.
UInt32
Marvell8897::mwMainProcess()
{
    if (!fSoftc.radioUp || fSoftc.radioDegraded || fSoftc.resumeReinit ||
        fSoftc.commands.stopped || fSoftc.serviceStop || fSoftc.restartPending) return 0;
    UInt32 drained = 0;
    const UInt32 nobuf = fSoftc.rxNoBuf;
    for (unsigned round = 0; round < MW8897_RX_ROUNDS; ++round) {
        mwServicePcie();
        if (fSoftc.resumeReinit || fSoftc.commands.stopped || fSoftc.serviceStop ||
            fSoftc.linkLostPending || fSoftc.radioDegraded) break;
        const UInt32 n = hwPollRx();
        drained += n;
        if (mwEnterpriseActive()) mwServiceEnterprise();
        mwRunTx();
        if (fSoftc.rxNoBuf != nobuf || n < MW8897_MAX_TXRX_BD) break;
    }
    if (fSoftc.resumeReinit || fSoftc.commands.stopped || fSoftc.serviceStop ||
        fSoftc.radioDegraded || fSoftc.restartPending) return drained;
    if (fSoftc.linkLostPending) {
        if (!fSoftc.cmdInFlight) mwHandleLinkLost();
        return drained;
    }
    const UInt32 retire = __atomic_load_n(&fSoftc.retireEpoch, __ATOMIC_ACQUIRE);
    if (retire && !fSoftc.cmdInFlight && !fSoftc.commands.fenced) {
        const UInt32 gate = mwChipTake(&fSoftc, MW_GATE_ASSOC, 0, "cancel-assoc");
        if (gate) {
            UInt32 expected = retire;
            if (__atomic_compare_exchange_n(&fSoftc.retireEpoch, &expected, 0u, false,
                                             __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE) &&
                fSoftc.sta.active(retire) && fSoftc.assocAid) {
                mwWpaSetPort(false);
                if (mwDeauthCurrent()) ++fSoftc.retireCount;
                else ++fSoftc.retireErrors;
            }
            mwChipPut(&fSoftc, gate);
        }
    }
    if (!fSoftc.sta.closing && fSoftc.sta.rxEpoch == fSoftc.sta.session())
        mwRxReorService();
    // New commands, link changes and pending STA events outrank scanning
    // and sleep confirmation. Do not wait on a chip gate owned by a caller.
    if (mwCommandBusy()) return drained;
    if (fSoftc.sta.controlPending()) mwStaService();
    if (fSoftc.addbaPending && fSoftc.assocAid && !fSoftc.cmdInFlight &&
        !fSoftc.resumeReinit && !fSoftc.linkLostPending) mwHandleAddba();
    if (fSoftc.txBaOn && fSoftc.txHt && fSoftc.assocAid && !fSoftc.cmdInFlight &&
        !fSoftc.sta.ba.pending && !fSoftc.txBaDead && !fSoftc.resumeReinit && !fSoftc.linkLostPending &&
        !fSoftc.chipGate && !fSoftc.bgScanActive && !fSoftc.extScanRunning &&
        !fSoftc.joinPending && !fSoftc.assocPending && !fSoftc.addbaPending) {
        const UInt32 want = mwTxBaCandidates(fSoftc.sta.ba.seen, fSoftc.sta.ba.done,
                                              fSoftc.sta.ba.unavailable(mwAbsMs()));
        UInt8 victim;
        const UInt32 admitted = want & fSoftc.sta.ba.admitted;
        const UInt8 next = mwBaPlan(fSoftc.txWmm, admitted ? admitted : want, fSoftc.sta.ba.live,
                                    fSoftc.sta.streamLimit(), victim);
        if (next < 8) {
            const UInt32 token = mwChipTake(&fSoftc, MW_GATE_TXBA, 0, "txba");
            if (token) {
                MwBaSession &ba = fSoftc.sta.ba;
                if (victim == 8) mwSendTxAddba(next);
                else if (ba.failed & (1u << (victim + 8))) {
                    // Old stream still owns capacity. Keep the candidate
                    // eligible when a peer DELBA frees that capacity.
                    ++ba.conflicts;
                    ba.retryAfter[next] = mwAbsMs() + 2000;
                } else {
                    ba.replacement[victim] = next;
                    ba.replacing |= 1u << victim;
                    ba.request(victim, true);
                }
                mwChipPut(&fSoftc, token);
            }
        }
    }
    // Observe this tick's RX before acting on the previous timestamp.
    if (!fSoftc.linkLostPending && !fSoftc.resumeReinit && !mwCommandBusy()) {
        mwScheduleScan();
        mwPsTick();
    }
    return drained;
}

/*
 * Drain the RX and event rings for the lifetime of the driver.
 *
 * Why a thread and not an IOTimerEventSource: the collected frame goes through
 * ieee80211_input() -> if_input() -> DLIL, which may sleep, and the workloop
 * must never be blocked on that. iwn runs its RX in thread context too.
 *
 * Each pass is bounded to 32 RX descriptors. Every iteration yields via
 * IOSleep or a private timed sleep, including under sustained traffic.
 */
void
Marvell8897::hwServiceLoop()
{
    MWLOG("service: thread started (tick=%u ms)", (unsigned)MW8897_RX_TICK_MS);
    fSoftc.serviceStartMs = mwAbsMs();

    while (!fSoftc.serviceStop) {
        const UInt32 submitted = fSoftc.txSent;
        const UInt32 drained = mwMainProcess();
        const bool bulkRx = drained >= 2;
        fSoftc.rxIdleTicks = drained ? 0 : fSoftc.rxIdleTicks + 1;
        /*
         * Keep one synthetic beacon per second flowing for the associated AP.
         * The firmware is fullmac and never hands the host the real beacons, so
         * without this WCL never reports FirstBeacon/ConnectComplete (airportd
         * left the network ~8 s after a fully successful WPA2 handshake) and
         * the LQM/BEACON_INFO polls afterwards have nothing to read.
         */
        if (fSoftc.radioUp && !fSoftc.radioDegraded && fSoftc.assocAid != 0 &&
            fSoftc.ic.ic_state == IEEE80211_S_RUN && fSoftc.ic.ic_bss != NULL) {
            static UInt64 lastAssocBeaconMs;
            const UInt64 nowBeaconMs = mwAbsMs();
            if (nowBeaconMs - lastAssocBeaconMs >= 1000) {
                lastAssocBeaconMs = nowBeaconMs;
                mwFeedCachedBeacon();
            }
        }
        if (fSoftc.radioUp && !fSoftc.radioDegraded && !fSoftc.cmdInFlight) {

            if (fSoftc.frzProbeMs != 0 && fSoftc.frzProbeN < 8 &&
                !fSoftc.resumeReinit &&
                fSoftc.serviceStartMs != 0) {
                if (fSoftc.frzProbeNextMs == 0)
                    fSoftc.frzProbeNextMs = fSoftc.serviceStartMs +
                                            (UInt64)fSoftc.frzProbeMs;
                const UInt64 nowMs = mwAbsMs();
                if (nowMs >= fSoftc.frzProbeNextMs) {
                    const bool moving = fSoftc.assocAid != 0 && fSoftc.rxFrames > 0;
                    const bool overdue = fSoftc.frzProbeN == 0 &&
                        nowMs >= fSoftc.serviceStartMs +
                                  (UInt64)fSoftc.frzProbeMs * 3u;
                    if (moving || overdue) {
                        fSoftc.frzProbeN++;
                        fSoftc.frzProbeNextMs = nowMs +
                                                (UInt64)fSoftc.frzProbeMs;
                        mwFreezeCapture(moving ? "probe (healthy, moving data)"
                                               : "probe (timeout, no traffic)");
                    }
                }
            }
            /*
             * fwdumptest=<ms>: run the firmware dump once on a HEALTHY chip, N ms
             * after the service thread starts. The point is to prove the protocol
             * plumbing (byte window, handshake, publishing, file) before it is
             * needed on a wedged chip, where a mistake would be indistinguishable
             * from the wedge itself.
             */
            if (fSoftc.fwDumpTestMs != 0 && !fSoftc.fwDumpTestDone &&
                !fSoftc.resumeReinit &&
                fSoftc.serviceStartMs != 0 &&
                mwAbsMs() - fSoftc.serviceStartMs >= (UInt64)fSoftc.fwDumpTestMs) {
                fSoftc.fwDumpTestDone = true;
                mwFwDumpCapture("fwdumptest (healthy)");
            }
            /*
             * memprobetest=<ms>: run the 0x0086 probe once on a HEALTHY chip.
             *
             * Same reasoning as fwdumptest: prove the command, the payload and
             * the address table while everything still works, so that a wedged
             * capture cannot be mistaken for a broken probe. Healthy, [0] must
             * read 0xE59FF01C (the vector instruction 1c f0 9f e5).
             */
            if (fSoftc.memProbeTestMs != 0 && !fSoftc.memProbeTestDone &&
                !fSoftc.resumeReinit &&
                fSoftc.serviceStartMs != 0 &&
                mwAbsMs() - fSoftc.serviceStartMs >=
                    (UInt64)fSoftc.memProbeTestMs) {
                fSoftc.memProbeTestDone = true;
                mwMemProbe("memprobetest (healthy)", true);
            }

            if (fSoftc.frzStallSec != 0 && fSoftc.frzStallN < 2 &&
                !fSoftc.resumeReinit &&
                fSoftc.assocAid != 0 && fSoftc.rxFrames > 0 &&
                fSoftc.rxProgressAbsMs != 0) {
                const UInt64 stalledFor = mwAbsMs() - fSoftc.rxProgressAbsMs;
                if (fSoftc.frzStallNextMs == 0 &&
                    stalledFor >= (UInt64)fSoftc.frzStallSec * 1000u)
                    fSoftc.frzStallNextMs = mwAbsMs();
                /*
                 * Spaced, not back-to-back: two captures in the same tick say
                 * nothing about whether a wedged firmware hands out a stable
                 * image. Taking them N seconds apart does - identical bytes
                 * would mean the read is a real snapshot of stuck memory.
                 */
                if (fSoftc.frzStallNextMs != 0 && mwAbsMs() >= fSoftc.frzStallNextMs) {
                    fSoftc.frzStallN++;
                    fSoftc.frzStallNextMs = mwAbsMs() +
                                            (UInt64)fSoftc.frzStallSec * 1000u;
                    MWLOG("rx: no progress for %u s - diagnostic capture #%u",
                          (unsigned)(stalledFor / 1000u),
                          (unsigned)fSoftc.frzStallN);
                    mwFreezeCapture("RX stalled (diagnostic)");
                }
            }

            if (fSoftc.resumeReinit &&
                ((UInt32)mwAbsMs() - fSoftc.resumeAtMs) > 5000u) {
                const UInt32 rgate = mwChipTake(&fSoftc, MW_GATE_BOOT, 2000,
                                                "resume");
                if (rgate == 0) {
                    MWLOG("pm: resume init waiting for the chip gate (held by %s)",
                          mwGateName(fSoftc.gateOwner));
                } else {
                    fSoftc.resumeInitActive = 1;
                    MWLOG("pm: resume init on the service thread (attempt %u)",
                          (unsigned)fSoftc.resumeTries + 1u);
                    /*
                     * One recovery entry point: transport (BAR restore,
                     * memory/bus master), firmware cookie, then either the
                     * alive path (no re-download, no phase reset) or the full
                     * cold path (fw + rings + HW spec + MAC_CONTROL + scan).
                     */
                    const bool ok = mwRecover(MW_REC_T_RESUME);
                    fSoftc.resumeInitActive = 0;
                    if (ok) {
                        hwWrite(MW8897_HOST_INT_MASK, MW8897_HOST_INTR_MASK);
                        fSoftc.resumeReinit = 0;
                        MWLOG("pm: re-init done, state=%s aps=%u",
                              mwRecName(fSoftc.recoveryState), fSoftc.scanAps);
                    } else if (++fSoftc.resumeTries >= 3u) {
                        /*
                         * Never hand a half-initialised firmware to the
                         * association path: keep the radio down for this boot.
                         */
                        fSoftc.resumeReinit = 0;
                        fSoftc.radioDegraded = true;
                        fSoftc.scanDone = true;
                        fSoftc.joinPending = 0;
                        fSoftc.assocPending = 0;
                        ieee80211_set_link_state(&fSoftc.ic, LINK_STATE_DOWN);
                        hwWrite(MW8897_HOST_INT_MASK, MW8897_HOST_INTR_MASK);
                        MWLOG("pm: resume re-init gave up after 3 attempts - "
                              "radio left down");
                    } else {
                        MWLOG("pm: resume re-init failed, retrying next tick");
                    }
                    mwChipPut(&fSoftc, rgate);
                }
            }
            MwSta &sta = fSoftc.sta;
            if (!fSoftc.assocAid || !fSoftc.enabled || fSoftc.resumeReinit ||
                fSoftc.linkLostPending || sta.closing || sta.paused || sta.scan ||
                fSoftc.joinPending || fSoftc.assocPending || mwEnterpriseBlocked()) {
                sta.baWatch.reset();
                sta.linkWatch.reset();
                sta.progressFault = 0;
            } else {
                const UInt64 now = mwAbsMs();
                const bool tx = fSoftc.txWr != fSoftc.txRd;
                const bool rx = (fSoftc.rxWr ^ fSoftc.rxRd) != MW8897_RX_WRAP_BIT;
                sta.progressFault = sta.linkWatch.observe(now, fSoftc.txRd, fSoftc.txReclaims,
                    tx, fSoftc.rxRd, fSoftc.rxFrames, rx, MW8897_TXBA_KILL_MS);
                const UInt32 fault = sta.baWatch.observe(now, fSoftc.txRd, fSoftc.txReclaims,
                    tx, fSoftc.rxRd, fSoftc.rxFrames, rx, MW8897_TXBA_KILL_MS);
                // A stuck RX consumer belongs to PCIe recovery, not TX BA.
                const UInt32 affected = sta.ba.live & ~sta.ba.guarded &
                    (fault == 1 ? 0xffu : fault == 3 ? sta.baWatch.tids : 0u);
                if (affected && !fSoftc.cmdInFlight && !fSoftc.chipGate) {
                    sta.baFault = fault;
                    sta.baAffected = affected;
                    sta.ba.guarded |= affected;
                    sta.ba.blocked |= affected;
                    ++fSoftc.txBaKills;
                    for (UInt8 t = 0; t < 8; ++t)
                        if (affected & (1u << t)) sta.ba.request(t, true);
                    sta.baWatch.reset();
                    mwTrace("txba recovery queued");
                    mwFreezeCapture("TX BA progress timeout");
                }
            }
        }

        {

            const UInt64 nows2 = mwAbsMs();
            const bool idleState = (fSoftc.ic.ic_state == IEEE80211_S_RUN ||
                                    fSoftc.ic.ic_state == IEEE80211_S_SCAN);
            const bool holdClear = (fSoftc.joinHoldUntil == 0) ||
                                   (nows2 >= fSoftc.joinHoldUntil);
            if (fSoftc.enabled && !fSoftc.radioDegraded && !fSoftc.cmdInFlight &&
                fSoftc.assocAid == 0 && !fSoftc.joinPending &&
                fSoftc.ic.ic_des_esslen && (!fSoftc.expiredJoin ||
                fSoftc.expiredJoin != fSoftc.joinGeneration) &&
                !fSoftc.assocPending && idleState && holdClear &&
                fSoftc.noAssocRetries < MW8897_NOASSOC_MAX) {
                if (fSoftc.noAssocSinceMs == 0) {
                    fSoftc.noAssocSinceMs = nows2;
                } else if (nows2 >= fSoftc.noAssocSinceMs &&
                           (nows2 - fSoftc.noAssocSinceMs) >= MW8897_NOASSOC_MS) {
                    fSoftc.noAssocSinceMs = nows2;
                    fSoftc.noAssocRetries++;
                    MWLOG("link: no association for %u ms in state %d - restarting "
                          "the join (#%u/%u)", (unsigned)MW8897_NOASSOC_MS,
                          (int)fSoftc.ic.ic_state,
                          (unsigned)fSoftc.noAssocRetries,
                          (unsigned)MW8897_NOASSOC_MAX);
                    mwTrace("no-assoc rejoin");
                    if (fSoftc.ic.ic_state != IEEE80211_S_SCAN)
                        ieee80211_new_state(&fSoftc.ic, IEEE80211_S_SCAN, -1);
                    if (!hwStartJoinThread())
                        MWLOG("link: join thread refused to start");
                }
            } else if (fSoftc.assocAid != 0 || !idleState) {
                fSoftc.noAssocSinceMs = 0;
            }
        }
        // Counter publication and traffic budgets must not depend on
        // how often a busy RX thread wakes.
        const UInt64 serviceNow = mwAbsMs();
        if (serviceNow >= fSoftc.creditNextMs) {
            fSoftc.creditNextMs = serviceNow + 1000;
            fSoftc.txBudget = MW8897_TX_BUDGET;

            if (fSoftc.eapolBudget < MW8897_EAPOL_BUDGET)
                fSoftc.eapolBudget = MW8897_EAPOL_BUDGET;
        }
        mwLinkService();
        /*
         * Chunked ITCM scan (memscan=1): one chunk per tick while the link is
         * quiet. Outside the RSSI block on purpose - its pacing is the absolute
         * clock, not the poll interval.
         */
        mwMemScanTick();
        /*
         * PSM probe: one host-memory read per tick, no device access.
         *
         * The COOKIE is what the firmware writes when it dozes; anything other
         * than FW_AWAKE_COOKIE means "asleep right now". Two counters, because
         * the ratio is the answer: a link that is asleep for most ticks cannot
         * carry a bulk transfer however good the PHY negotiation was, and it
         * explains high RTT. Diagnostic only - nothing here changes state.
         */
        if (fSoftc.sleepCookie != NULL && fSoftc.assocAid != 0) {
            if (mwFwAsleep()) {
                fSoftc.psAsleepTicks++;
                if (fSoftc.psAsleepTicks == 1 && fSoftc.psAsleepLogs < 4) {
                    fSoftc.psAsleepLogs++;
                    MWLOG("psm: firmware reported asleep (cookie=0x%08x); "
                          "sampling per tick from now on",
                          fSoftc.sleepCookie
                            ? *(volatile UInt32 *)fSoftc.sleepCookie->getBytesNoCopy()
                            : 0);
                }
            } else {
                fSoftc.psAwakeTicks++;
            }
        }

        if (fSoftc.assocAid != 0 && fSoftc.assocDoneMs != 0 &&
            !fSoftc.cmdInFlight && mwWpaActive() && !mwEnterpriseActive() &&
            fSoftc.ic.ic_bss != NULL && !fSoftc.ic.ic_bss->ni_port_valid) {
            const UInt64 nows = mwAbsMs();
            if (nows >= fSoftc.assocDoneMs &&
                (nows - fSoftc.assocDoneMs) >= MW8897_WPA_STALL_MS) {
                if (fSoftc.wpaStall < 3) {
                    fSoftc.wpaStall++;

                    if (fSoftc.rxFrames == fSoftc.rxFramesAtAssoc) {
                        fSoftc.rxDeadAssocs++;
                        if (fSoftc.rxDeadAssocs >= MW8897_RXDEAD_ASSOC_MAX &&
                            fSoftc.joinHoldUntil == 0) {
                            fSoftc.joinHoldUntil = mwAbsMs() + MW8897_JOIN_HOLD_MS;
                            MWLOG("link: %u associations in a row received nothing - "
                                  "pausing the re-join for %u s so the AP can drop "
                                  "its stale station entry",
                                  (unsigned)fSoftc.rxDeadAssocs,
                                  (unsigned)(MW8897_JOIN_HOLD_MS / 1000));
                            mwTrace("rejoin hold");
                        }
                    } else {
                        fSoftc.rxDeadAssocs = 0;
                    }

                    mwWpaRetryWithFileKey();
                    if (fSoftc.wpaStallLogs < 4) {
                        fSoftc.wpaStallLogs++;
                        MWLOG("wpa: port still closed %u ms after association - the "
                              "handshake is stuck; deauth so the join can retry",
                              (unsigned)MW8897_WPA_STALL_MS);
                        mwTrace("wpa stall: deauth");
                    }
                    const UInt32 sg = mwChipTake(&fSoftc, MW_GATE_PROBE, 3000,
                                                 "wpa-stall");
                    if (sg != 0) {
                        (void)mwDeauthCurrent();
                        mwChipPut(&fSoftc, sg);
                    }
                }
                /* The next association sets a fresh deadline. */
                fSoftc.assocDoneMs = nows;
            }
        }
        if (fSoftc.radioUp && !fSoftc.radioDegraded && !fSoftc.resumeReinit &&
            fSoftc.txRing && !fSoftc.commands.stopped) {
            if (fSoftc.irq.txProgress != fSoftc.txReclaims) {
                fSoftc.irq.txProgress = fSoftc.txReclaims;
                fSoftc.txStallTicks = 0;
                fSoftc.txStalled = false;
            } else if (!mwTxBdEmpty(fSoftc.txRd)) {
                if (++fSoftc.txStallTicks >= 250) {
                    fSoftc.txStallTicks = 0;
                    if (!fSoftc.txStalled) {
                        fSoftc.txStalled = true;
                        if (fSoftc.txStallLogs < 8) {
                            fSoftc.txStallLogs++;
                            MWLOG("tx: read pointer frozen with frames outstanding "
                                  "(rd=0x%08x wr=0x%08x sent=%u)",
                                  fSoftc.txRd, fSoftc.txWr,
                                  (unsigned)fSoftc.txSent);
                        }
                        /*
                         * Safety net for the conditional wake above.
                         *
                         * The DNLD_RDY doorbell is now written without the
                         * 200 us settle that used to precede it. If the firmware
                         * was dozing and the cookie did not say so, the frames
                         * sit in the ring until this tick notices the read
                         * pointer has not moved for a second. Re-ringing the
                         * same doorbell is idempotent (mwifiex does exactly this
                         * when it re-sends DNLD_RDY for a full ring,
                         * pcie.c:1510-1515) and bounded per boot, so a firmware
                         * that has genuinely stopped cannot make this spin.
                         */
                        if (fSoftc.txStallKicks < 8) {
                            fSoftc.txStallKicks++;
                            hwWrite(MW8897_CPU_INT_EVENT, MW8897_CPU_INTR_DNLD_RDY);
                            MWLOG("tx: re-rang DNLD_RDY for the frozen ring (%u/8)",
                                  (unsigned)fSoftc.txStallKicks);
                        }
                    }
                }
            } else {
                fSoftc.txStallTicks = 0;
            }
        }

        if (fSoftc.assocAid != 0 && fSoftc.enabled && !fSoftc.cmdInFlight) {
            if (fSoftc.rxWr != fSoftc.rxWrLast ||
                fSoftc.rxFrames != fSoftc.rxFramesAtProgress) {
                fSoftc.rxWrLast = fSoftc.rxWr;
                fSoftc.rxProgressAbsMs = mwAbsMs();
                fSoftc.txAtRxProgress = fSoftc.txSent;
                fSoftc.rxFramesAtProgress = fSoftc.rxFrames;
                fSoftc.rxDeadAssocs = 0;
                fSoftc.rxStallTicks = 0;
                fSoftc.rxStallStreak = 0;
                fSoftc.rxTxAtStall = fSoftc.txSent;
            } else if (++fSoftc.rxStallTicks >= 125) {
                /*
                 * Only act when frames are actually pending: a single TX
                 * (mDNS/ARP) on an otherwise idle link must not be read as a
                 * stall.
                 */

                if (fSoftc.sta.progressFault && fSoftc.txSent > fSoftc.rxTxAtStall + 8 &&
                    fSoftc.rxResyncs < 600) {
                    /*
                     * Two levels. The cheap one only republishes the read
                     * pointer, which cannot corrupt descriptors the firmware
                     * currently owns; the full re-arm rewrites all 32 and is
                     * reserved for a stall that survives it. MAC_CONTROL is the
                     * last resort.
                     */
                    fSoftc.rxStallStreak++;
                    if (!fSoftc.rxAuto) {
                        /* rxauto=0: capture the pristine stall, touch nothing. */
                        fSoftc.rxHeld++;
                    } else if (fSoftc.rxStallStreak >= 6) {
                        mwRxEscalate();
                    } else if (fSoftc.rxStallStreak % 2 == 1) {
                        mwRxNudge();
                    } else {
                        mwRxResync();
                    }
                } else {
                    fSoftc.rxStallTicks = 0;      /* idle link, nothing pending */
                    fSoftc.rxTxAtStall = fSoftc.txSent;
                }
            }
        }

        {
            const bool dlEligible =
                fSoftc.assocAid != 0 && fSoftc.enabled && !fSoftc.radioDegraded &&
                !fSoftc.cmdInFlight && !fSoftc.joinPending && !fSoftc.assocPending &&
                fSoftc.dataLostCount < MW8897_DATA_LOST_MAX;
            if (!dlEligible)
                fSoftc.dataLostProbeMs = 0;
        }
        if (fSoftc.assocAid != 0 && fSoftc.enabled && !fSoftc.radioDegraded &&
            !fSoftc.cmdInFlight && !fSoftc.joinPending && !fSoftc.assocPending &&
            fSoftc.dataLostCount < MW8897_DATA_LOST_MAX) {
            const UInt64 nowd = mwAbsMs();
            /*
             * 60 s traffic snapshots. Both the "died mid-traffic" and the
             * "long dead" tests are expressed as rates over this window, so an
             * idle-but-healthy link (a couple of mDNS/ARP frames a minute) never
             * qualifies, while anything the user would call "using the network"
             * does.
             */
            if (fSoftc.slowSampleMs == 0 ||
                (nowd >= fSoftc.slowSampleMs &&
                 (nowd - fSoftc.slowSampleMs) >= 60000u)) {
                fSoftc.slowSampleMs   = nowd;
                fSoftc.slowRxFrames   = fSoftc.rxFrames;
                fSoftc.slowTxSent     = fSoftc.txSent;
            }
            const UInt32 txLastMin = fSoftc.txSent - fSoftc.slowTxSent;
            /* Frames that arrived between the last snapshot and the moment RX
             * stopped - i.e. was this link carrying traffic when it died? */
            const UInt32 rxBeforeFreeze =
                (fSoftc.rxFramesAtProgress >= fSoftc.slowRxFrames)
                    ? (fSoftc.rxFramesAtProgress - fSoftc.slowRxFrames) : 0;

            const bool frozen = (fSoftc.rxProgressAbsMs != 0) &&
                                (nowd >= fSoftc.rxProgressAbsMs);
            const UInt64 frozenMs = frozen ? (nowd - fSoftc.rxProgressAbsMs) : 0;
            const bool quiet = (fSoftc.dataLostAtMs == 0) ||
                               ((nowd >= fSoftc.dataLostAtMs) &&
                                ((nowd - fSoftc.dataLostAtMs) >= MW8897_DATA_LOST_QUIET_MS));

            if (!frozen)
                fSoftc.dataLostProbeMs = 0;   /* RX moved: no window open */

            const char *reason = NULL;
            bool slowReason = false;
            if (frozen && frozenMs >= MW8897_DATA_LOST_MS && fSoftc.dataLostProbeMs == 0) {
                /* Phase A: start measuring the submission rate. */
                fSoftc.dataLostProbeMs = nowd;
                fSoftc.dataLostProbeTx = fSoftc.txSent;
            }
            /*
             * `frozenMs >= MW8897_DATA_LOST_MS` is the fix14 guard: the window
             * may only be judged while the freeze that opened it is still the
             * current one. Without it a stale timestamp plus a drift-free burst
             * counter produced a declaration at 28 ms of freeze.
             */

            if (frozen && frozenMs >= MW8897_DATA_LOST_MS &&
                fSoftc.dataLostProbeMs != 0 &&
                fSoftc.dataLostProbeMs >= fSoftc.rxProgressAbsMs &&
                (nowd - fSoftc.dataLostProbeMs) >= MW8897_DATA_LOST_PROBE_MS) {
                const UInt32 burst = fSoftc.txSent - fSoftc.dataLostProbeTx;
                if (burst >= MW8897_DATA_LOST_PROBE_TX) {
                    reason = "bulk transfer died";
                } else {
                    /* Idle, not dead at this rate: slide the window. */
                    fSoftc.dataLostProbeMs = nowd;
                    fSoftc.dataLostProbeTx = fSoftc.txSent;
                }
            }
            if (reason == NULL && frozen && frozenMs >= MW8897_DATA_LOST_MID_MS &&
                rxBeforeFreeze >= MW8897_DATA_LOST_MID_RX &&
                txLastMin >= MW8897_DATA_LOST_MID_TX) {
                reason = "traffic stopped";
            }
            if (reason == NULL && frozen && frozenMs >= MW8897_DATA_LOST_SLOW_MS &&
                txLastMin >= MW8897_DATA_LOST_SLOW_TX && !fSoftc.dataLostSlowDone) {
                reason = "long dead link";
                slowReason = true;
            }

            if (reason == NULL && frozen && frozenMs >= MW8897_DATA_LOST_IDLE_MS &&
                txLastMin >= 1 && !fSoftc.dataLostIdleDone) {
                reason = "RX silent (last resort)";
                fSoftc.dataLostIdleDone = 1;
            }

            if (reason != NULL && quiet && fSoftc.sta.progressFault) {
                fSoftc.dataLostCount++;
                fSoftc.dataLostAtMs = nowd;
                fSoftc.dataLostProbeMs = 0;
                if (slowReason)
                    fSoftc.dataLostSlowDone = 1;
                MWLOG("link: %s (RX frozen %u ms, %u frames in, %u out/min, "
                      "wr=0x%x rd=0x%x cmd.timeouts=%u) - rebuilding the link (#%u/%u)",
                      reason, (unsigned)frozenMs, (unsigned)rxBeforeFreeze,
                      (unsigned)txLastMin, fSoftc.rxWr, fSoftc.rxRd,
                      (unsigned)fSoftc.cmdTimeouts,
                      (unsigned)fSoftc.dataLostCount,
                      (unsigned)MW8897_DATA_LOST_MAX);
                mwTrace("data link lost: rebuild");
                /*
                 * Before anything rebuilds: the chip state as it was found.
                 * mwFreezeCapture() now does the 0x0086 probe, the ASPM
                 * survey, the ITCM capture and the 0xCF4 dump in that order,
                 * so there is exactly one place that decides what a capture is.
                 */
                mwFreezeCapture(reason);
                mwHandleLinkLost();

                if (fSoftc.restartEnabled && !fSoftc.restartPending &&
                    fSoftc.restarts < MW8897_MAX_RESTARTS) {
                    if (fSoftc.dataLostRxWrValid != 0 &&
                        fSoftc.rxWr == fSoftc.dataLostRxWr) {
                        fSoftc.dataLostEscalations++;
                        MWLOG("link: RX still at 0x%x after the previous rebuild - "
                              "escalating (#%u)", fSoftc.rxWr,
                              (unsigned)fSoftc.dataLostEscalations);
                        mwTrace("escalate: fw restart");
                        mwStartRestart(MW_RST_TRIG_DATALOSS,
                                       "RX still frozen after the rebuild");
                    }
                    fSoftc.dataLostRxWr = fSoftc.rxWr;
                    fSoftc.dataLostRxWrValid = 1;
                }
            }
        }
        if (serviceNow >= fSoftc.statusNextMs) {
            fSoftc.statusNextMs = serviceNow + 2000;
            mwPublishStatus();
        }
        /*
         * Pointer history for the freeze snapshot: one sample every ~250 ms.
         * 64 samples cover the ~16 s before a freeze, which is the window in
         * which the ring write pointer stops moving.
         */
        if (++fSoftc.frzSampleTicks >= 63) {
            fSoftc.frzSampleTicks = 0;
            mwFreezeSample();
        }

        if (fSoftc.radioUp && fSoftc.dev != NULL) {
            if (++fSoftc.fwCheckTicks >= 1000) {
                fSoftc.fwCheckTicks = 0;
                const UInt32 fws = hwRead(MW8897_SCRATCH_3);
                if (fws != MW8897_FIRMWARE_READY && fws != 0xffffffffu) {
                    fSoftc.fwDeadCount++;
                    if (fSoftc.fwDeadLogs < 4) {
                        fSoftc.fwDeadLogs++;
                        MWLOG("fw: SCRATCH_3=0x%08x is not READY - the chip lost "
                              "its firmware (power transition?); scans and joins "
                              "cannot work until it is restarted",
                              fws);
                        mwTrace("fw lost");
                    }
                }
            }
        }

        fSoftc.msNow = (UInt32)serviceNow;
        if (fSoftc.rxWr != fSoftc.rxWrLast2) {
            fSoftc.rxWrLast2 = fSoftc.rxWr;
            fSoftc.rxProgressMs = fSoftc.msNow;
            fSoftc.txAtStallStart = fSoftc.txSent;
            fSoftc.rxDeadS = 0;
        }
        if (fSoftc.assocAid != 0 && fSoftc.enabled && !fSoftc.restartPending &&
            fSoftc.restarts < MW8897_MAX_RESTARTS &&
            (fSoftc.msNow - fSoftc.rxProgressMs) > 30000 &&
            fSoftc.sta.progressFault &&
            fSoftc.sta.linkWatch.observe(mwAbsMs(), fSoftc.txRd, fSoftc.txReclaims,
                fSoftc.txWr != fSoftc.txRd, fSoftc.rxRd, fSoftc.rxFrames,
                (fSoftc.rxWr ^ fSoftc.rxRd) != MW8897_RX_WRAP_BIT, 30000)) {

            if (fSoftc.rxDeadS++ == 0) {
                MWLOG("rx: wedged for 30 s (rx.wr=0x%x tx=%u) - reboot needed; "
                      "radio restart %s", fSoftc.rxWr, (unsigned)fSoftc.txSent,
                      fSoftc.restartEnabled ? "attempting"
                                            : "disabled (mw8897.restart=1 enables it)");

                mwTrace("rx wedged");
            }
            mwStartRestart(MW_RST_TRIG_WATCHDOG, "rx wedged 30 s, TX still going");
        }
        // cmdevt.c timeout and wake failures use the platform restart worker.
        if (fSoftc.restartEnabled && !fSoftc.restartPending &&
            fSoftc.restarts < MW8897_MAX_RESTARTS) {
            if ((fSoftc.commands.recoveryPending || fSoftc.radioDegraded) && fSoftc.resetMode != 4) {
                mwStartRestart(MW_RST_TRIG_CMD_TIMEOUT,
                               "command channel recovery required");
            } else if (fSoftc.wakeFails >= MW8897_WAKE_FAIL_RESET) {
                mwStartRestart(MW_RST_TRIG_WAKE,
                               "firmware stopped answering wakeups");
            }
        }
        if (fSoftc.chipGate && mwAbsMs() - fSoftc.gateSinceAbs > MW8897_GATE_TIMEOUT_MS)
            fSoftc.sta.abortScan = 1;
        // main.c more_task_flag. Yield after bounded work. A busy gate,
        // stalled ring or exhausted budget cannot spin the worker.
        const bool online = !fSoftc.serviceStop && fSoftc.enabled && fSoftc.radioUp &&
            !fSoftc.radioDegraded && !fSoftc.resumeReinit && !fSoftc.restartPending &&
            !fSoftc.linkLostPending && !fSoftc.commands.stopped;
        const bool queued = online && fSoftc.txPending && fSoftc.txBudget &&
            mwDataAllowed() && fSoftc.txRing && mwTxBdNotFull();
        const bool more = online && ((queued && submitted != fSoftc.txSent) ||
                                     (bulkRx && fSoftc.irq.pending()));
        if (more) ++fSoftc.sta.reschedules;
        const UInt32 fallback = !queued && !fSoftc.cmdInFlight && fSoftc.rxIdleTicks > 25 ? MW8897_RX_IDLE_TICK_MS : 1;
        const bool fast = online && (bulkRx || queued) && fSoftc.rxPulseUs;
        mwWaitWork(more ? 0 : fast ? fSoftc.rxPulseUs : fallback * 1000u);
    }

    MWLOG("service: thread exiting (rxFrames=%u fed=%u drop=%u group=%u ucast=%u other=%u)",
          fSoftc.rxFrames, fSoftc.rxFed, fSoftc.rxDrop.total,
          fSoftc.rxGroup, fSoftc.rxUcast, fSoftc.rxOther);

    /*
     * Last action: tell detach() it may free DMA. Nothing below this line may
     * touch a ring or a register.
     */
    fSoftc.serviceExited = true;
}

bool
Marvell8897::hwStartServiceThread()
{
    if (fSoftc.serviceThread != NULL)
        return !fSoftc.serviceStop;

    fSoftc.serviceStop = false;
    fSoftc.serviceExited = false;
    thread_t th = NULL;
    const kern_return_t kr =
        kernel_thread_start(&Marvell8897::hwServiceThreadEntry, this, &th);
    if (kr != KERN_SUCCESS || th == NULL) {
        MWLOG("service: kernel_thread_start failed 0x%x", kr);
        return false;
    }
    fSoftc.serviceThread = th;
    thread_deallocate(th);
    return true;
}

bool
Marvell8897::hwStopServiceThread()
{
    if (fSoftc.serviceThread == NULL)
        return true;

    fSoftc.serviceStop = true;
    mwSignalWork();
    if (fSoftc.cmdLock) {
        IOLockLock(fSoftc.cmdLock);
        fSoftc.sta.abortScan = 1;
        mwAbortLocked();
        mwCancelPendingLocked();
        IOLockWakeup(fSoftc.cmdLock, &fSoftc.sta.scan, false);
        IOLockUnlock(fSoftc.cmdLock);
    }

    bool exited = false;
    for (UInt32 waited = 0; waited < 5000; waited += MW8897_RX_TICK_MS) {
        if (fSoftc.serviceExited && !fSoftc.refreshPending) {
            exited = true;
            break;
        }
        IOSleep(MW8897_RX_TICK_MS);
    }
    if (!exited)
        MWLOG("service: did not exit in 5 s, caller must not free DMA");

    if (exited) fSoftc.serviceThread = NULL;
    return exited;
}
