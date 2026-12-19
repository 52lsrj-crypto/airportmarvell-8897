// SPDX-License-Identifier: GPL-2.0-only
// IOKit gate and HAL integration copyright (c) 2026 Xiufeng-dev

#pragma once

#include "Marvell8897.hpp"

#include <sys/errno.h>          /* EOPNOTSUPP for the pre-attach ioctl guard */
#include <net/kpi_interface.h>  /* ifnet_set_lladdr: update the macOS ifnet MAC */
#include <libkern/OSAtomic.h>   /* OSCompareAndSwap: the chip-access gate */
#include <kern/clock.h>         /* clock_get_uptime: the gate watchdog's clock */
#include <mach/mach_time.h>     /* absolutetime_to_nanoseconds */
#include <net80211/ieee80211_node.h>   /* ieee80211_find_rxnode/release_node */
#include <net80211/ieee80211_proto.h>  /* ieee80211_inputm */
#include <net/if_llc.h>                /* LLC_SNAPFRAMELEN/LLC_SNAP_LSAP/LLC_UI */
#include <pexpert/pexpert.h>    /* PE_parse_boot_argn: mw8897.re_* knobs */
#include <IOKit/IODMACommand.h>  /* IOVA mapping: the device DMA goes through VT-d */
#include <IOKit/pwr_mgt/IOPM.h>  /* kIOPMPowerOff/On for the D3cold reset */
#include <sys/vnode.h>           /* vnode_open/vn_rdwr: the tune file below */
#include <sys/fcntl.h>           /* FREAD */

#define MWLOG(fmt, ...) IOLog("Marvell8897Native: " fmt "\n", ##__VA_ARGS__)

/* Defined in overlay/AirportMarvell/AirportMarvell.cpp: APPLE80211_M_SSID_CHANGED
 * after an association, so configd re-runs DHCP on a network switch. */
extern "C" void itlwm_post_ssid_changed(IOEthernetController *controller);
extern "C" bool itlwm_attach_ready(IOEthernetController *controller);
extern "C" void itlwm_post_assoc_done(IOEthernetController *controller);
extern "C" void itlwm_post_rsn_done(IOEthernetController *controller);

enum {
    MW_GATE_BOOT    = 1,
    MW_GATE_JOIN    = 2,
    MW_GATE_ASSOC   = 3,
    MW_GATE_REFRESH = 4,
    MW_GATE_RESTART = 5,
    MW_GATE_PROBE   = 6,
    MW_GATE_TXBA,
    MW_GATE_KEYS,
    MW_GATE_LINK,
};

/*
 * Monotonic milliseconds, independent of the service loop.
 *
 * The old watchdog counted in fSoftc.msNow, which only advances inside
 * hwServiceLoop() - so a gate held by a wedged thread could never age, and the
 * 30 s timeout was unreachable in exactly the case it existed for.
 */
static inline UInt64
mwAbsMs(void)
{
    uint64_t uptime = 0, ns = 0;
    clock_get_uptime(&uptime);
    absolutetime_to_nanoseconds(uptime, &ns);
    return ns / 1000000ULL;
}

static inline const char *
mwGateName(UInt32 owner)
{
    switch (owner) {
    case MW_GATE_BOOT:    return "boot";
    case MW_GATE_JOIN:    return "join";
    case MW_GATE_ASSOC:   return "assoc";
    case MW_GATE_REFRESH: return "refresh";
    case MW_GATE_RESTART: return "restart";
    case MW_GATE_PROBE:   return "probe";
    case MW_GATE_TXBA:    return "txba";
    case MW_GATE_KEYS:    return "keys";
    case MW_GATE_LINK:    return "link";
    default:              return "?";
    }
}

/*
 * Put the scan state machine back into a usable state after a forced release.
 *
 * Only flags are reset. The firmware may still hold a half-finished command;
 * clearing cmdInFlight here would let a second command be issued on top of it,
 * so that is left to the existing 20 s in-flight watchdog.
 */
// The owner must release its own token. A deadline requests cancellation
// but never lets a second task submit concurrently with the first.
static inline UInt32
mwChipTake(struct mw8897_softc *sc, UInt32 owner, UInt32 waitMs, const char *who)
{
    /*
     * Fixed number of passes, not a time loop: AGENTS.md rule 11 forbids an
     * unbounded loop in this kext, and the bound is exact - one try every
     * 20 ms, so 15 s is 751 passes.
     */
    const UInt32 passes = waitMs / 20u + 1u;
    bool waited = false;

    for (UInt32 pass = 0; pass < passes; pass++) {
        UInt32 tok = sc->gateSeq + 1;
        if (tok == 0)
            tok = 1;
        sc->gateSeq = tok;
        if (OSCompareAndSwap(0, tok, (volatile UInt32 *)&sc->chipGate)) {
            sc->chipBusy     = 1;
            sc->gateOwner    = owner;
            sc->gateSinceAbs = mwAbsMs();
            if (waited) {
                sc->gateWaits++;
                MWLOG("gate: %s took the gate after waiting", who);
            }
            return tok;
        }

        if (sc->chipGate && mwAbsMs() - sc->gateSinceAbs > MW8897_GATE_TIMEOUT_MS)
            sc->sta.abortScan = 1;
        if (pass + 1 < passes) {
            waited = true;
            IOSleep(20);
        }
    }
    sc->gateTimeouts++;
    MWLOG("gate: %s gave up after %u ms (held by %s)",
          who, waitMs, mwGateName(sc->gateOwner));
    return 0;
}

static inline void
mwChipPut(struct mw8897_softc *sc, UInt32 tok)
{
    if (tok == 0)
        return;
    if (sc->chipGate == tok) {          /* a stolen token must not clear ours */
        sc->chipGate = 0;
        sc->chipBusy = 0;
    }
}

enum { MwBootPasses = 1200, MwBootInterval = 50 };

enum { MW_REC_T_RESUME = 1, MW_REC_T_RESTART = 2 };

enum {
    MW_RST_TRIG_WATCHDOG = 0,   /* 30 s of "TX out, nothing in"   */
    MW_RST_TRIG_DATALOSS = 1,   /* second declared loss, same rxWr */
    MW_RST_TRIG_CMD_TIMEOUT = 2,/* unretired command at firmware deadline */
    MW_RST_TRIG_WAKE = 3,       /* firmware stopped answering wakeups */
    MW_RST_TRIG_OTHER = 4
};

#define MW_PCI_STATUS_REG  0x06    /* Status: bit 4 = capability list present */

#define MW_PCI_CAP_PTR     0x34    /* Capabilities Pointer                   */

// sta_event.cpp
UInt16 mwBaLE16(const UInt8 *p);
void mwCopyEthernet(UInt8 *dst, const UInt8 *frame, UInt32 len, bool snap);
bool mwBaRetryable(bool sent, bool valid, UInt8 result, bool retried);
UInt32 mwTxBaCandidates(UInt32 seen, UInt32 done, UInt32 needReply);
bool mwScanBlocked(bool associated, bool portOpen, bool keysReady,
              bool cmdBusy, bool rxBaPending, bool txBaPending);
void mwBaObserveReply(MwBaDiag &d, UInt16 requested, UInt16 sent,
                 const UInt8 *body, UInt16 size);

// recovery.cpp
const char * mwRecName(UInt32 s);
const char * mwRstStageName(UInt32 s);
const char * mwRstTrigName(UInt32 t);

// join.cpp
const UInt8 * mwFindIe(const UInt8 *ies, UInt32 len, UInt8 id, UInt32 *outLen);

// link.cpp
UInt8 mwNormRssi(int dbm);

// wmm.cpp
UInt8 mwAc(UInt8 tid);
bool mwWmmSetup(MwWmm &w, const UInt8 *ies, UInt32 len);
UInt8 mwWmmTid(const MwWmm &w, UInt8 tid);
bool mwStaWmmStatus(MwWmm &w, const UInt8 *p, UInt32 len);
UInt8 mwWmmPick(const MwWmm &w, UInt32 mask);
UInt8 mwBaPlan(const MwWmm &w, UInt32 want, UInt32 live, UInt8 limit, UInt8 &victim);
UInt8 mwBaThreshold(UInt64 ns);
UInt32 mwTxAppend(UInt8 *out, UInt32 used, UInt32 cap, const MwTxPacket &p);
