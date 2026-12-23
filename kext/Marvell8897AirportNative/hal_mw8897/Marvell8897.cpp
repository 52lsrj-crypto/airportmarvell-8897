// SPDX-License-Identifier: GPL-2.0-only
// macOS device lifecycle and callbacks copyright (c) 2026 Xiufeng-dev

#include "Internal.hpp"

OSDefineMetaClassAndStructors(Marvell8897, MarvellHalService)

/* net80211 ifnet shims                                               */

static int
mw8897_ioctl(struct _ifnet *ifp, u_long cmd, caddr_t data)
{
    /*
     * Panic guard: net80211's node/crypto/media structures only exist after
     * ieee80211_ifattach(). An ioctl that arrives earlier (IONF is allowed to
     * touch the interface while configureInterface() runs) would walk zeroed
     * pointers inside ieee80211_ioctl(), so refuse instead of forwarding.
     */
    struct mw8897_softc *sc = (struct mw8897_softc *)ifp->if_softc;
    if (sc == NULL || !sc->attached)
        return EOPNOTSUPP;
    return ieee80211_ioctl(ifp, cmd, data);
}

// net80211 can hold its own locks here. Wake the worker, which takes
// the output gate without sleeping and owns both queue selection and DMA.
static void
mw8897_start(struct _ifnet *ifp)
{
    struct mw8897_softc *sc = (struct mw8897_softc *)ifp->if_softc;

    if (sc == NULL || !sc->attached || !sc->owner)
        return;
    sc->owner->mwStart(ifp);
}

static void
mw8897_watchdog(struct _ifnet *ifp)
{
    (void)ifp;
}

/* identity                                                          */

bool
Marvell8897::mw8897_match(IOPCIDevice *device)
{
    if (!device)
        return false;
    return device->configRead16(kIOPCIConfigVendorID) == MW8897_VENDOR_ID &&
           device->configRead16(kIOPCIConfigDeviceID) == MW8897_DEVICE_ID;
}

/*
 * See the note on create() in Marvell8897.hpp: the allocation size and every
 * fSoftc access must come from one translation unit. The log line is the
 * runtime half of the check - the build script compares it with the immediate
 * at the operator-new call site.
 */
MarvellHalService *
Marvell8897::create()
{
    MWLOG("hal: create sizeof=%u (0x%x)",
          (unsigned)sizeof(Marvell8897), (unsigned)sizeof(Marvell8897));

    return new Marvell8897();
}

int
Marvell8897::mwNewState(struct ieee80211com *ic, enum ieee80211_state nstate, int arg)
{
    if (!ic) return 0;
    auto *sc = static_cast<mw8897_softc *>(ic->ic_ac.ac_if.if_softc);
    Marvell8897 *self = sc && sc->attached ? sc->owner : nullptr;
    if (!self) return 0;

    if (nstate == IEEE80211_S_AUTH) {
        const int ret = self->fSoftc.savedNewState
                            ? self->fSoftc.savedNewState(ic, nstate, arg) : 0;
        if (!self->fSoftc.assocPending &&
            self->fSoftc.radioUp && !self->fSoftc.radioDegraded) {
            self->fSoftc.assocGeneration = __atomic_load_n(&self->fSoftc.joinGeneration, __ATOMIC_ACQUIRE);
            self->fSoftc.assocPending = 1;
            thread_t th = NULL;
            const kern_return_t kr =
                kernel_thread_start(&Marvell8897::hwAssocThreadEntry, self, &th);
            if (kr == KERN_SUCCESS) {
                thread_deallocate(th);
                MWLOG("newstate: S_AUTH -> 802_11_ASSOCIATE queued");
            } else {
                self->fSoftc.assocPending = 0;
                MWLOG("newstate: S_AUTH -> thread start failed 0x%x", kr);
            }
        }
        return ret;
    }

    if (nstate != IEEE80211_S_SCAN)
        return self->fSoftc.savedNewState ? self->fSoftc.savedNewState(ic, nstate, arg) : 0;

    /*
     * A scan request with a desired SSID means the user picked a network:
     * net80211 is waiting for scan results so it can choose a BSS and move to
     * AUTH (this is what ieee80211_end_scan() does). That needs a fresh firmware
     * scan, which must not run here, so it goes to a one-shot thread.
     */
    if (ic->ic_des_esslen > 0) {
        ic->ic_state = IEEE80211_S_SCAN;

        if (self->fSoftc.joinDeclinedAt != 0 &&
            (mwAbsMs() - self->fSoftc.joinDeclinedAt) < MW8897_DECLINE_BACKOFF_MS) {
            MWLOG("newstate: S_SCAN after a declined end_scan, not rescanning "
                  "for %u ms", (unsigned)MW8897_DECLINE_BACKOFF_MS);
            return 0;
        }
        self->fSoftc.joinDeclinedAt = 0;
        MWLOG("newstate: S_SCAN -> join requested for \"%.*s\"",
              (int)ic->ic_des_esslen, (const char *)ic->ic_des_essid);
        if (self->fSoftc.assocAid != 0) {
            self->fSoftc.swRequests++;
            self->mwTrace("switch requested");
        }
        return self->hwStartJoinThread() ? 0 : 0;
    }

    ic->ic_state = IEEE80211_S_SCAN;
    self->fSoftc.scanWanted = 1;
    self->mwSignalWork();
    return 0;
}

/* MarvellHalService                                                     */

bool
Marvell8897::attach(IOPCIDevice *device)
{
    struct ieee80211com *ic;
    struct _ifnet *ifp;

    if (!device || !mw8897_match(device)) {
        MWLOG("attach: not an 88W8897 (vendor 0x%04x device 0x%04x)",
              device ? device->configRead16(kIOPCIConfigVendorID) : 0,
              device ? device->configRead16(kIOPCIConfigDeviceID) : 0);
        return false;
    }

    /*
     * Idempotence guard. bzero() below would wipe a live ieee80211com and the
     * second if_attach()/ieee80211_ifattach() would re-register nodes on top of
     * the existing ones - a use-after-free/panic, not a clean failure. A second
     * attach() therefore returns the previous result.
     */
    if (fSoftc.attached) {
        MWLOG("attach: already attached, ignoring duplicate call");
        return true;
    }

    /*
     * AirportMarvell::start() hands over the event handler and the boot-arg
     * user flags on the controller before calling attach(), so the bzero below
     * has to carry them across: losing the handler leaves WCL without scan
     * results and without a scan-done notification.
     */
    void (*savedEventHandler)(struct ieee80211com *, int, void *) = fSoftc.ic.ic_event_handler;
    UInt32 savedUserFlags = fSoftc.ic.ic_userflags;
    bzero(&fSoftc, sizeof(fSoftc));
    fSoftc.ic.ic_event_handler = savedEventHandler;
    fSoftc.ic.ic_userflags = savedUserFlags;
    fSoftc.dev = device;
    device->setProperty("AirportMarvell-Commit", GIT_COMMIT);
    device->setProperty("AirportMarvell-Build", AIRPORTMARVELL_BUILD);

    ic  = &fSoftc.ic;
    ifp = &ic->ic_ac.ac_if;

    // No provisional station address. The background worker registers the
    // interface only when both GET_HW_SPEC and MAC_ADDRESS have succeeded.
    ic->ic_phytype  = IEEE80211_T_OFDM;
    ic->ic_opmode   = IEEE80211_M_STA;
    ic->ic_state    = IEEE80211_S_INIT;
    ic->ic_caps     = IEEE80211_C_WEP |
                      IEEE80211_C_RSN |
                      IEEE80211_C_SCANALL |
                      IEEE80211_C_SCANALLBAND |
                      IEEE80211_C_SHSLOT |
                      IEEE80211_C_SHPREAMBLE;

    ic->ic_sup_rates[IEEE80211_MODE_11B] = ieee80211_std_rateset_11b;
    ic->ic_sup_rates[IEEE80211_MODE_11G] = ieee80211_std_rateset_11g;
    ic->ic_sup_rates[IEEE80211_MODE_11A] = ieee80211_std_rateset_11a;

    /*
     * Channels must exist before ieee80211_ifattach()/media_init(): see the
     * note on mwChanInit() in the header. Without this the driver still works
     * as an interface but throws away every beacon it receives.
     */
    mwChanInit();

    ic->ic_htcaps = (u_int16_t)(IEEE80211_HTCAP_LDPC |
                                IEEE80211_HTCAP_CBW20_40 |
                                (IEEE80211_HTCAP_SMPS_DIS <<
                                 IEEE80211_HTCAP_SMPS_SHIFT) |
                                IEEE80211_HTCAP_SGI20 |
                                IEEE80211_HTCAP_SGI40 |
                                IEEE80211_HTCAP_TXSTBC |
                                (1u << IEEE80211_HTCAP_RXSTBC_SHIFT));
    /*
     * Rate/MCS tables net80211 derives from ic_sup_mcs were never filled, and
     * VHT's setup_vhtcaps() zeroes RXSTBC unless ic_htcaps carries an RXSTBC
     * field (ieee80211_node.c:2578-2595). iwm sets these in
     * iwm_setup_ht_rates() (mac80211.cpp:289-310); the 8897 fw reports
     * RXSTBC1 in dot_11n_dev_cap, so advertise it here as well.
     *
     * ic_ampdu_params is upstream's value: 64 KB max A-MPDU, 4 us minimum
     * MPDU spacing (mac80211.cpp:4908).
     */
    ic->ic_tx_mcs_set = IEEE80211_TX_MCS_SET_DEFINED;
    memset(ic->ic_sup_mcs, 0, sizeof(ic->ic_sup_mcs));
    ic->ic_sup_mcs[0] = 0xff;            /* MCS 0-7  */
    ic->ic_sup_mcs[1] = 0xff;            /* MCS 8-15 */
    ic->ic_ampdu_params = (UInt8)(IEEE80211_AMPDU_PARAM_SS_4 | 0x3);
    ic->ic_flags |= IEEE80211_F_HTON;
    MWLOG("attach: HT enabled (htcaps=0x%04x, mcs=0x%02x%02x ampdu=0x%02x, "
          "20/40 + SGI20/40 + 2SS)", (unsigned)ic->ic_htcaps,
          ic->ic_sup_mcs[1], ic->ic_sup_mcs[0], ic->ic_ampdu_params);

    ic->ic_ibss_chan = &ic->ic_channels[0];
    ic->ic_max_rssi  = 100;      /* dBm scale is fixed up once RSSI exists */

    snprintf(ifp->if_xname, IFNAMSIZ, "%s", MW8897_NAME);
    fSoftc.owner = this;
    ifp->if_softc   = &fSoftc;
    ifp->if_flags   = IFF_BROADCAST | IFF_SIMPLEX | IFF_MULTICAST;
    ifp->if_ioctl   = mw8897_ioctl;
    ifp->if_start   = mw8897_start;
    ifp->if_watchdog = mw8897_watchdog;

    /*
     * Order matters and is the same as iwn: if_attach() first, then
     * ieee80211_ifattach(ifp, controller) which stores the controller in
     * ifp->controller and initialises crypto/nodes/proto, then
     * ieee80211_media_init().
     */
    if_attach(ifp);
    ieee80211_ifattach(ifp, getController());
    ieee80211_media_init(ifp);

    /*
     * Readiness gate is set only now, and only after all three calls returned.
     *
     * The ifm_cur check is a diagnostic, not a fix: ieee80211_begin_scan()
     * dereferences ic->ic_media.ifm_cur->ifm_media unconditionally
     * (ieee80211_node.c:884), and ieee80211_media_init() is what installs it.
     * iwn calls exactly the same pair, so a NULL here would mean the media
     * setup itself failed and the interface must not be brought up.
     */
    fSoftc.attached = true;
    if (ic->ic_media.ifm_cur == NULL) {
        MWLOG("attach: WARNING ic_media.ifm_cur is NULL -> scans would fault");
    }

    /*
     * Direct check that the channel table produced a usable active set: this is
     * the exact bitmap ieee80211_recv_probe_resp() tests every beacon against.
     */
    {
        UInt32 avail = 0, active = 0;
        for (int i = 1; i <= IEEE80211_CHAN_MAX; i++) {
            if (ic->ic_channels[i].ic_flags)
                avail++;
            if (isset(ic->ic_chan_active, i))
                active++;
        }
        MWLOG("attach: channels avail=%u active=%u curmode=%d (ch1 active=%d ch44=%d)",
              avail, active, (int)ic->ic_curmode,
              isset(ic->ic_chan_active, 1) ? 1 : 0,
              isset(ic->ic_chan_active, 44) ? 1 : 0);
    }

    MWLOG("attach: net80211 attached (ic=%p ifp=%p mac=%02x:%02x:%02x:%02x:%02x:%02x ifm_cur=%p)",
          ic, ifp, ic->ic_myaddr[0], ic->ic_myaddr[1], ic->ic_myaddr[2],
          ic->ic_myaddr[3], ic->ic_myaddr[4], ic->ic_myaddr[5],
          (void *)ic->ic_media.ifm_cur);

    fSoftc.savedNewState = ic->ic_newstate;
    ic->ic_newstate = &Marvell8897::mwNewState;
    MWLOG("attach: ic_newstate hooked (scan is answered by the firmware now)");
    mwAttachInterrupt(device);
    return true;
}

void
Marvell8897::detach(IOPCIDevice *device)
{
    (void)device;
    /*
     * ghout30: tear down the MSI event source FIRST. Every branch below can
     * return early (radio worker still exiting, service thread still busy,
     * HostCmd still active) while the overlay still calls releaseAll() on the
     * HAL, which frees this object. An IOInterruptEventSource left in the
     * workloop then fires with a freed/NULL owner -> page fault in
     * IOInterruptEventSource::checkForWork (CR2=0, RDI=0), seen 3x on
     * 2026-12-23 ~15-22 min after boot. mwDetachInterrupt() is idempotent.
     */
    mwDetachInterrupt();
    fSoftc.scanStop = true;
    if (fSoftc.scanThread) {
        // Stop the publication worker before detaching its interface.
        for (unsigned waited = 0; waited < 2000 &&
             !__atomic_load_n(&fSoftc.scanExited, __ATOMIC_ACQUIRE); waited += 10)
            IOSleep(10);
        if (!fSoftc.scanExited) {
            MWLOG("detach: retaining HAL while the radio worker exits");
            return;
        }
        thread_deallocate(fSoftc.scanThread);
        fSoftc.scanThread = NULL;
    }

    /*
     * Guard first: ieee80211_ifdetach() tears down nodes/crypto/proto and must
     * never run on a struct that was never attached (it would free zeroed or
     * stale pointers). It also must not run twice.
     */
    if (!fSoftc.attached && fSoftc.bar2Map == NULL) {
        MWLOG("detach: nothing to do (never attached)");
        return;
    }
    /*
     * C3b: stop delivering frames BEFORE net80211 goes away. The service thread
     * calls ieee80211_input()/if_input(), which dereference the com and the
     * ifnet that ieee80211_ifdetach() is about to tear down.
     */
    const bool svcExited = hwStopServiceThread();
    if (!svcExited) return;
    mwStaSession(NULL);
    /* MSI source was already detached at the top of detach() (ghout30). */

    if (svcExited && fSoftc.radioUp && fSoftc.assocAid != 0) {
        MwDeauthCmd da;
        memset(&da, 0, sizeof(da));
        struct ieee80211com *dic = &fSoftc.ic;
        if (dic->ic_bss != NULL)
            memcpy(da.mac_addr, dic->ic_bss->ni_bssid, 6);
        da.reason_code = 3;         /* IEEE80211_REASON_AUTH_LEAVE */
        MwCmdReply dresp;
        UInt16 dsize = 0, dres = 0;
        const bool dok = hwSendCommand(HOSTCMD_802_11_DEAUTHENTICATE, 1,
                                       (UInt16)sizeof(da), &da, 1000,
                                       dresp, &dsize, &dres);
        MWLOG("detach: deauth -> %s (result=0x%04x aid=0x%04x)",
              dok ? "ok" : "timeout", dres, fSoftc.assocAid);
    }
    if (!mwQuiesceCommands()) {
        MWLOG("detach: HostCmd still active, retaining DMA and BAR");
        return;
    }
    if (fSoftc.attached) {
        ieee80211_ifdetach(&fSoftc.ic.ic_ac.ac_if);
        fSoftc.attached = false;
        fSoftc.enabled = false;
    }

    if (fSoftc.hwEnabled && fSoftc.dev != NULL) {
        fSoftc.dev->setBusMasterEnable(false);
        fSoftc.dev->setMemoryEnable(false);
        fSoftc.hwEnabled = false;
    }
    hwUnmapAllDma();
    if (fSoftc.bar2Map) {
        fSoftc.bar2Map->release();
        fSoftc.bar2Map = NULL;
        fSoftc.regs = NULL;
        fSoftc.regLen = 0;
    }
    /*
     * DMA buffers are released last: the firmware has already been quiesced by
     * dropping bus mastering above, so no descriptor can be fetched while these
     * pages go away. Every pointer is NULLed so a second detach() cannot
     * double-release.
     */
    {
        mwRxReorReset();
        if (fSoftc.rxStage) {
            IOFree(fSoftc.rxStage, MwRxSlots * MW8897_RX_BUF_SIZE);
            fSoftc.rxStage = NULL;
        }
        if (fSoftc.txWork) {
            bzero(fSoftc.txWork, sizeof(MwTxBatch));
            IOFree(fSoftc.txWork, sizeof(MwTxBatch));
            fSoftc.txWork = NULL;
        }
        IOBufferMemoryDescriptor **slots[] = {
            &fSoftc.fwDma, &fSoftc.cmdDma, &fSoftc.rspDma,
            &fSoftc.txRing, &fSoftc.rxRing, &fSoftc.evtRing,
            &fSoftc.evtBufs, &fSoftc.rxBufs, &fSoftc.txBufs,
            &fSoftc.sleepCookie
        };
        for (unsigned i = 0; i < sizeof(slots) / sizeof(slots[0]); i++) {
            if (*slots[i]) {
                (*slots[i])->release();
                *slots[i] = NULL;
            }
        }
    }
    fSoftc.radioUp = false;
    fSoftc.macValid = false;
    fSoftc.savedNewState = NULL;
    fSoftc.owner = nullptr;
    fSoftc.dev = NULL;
    /* C3b: the service thread is gone by now, so nobody can take this lock. */
    if (fSoftc.chPtrLock) {
        IOLockFree(fSoftc.chPtrLock);
        fSoftc.chPtrLock = NULL;
    }
    if (fSoftc.rxSleepLock) {
        IOLockFree(fSoftc.rxSleepLock);
        fSoftc.rxSleepLock = NULL;
    }
    MWLOG("detach: done");
}

IOReturn
Marvell8897::enable(IONetworkInterface *netif)
{
    struct _ifnet *ifp = &fSoftc.ic.ic_ac.ac_if;

    /* An enable() before attach() would put IFF_UP on an unbuilt ifnet. */
    if (!fSoftc.attached) {
        MWLOG("enable: refused, net80211 not attached yet");
        return kIOReturnNotReady;
    }
    IOLockLock(fSoftc.cmdLock);
    const bool wasClosed = !fSoftc.scanLife.open();
    fSoftc.scanLife.enable();
    fSoftc.enabled = true;
    IOLockUnlock(fSoftc.cmdLock);
    if (ifp->if_flags & IFF_UP) {
        /* The WCL scan/join paths gate on IFF_RUNNING (see iwx_init in the
         * Intel HAL); set it here too so an already-up interface can scan. */
        ifp->if_flags |= IFF_RUNNING;
        MWLOG("enable: already up");
        return kIOReturnSuccess;
    }
    ifp->if_flags |= (IFF_UP | IFF_RUNNING);
    fSoftc.enabled = true;
    fSoftc.ifEnables++;
#ifdef AIRPORT_WCL
    // disable publishes unavailable. A warm reopen does not run init.cpp,
    // so explicitly restore availability, once per off/on transition.
    if (wasClosed && fSoftc.radioUp && !fSoftc.radioDegraded &&
        fSoftc.ic.ic_event_handler)
        (*fSoftc.ic.ic_event_handler)(&fSoftc.ic, IEEE80211_EVT_DRIVER_READY, NULL);
#else
    (void)wasClosed;
#endif
    mwSignalWork();
    mwPublishStatus();

    if (!fSoftc.radioUp && !fSoftc.radioDegraded && fSoftc.scanThread == NULL) {
        if (hwStartScanThread()) {
            fSoftc.ifRadioRestarts++;
            MWLOG("enable: radio was not up and no thread was running, "
                  "radio thread started again");
        } else {
            MWLOG("enable: radio was not up and the radio thread would not start");
        }
    } else if (fSoftc.radioUp && fSoftc.rePsMode) {
        /* The firmware re-arms its own power save across a power transition;
         * re-assert DIS_AUTO_PS so the link does not come back dozing. */
        if (mwReDisablePs())
            mwTrace("ps-off on enable");
    }
    MWLOG("enable: IFF_UP set (netif=%p), radioUp=%d", netif,
          fSoftc.radioUp ? 1 : 0);
    return kIOReturnSuccess;
}

IOReturn
Marvell8897::disable(IONetworkInterface *netif)
{
    struct _ifnet *ifp = &fSoftc.ic.ic_ac.ac_if;

    if (!fSoftc.attached) {
        MWLOG("disable: refused, net80211 not attached yet");
        return kIOReturnNotReady;
    }
    ifp->if_flags &= ~(IFF_UP | IFF_RUNNING);
    IOLockLock(fSoftc.cmdLock);
    fSoftc.enabled = false;
    fSoftc.scanLife.disable();
    fSoftc.scanWanted = fSoftc.refreshWanted = 0;
    fSoftc.bgScanPending = 0;
    fSoftc.ic.ic_wcl_scan_requested = false;
    fSoftc.ic.ic_flags &= ~(IEEE80211_F_BGSCAN | IEEE80211_F_DISABLE_BG_AUTO_CONNECT);
    // Do not change sta.epoch, release chipGate or wait for refreshPending.
    // Cancel only pending scan commands; a posted DMA exchange must drain
    // normally, without fencing/cancelling unrelated association commands.
    MwCmdQueue &q = fSoftc.commands;
    for (UInt32 i = 0; i < q.count; ) {
        MwCmdNode *n = q.pending[i];
        if (!n->scan) { ++i; continue; }
        q.cancel(*n);
        IOLockWakeup(fSoftc.cmdLock, n, false);
    }
    IOLockWakeup(fSoftc.cmdLock, &fSoftc.sta.scan, false);
    IOLockUnlock(fSoftc.cmdLock);
    mwSignalWork();
#ifdef AIRPORT_WCL
    if (fSoftc.ic.ic_event_handler)
        (*fSoftc.ic.ic_event_handler)(&fSoftc.ic, IEEE80211_EVT_DRIVER_STOPPED, NULL);
#endif
    fSoftc.ifDisables++;
    mwPublishStatus();
    MWLOG("disable: IFF_UP cleared (netif=%p)", netif);
    return kIOReturnSuccess;
}

void
Marvell8897::free()
{
    MWLOG("free");
    /*
     * ghout30: last line of defence. If any detach() path returned early while
     * the MSI event source was still registered, the workloop would keep a
     * source pointing at this (now freed) object. Disable and remove it here
     * so no interrupt can be delivered after free().
     */
    if (fSoftc.msi) {
        MWLOG("free: MSI source still attached, detaching");
        fSoftc.msi->disable();
        if (getMainWorkLoop() != NULL)
            getMainWorkLoop()->removeEventSource(fSoftc.msi);
        fSoftc.msi->release();
        fSoftc.msi = NULL;
    }
    if (fSoftc.cmdLock) {
        IOLockFree(fSoftc.cmdLock);
        fSoftc.cmdLock = NULL;
    }
    MarvellHalService::free();
}

/* ItlDriverController                                               */

void
Marvell8897::clearScanningFlags()
{
    /* No scan state yet; net80211 owns ic_scan_* in stage B. */
}

IOReturn
Marvell8897::setMulticastList(IOEthernetAddress *addr, int count)
{
    (void)addr;
    (void)count;
    return kIOReturnSuccess;
}
