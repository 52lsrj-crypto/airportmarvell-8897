// SPDX-License-Identifier: GPL-2.0-only
// Linux mwifiex (sta_cmd.c, sta_cmdresp.c): Copyright 2011-2020 NXP
// macOS port and integration copyright (c) 2026 Xiufeng-dev

#include "Internal.hpp"

// sta_cmd.c:158,258,2354 and sta_cmdresp.c:256,424. No power or
// fixed-rate override. The rate bitmap is read from the firmware.
bool
Marvell8897::mwStaInit(UInt16 txCap)
{
    MwSta &sta = fSoftc.sta;
    sta.initMask = 0;
    bzero(sta.rateMap, sizeof(sta.rateMap));
    sta.txCap = txCap <= MW8897_TX_DMA ? txCap : 0;
    sta.fwLimit = sta.txCap;
    fSoftc.txAmsduLimit = 0;
    UInt16 rate[26] = {}; // action/index, RATE_SCOPE (18 words), DROP_CONTROL
    rate[2] = MwRateScope;
    rate[3] = sizeof(sta.rateMap);
    rate[22] = MwRateDrop;
    rate[23] = sizeof(UInt32);
    MwCmdReply reply;
    UInt16 size, result;
    if (!hwSendCommand(MwRateGet, 0, sizeof(rate), rate, MwCmdTimeoutMs,
                       reply, &size, &result)) return false;
    if (!result && size >= 4) {
        for (UInt32 off = 4; off + 4 <= size; ) {
            const UInt8 *p = reply.data() + off;
            const UInt16 n = mwStaLE16(p + 2);
            if (n > size - off - 4) { ++sta.badTlv; break; }
            if (mwStaLE16(p) == MwRateScope && n >= 20) {
                bzero(sta.rateMap, sizeof(sta.rateMap));
                memcpy(sta.rateMap, p + 4, sta.fwApi == 15 && n >= 36 ? 36 : 20);
                sta.initMask |= 1;
            }
            off += 4 + n;
        }
    }
    if (!hwSendCommand(MwPowerGet, 0, 6, NULL, MwCmdTimeoutMs,
                       reply, &size, &result)) return false;
    if (!result && size >= 6) {
        sta.power = mwStaLE16(reply.data() + 2);
        sta.maxPower = reply.data()[4];
        sta.minPower = reply.data()[5];
        sta.initMask |= 2;
    }
    const UInt16 aggr[] = {1, (UInt16)(fSoftc.txAmsduOn && sta.txCap > MwTxMinBuffer), 0};
    if (!hwSendCommand(MwAmsduControl, 1, sizeof(aggr), aggr, MwCmdTimeoutMs,
                       reply, &size, &result)) return false;
    if (!result) {
        sta.initMask |= 4;
        if (size >= 6 && mwStaLE16(reply.data() + 4))
            sta.fwLimit = mwStaLE16(reply.data() + 4);
        fSoftc.txAmsduLimit = sta.aggregateLimit();
    }
    MWLOG("sta: api=%u initMask=%u aggrLimit=%u", sta.fwApi, sta.initMask, fSoftc.txAmsduLimit);
    return true;
}

void
Marvell8897::hwScanThreadEntry(void *param, wait_result_t code)
{
    (void)code;
    Marvell8897 *self = (Marvell8897 *)param;
    if (self) {
        self->hwScanTask();
        __atomic_store_n(&self->fSoftc.scanExited, true, __ATOMIC_RELEASE);
        self->getController()->release();
        self->release();
    }
}

void
Marvell8897::hwScanTask()
{
    // OpenCore can start before BSD and the data volume. The interface
    // cannot be the readiness condition: it needs GET_HW_SPEC first.
    bool ready = false;
    for (unsigned i = 0; i < MwBootPasses && !fSoftc.scanStop; ++i) {
        IOService *resources = IOService::getResourceService();
        if (resources && resources->getProperty("IOBSD")) {
            vnode_t dir = NULL;
            if (!vnode_lookup("/Library/Preferences", 0, &dir, vfs_context_current())) {
                vnode_put(dir);
                ready = true;
                break;
            }
        }
        IOSleep(MwBootInterval);
        fSoftc.bootIfWaitMs += MwBootInterval;
    }
    if (!ready || fSoftc.scanStop) {
        MWLOG("radio-thread: BSD or preferences volume unavailable");
        fSoftc.scanDone = true;
        return;
    }

    /*
     * Boot bring-up is not abortable and not stealable: it owns the chip from
     * firmware download to the first scan. It takes the gate without waiting
     * because it is the first user, and the watchdog exemption is implicit -
     * a holder that long would mean the chip is gone, and stealing the gate
     * from a live bring-up would put two threads inside the rings.
     */
    const UInt32 gate = mwChipTake(&fSoftc, MW_GATE_BOOT, 0, "boot");
    if (gate == 0) {
        MWLOG("radio-thread: chip gate busy at bring-up, staying off the air");
        fSoftc.scanDone = true;
        return;
    }
    if (!hwRadioBringUp() || fSoftc.scanStop) {
        MWLOG("radio-thread: bring-up failed, staying off the air");
        fSoftc.scanDone = true;
        mwChipPut(&fSoftc, gate);
        return;
    }

    mwServicePcie();
    if (!hwEnableDataPath()) {
        MWLOG("radio-thread: data path not enabled, skipping scan");
        mwServicePcie();
        fSoftc.scanDone = true;
        mwChipPut(&fSoftc, gate);
        return;
    }
    mwServicePcie();

    mwServicePcie();
    /*
     * The framework expects a driver-available notification once firmware,
     * rings and the data path are up (itlwm emits DRIVER_READY here). Without
     * it airportd keeps isDriverAvailable=0 and WCL's private-MAC reconfig
     * flag is never consumed, which parks every join request in the deferred
     * slot forever (join -> -3905 timeout, Wi-Fi panel hangs).
     */
    if (fSoftc.ic.ic_event_handler)
        (*fSoftc.ic.ic_event_handler)(&fSoftc.ic, IEEE80211_EVT_DRIVER_READY, NULL);
    bool ok = hwScan();
    MWLOG("radio-thread: scan=%s aps=%u", ok ? "ok" : "none/empty", fSoftc.scanAps);

    if (ok && !fSoftc.radioDegraded) {
        for (int i = 0; i < 20 && !fSoftc.scanStop; i++) {
            IOSleep(50);
            if (fSoftc.radioDegraded)
                break;
            mwServicePcie();

        }
    }
    MWLOG("radio-thread: summary events=%u rxFrames=%u aps=%u degraded=%d",
          fSoftc.evtCount, fSoftc.rxFrames, fSoftc.scanAps,
          fSoftc.radioDegraded ? 1 : 0);
    fSoftc.scanDone = true;
    /*
     * C3b: hand the rings to the service thread. Started even when the scan
     * failed - the loop checks radioUp/radioDegraded itself, and the previous
     * code left the RX ring with no consumer at all once this thread exited,
     * which is why no frame was ever delivered to net80211.
     */
    hwStartServiceThread();
    if (fSoftc.flrTest && !fSoftc.flrTestDone) {
        fSoftc.flrTestDone = 1;
        if (fSoftc.restartEnabled) {
            MWLOG("flr: scheduling one-shot FLR test");
            mwStartRestart(MW_RST_TRIG_OTHER, "flr test");
        } else {
            MWLOG("flr: flr_test ignored (restart=0; set restart=1)");
        }
    }
    /* Release last: everything above touches the rings. */
    mwChipPut(&fSoftc, gate);
}

bool
Marvell8897::hwStartScanThread()
{
    if (fSoftc.scanThread != NULL)
        return true;
    fSoftc.scanStop = false;
    fSoftc.scanExited = false;
    fSoftc.scanDone = false;
    fSoftc.radioDegraded = false;

    fSoftc.evtRd = 0x80;
    /*
     * Same idea for the RX read pointer, straight from mwifiex
     * (pcie.c:1061/1112 `card->rxbd_rdptr = 0 | reg->rx_rollover_ind`): the
     * 8897 encoding is index in bits 0..9 plus a wrap marker in bit 10, and the
     * host starts with the marker SET so an empty ring ("same index, different
     * marker") is not mistaken for a full one.
     */
    fSoftc.rxRd  = MW8897_RX_WRAP_BIT;

    fSoftc.txWr        = 0;
    fSoftc.txRd        = 0;
    fSoftc.txBatchOpen = false;
    fSoftc.txStalled   = false;
    fSoftc.txPending   = 0;
    fSoftc.txStallTicks = 0;
    fSoftc.txBudget    = MW8897_TX_BUDGET;
    fSoftc.eapolBudget = MW8897_EAPOL_BUDGET;

    thread_t th = NULL;
    retain();
    getController()->retain();
    kern_return_t kr = kernel_thread_start(&Marvell8897::hwScanThreadEntry, this, &th);
    if (kr != KERN_SUCCESS || th == NULL) {
        getController()->release();
        release();
        MWLOG("radio-thread: kernel_thread_start failed 0x%x", kr);
        fSoftc.scanDone = true;
        return false;
    }
    fSoftc.scanThread = th;
    MWLOG("radio-thread: started (evtRd=0x80, rxRd=0x400)");
    return true;
}

bool
Marvell8897::mwPublishMac()
{
    struct ieee80211com *ic = &fSoftc.ic;
    IOEthernetController *ctl = getController();
    if (!ctl || fSoftc.scanStop || !fSoftc.macValid) return false;
    IEEE80211_ADDR_COPY(ic->ic_myaddr, fSoftc.mac);
    if_setlladdr(&ic->ic_ac.ac_if, fSoftc.mac);
    // IOEthernetController captures getHardwareAddress when attaching.
    // Check both OSData properties on initial publication and on reinit.
    if (!ctl->setProperty(kIOMACAddress, fSoftc.mac, ETHER_ADDR_LEN)) return false;
    if (!ic->ic_ac.ac_if.iface && !itlwm_attach_ready(ctl)) return false;
    IOEthernetInterface *iface = ic->ic_ac.ac_if.iface;
    if (!iface || !iface->setProperty(kIOMACAddress, fSoftc.mac, ETHER_ADDR_LEN))
        return false;
    auto matches = [this](IOService *service) {
        OSObject *property = service->copyProperty(kIOMACAddress);
        OSData *data = OSDynamicCast(OSData, property);
        const bool ok = data && data->getLength() == ETHER_ADDR_LEN &&
            !memcmp(data->getBytesNoCopy(), fSoftc.mac, ETHER_ADDR_LEN);
        if (property) property->release();
        return ok;
    };
    fSoftc.registryMacReady = matches(ctl) && matches(iface);
    if (!fSoftc.registryMacReady) return false;
    ifnet_t ifn = iface->getIfnet();
    for (unsigned i = 0; i < MwBootPasses && !ifn && !fSoftc.scanStop; ++i) {
        IOSleep(MwBootInterval);
        fSoftc.bootIfWaitMs += MwBootInterval;
        ifn = iface->getIfnet();
    }
    if (!ifn || fSoftc.scanStop) return false;
    UInt8 current[ETHER_ADDR_LEN] = {};
    errno_t e = ifnet_lladdr_copy_bytes(ifn, current, sizeof(current));
    if (e || !IEEE80211_ADDR_EQ(current, fSoftc.mac))
        e = ifnet_set_lladdr(ifn, fSoftc.mac, ETHER_ADDR_LEN);
    fSoftc.bsdMacReady = !e && !ifnet_lladdr_copy_bytes(ifn, current, sizeof(current)) &&
                         IEEE80211_ADDR_EQ(current, fSoftc.mac);
    return fSoftc.bsdMacReady;
}

bool
Marvell8897::hwRadioBringUp()
{
    mwReReadBootArgs();
    mwPsReset("radio bring-up");
    /*
     * IEEE80211_C_PMGT is advertised only when ps_mode=1. The default stays
     * exactly 830bb4f3's caps (no PMGT), so net80211 cannot turn PS on by
     * itself.
     */
    if (fSoftc.psModeOn)
        fSoftc.ic.ic_caps |= IEEE80211_C_PMGT;
    else
        fSoftc.ic.ic_caps &= ~IEEE80211_C_PMGT;
    /* Cleared until the *whole* sequence (including FUNC_INIT/MAC/RECONF)
     * succeeds; the service loop treats radioUp as "the chip is usable". */
    fSoftc.radioUp = false;

    if (!fSoftc.hwEnabled) {
        /* First device I/O of the whole driver: BAR2 map + enables, done here so
         * attach() stays I/O-free (see the comment there). */
        if (!fSoftc.dev || !hwBringUp(fSoftc.dev)) {
            MWLOG("radio: BAR2 not available, cannot start firmware");
            return false;
        }
    }

    if (!fSoftc.cmdLock || !mwQuiesceCommands()) return false;

    if (fSoftc.railTest && !fSoftc.railTestDone) {
        fSoftc.railTestDone = 1;
        MWLOG("rail: boot test armed (rail_test=1)");
        (void)mwGpioRailTest();
    }
    if (fSoftc.d3coldTest && !fSoftc.d3coldDone) {
        fSoftc.d3coldDone = 1;
        MWLOG("d3cold: boot test armed (d3cold=1)");
        (void)mwAcpiD3coldTest();
    }

    if (fSoftc.fwDma == NULL)
        fSoftc.fwDma  = hwAllocDma(MW8897_DMA_BUF);
    if (fSoftc.cmdDma == NULL)
        fSoftc.cmdDma = hwAllocDma(MW8897_DMA_BUF);
    if (fSoftc.rspDma == NULL)
        fSoftc.rspDma = hwAllocDma(MW8897_UPLD_SIZE);
    if (!fSoftc.fwDma || !fSoftc.cmdDma || !fSoftc.rspDma) {
        MWLOG("radio: DMA allocation failed");
        return false;
    }
    /*
     * Map the command/response/firmware buffers before anything uses them: the
     * firmware download itself is a DMA (SCRATCH_0 + the block address), so a
     * physical address there is exactly what produced the VT-d faults.
     */
    /* Stage 1: fw/cmd/rsp stay physical (see hwSetupRings). */

    mwStaSession(NULL);
    if (!hwDownloadFirmware())  return false;
    if (!hwWaitFirmwareReady()) return false;
    mwResumeCommands(true);
    if (!hwSetupRings())        return false;

    MwCmdReply resp;
    UInt16 size = 0, result = 0;
    if (!hwSendCommand(HOSTCMD_GET_HW_SPEC, 0, sizeof(MwHwSpec), NULL, 500,
                       resp, &size, &result)) {
        MWLOG("radio: GET_HW_SPEC got no response");
        return false;
    }
    if (result || resp.data() == NULL || size < sizeof(MwHwSpec)) {
        MWLOG("radio: GET_HW_SPEC response too short (%u)", size);
        return false;
    }
    const MwHwSpec *s = (const MwHwSpec *)resp.data();
    if ((s->permanent_addr[0] & 1) || IEEE80211_ADDR_EQ(etheranyaddr, s->permanent_addr))
        return false;
    const UInt32 fw = s->fw_release_number;
    snprintf(fSoftc.firmwareVersion, sizeof(fSoftc.firmwareVersion), "%u.%u.%u.p%u",
             (fw >> 16) & 255, (fw >> 8) & 255, fw & 255, fw >> 24);
    fSoftc.regionCode = s->region_code;
    fSoftc.antennas = s->number_of_antenna & 15;
    memcpy(fSoftc.mac, s->permanent_addr, 6);
    fSoftc.macValid = true;
    fSoftc.sta.hwHtCap = s->dot_11n_dev_cap;
    fSoftc.sta.fwApi = (UInt8)(s->fw_release_number >> 16);
    MWLOG("radio: hw_spec if_ver=0x%04x ver=0x%04x fw=0x%08x ant=%u cap=0x%08x",
          s->hw_if_version, s->version, s->fw_release_number,
          s->number_of_antenna, s->fw_cap_info);
    /*
     * What the firmware says it can do. `fw_cap_info` alone cannot answer "is
     * this a 2x2 40 MHz part, or did it come up 1SS/20 MHz", and that decides
     * the ceiling regardless of what the host asks for.
     */
    MWLOG("radio: hw_spec 11n_dev_cap=0x%08x mcs_support=0x%02x "
          "11ac_dev_cap=0x%08x 11ac_mcs=0x%08x mp_end_port=%u mgmt_bufs=%u",
          s->dot_11n_dev_cap, s->dev_mcs_support,
          s->dot_11ac_dev_cap, s->dot_11ac_mcs_support,
          s->mp_end_port, s->mgmt_buf_count);
    MWLOG("radio: MAC %02x:%02x:%02x:%02x:%02x:%02x",
          fSoftc.mac[0], fSoftc.mac[1], fSoftc.mac[2],
          fSoftc.mac[3], fSoftc.mac[4], fSoftc.mac[5]);

    {
        struct ieee80211com *ic = &fSoftc.ic;

        if (!fSoftc.vhtOn) {
            MWLOG("radio: VHT advertising off (mw8897.vht=1 enables it); "
                  "association stays 802.11n");
        } else {
            ic->ic_flags |= IEEE80211_F_VHTON;
            /*
             * The capability word comes from the firmware, not from a constant.
             *
             * mwifiex copies GET_HW_SPEC's dot_11ac_dev_cap into
             * usr_dot_11ac_dev_cap_a, clearing only the SU/MU beamformer, MU
             * beamformee and sounding-dimension bits
             * (cmdevt.c:1540-1558, fw.h:326-330). Same here: it is the chip
             * that knows which MCS/width/LDPC combinations it can do, and the
             * hand-written constant this block used before (11454|RXLDPC|SGI80|
             * TXSTBC) is a subset of it - measured 0x33c179b0, which also
             * carries the 80 MHz and 256-QAM related bits the constant lacked.
             *
             * MCS map: low 16 bits are RX, high 16 bits are TX
             * (GET_DEVRXMCSMAP / GET_DEVTXMCSMAP, fw.h:320-321). Measured
             * 0xfffafffa = MCS 0-9 on 2 streams, everything above 2SS unused.
             */
            const UInt32 bfReset =
                (UInt32)(IEEE80211_VHTCAP_SU_BEAMFORMER_CAPABLE |
                         IEEE80211_VHTCAP_MU_BEAMFORMER_CAPABLE |
                         IEEE80211_VHTCAP_MU_BEAMFORMEE_CAPABLE |
                         IEEE80211_VHTCAP_SOUNDING_DIMENSIONS_MASK);
            UInt32 caps = s->dot_11ac_dev_cap & ~bfReset;
            if (caps == 0) {
                /* Firmware did not report 11ac: keep the conservative set so a
                 * missing GET_HW_SPEC field cannot disable VHT silently. */
                caps = (UInt32)(IEEE80211_VHTCAP_MAX_MPDU_LENGTH_11454 |
                                IEEE80211_VHTCAP_SUPP_CHAN_WIDTH_NONE |
                                IEEE80211_VHTCAP_RXLDPC |
                                IEEE80211_VHTCAP_SHORT_GI_80 |
                                IEEE80211_VHTCAP_TXSTBC);
                MWLOG("radio: firmware reported no 11ac capability, using the "
                      "built-in conservative set (0x%08x)", caps);
            }
            /* 80 MHz is the widest this chip and this driver support. */
            caps &= ~(UInt32)(IEEE80211_VHTCAP_SUPP_CHAN_WIDTH_MASK);
            caps &= ~3u; // VHT MPDU 3895, fits one 4096-byte DMA buffer
            ic->ic_vhtcaps = caps;
            if (s->dot_11ac_mcs_support != 0) {
                ic->ic_vht_rx_mcs_map = (UInt16)(s->dot_11ac_mcs_support & 0xFFFF);
                ic->ic_vht_tx_mcs_map = (UInt16)(s->dot_11ac_mcs_support >> 16);
            } else {
                ic->ic_vht_rx_mcs_map = 0xfffa;   /* MCS 0-9 on 2 streams */
                ic->ic_vht_tx_mcs_map = 0xfffa;
            }
            ic->ic_vht_rx_highest = 0;
            ic->ic_vht_tx_highest = 0;
            /*
             * VHT MCS bitmaps for net80211's rate control, the same shape as
             * iwm_setup_vht_rates() (mac80211.cpp:500-512): MCS 0-9 on each of
             * the two streams. The 8897 firmware picks the data-frame rate,
             * but a VHT-enabled build with an empty VHT rate set is internally
             * inconsistent (ieee80211_ra.c:131-160, 680-700 read these).
             */
            memset(ic->ic_vht_sup_mcs, 0, sizeof(ic->ic_vht_sup_mcs));
            ic->ic_vht_sup_mcs[0] = 0x03FF;   /* MCS 0-9 */
            ic->ic_vht_sup_mcs[1] = 0x03FF;   /* MCS 0-9, 2 streams */
            fSoftc.vhtCapsEffective = ic->ic_vhtcaps;
            MWLOG("radio: VHT enabled (caps=0x%08x from fw 0x%08x, rx_mcs=0x%04x, "
                  "tx_mcs=0x%04x)", ic->ic_vhtcaps, s->dot_11ac_dev_cap,
                  ic->ic_vht_rx_mcs_map, ic->ic_vht_tx_mcs_map);
        }
    }

    {
        const UInt32 fixed = sizeof(MwHwSpec);
        UInt32 off = fixed;
        UInt32 guard = 0;
        while (off + 4 <= size && guard++ < 16) {
            const UInt16 t = *(const UInt16 *)(resp.data() + off);
            const UInt16 l = *(const UInt16 *)(resp.data() + off + 2);
            if ((UInt32)off + 4 + l > size)
                break;
            if (t == 0x01C7 && l >= 4) {
                const UInt16 api = *(const UInt16 *)(resp.data() + off + 4);
                const UInt8 maj = resp.data()[off + 6];
                const UInt8 min = resp.data()[off + 7];
                MWLOG("radio: api_rev api_id=%u ver=%u.%u", api, maj, min);
                /*
                 * GET_HW_SPEC carries several api_rev entries; the first one on
                 * this firmware is api_id 4 (channel report, measured 21:43).
                 * Only api_id 1 (KEY_API_VER_ID) governs the key layout.
                 */
                if (api == 2) fSoftc.sta.fwApi = maj;
                if (api == 1) {
                    char val[32];
                    UInt32 n = 0;
                    val[n++] = (char)('0' + (maj / 10));
                    val[n++] = (char)('0' + (maj % 10));
                    val[n++] = '.';
                    val[n++] = (char)('0' + (min % 10));
                    val[n] = '\0';
                    if (fSoftc.dev != NULL)
                        fSoftc.dev->setProperty("mw8897.keyApi", val, (int)n);
                }
            } else {
                MWLOG("radio: hw_spec tlv type=0x%04x len=%u", t, l);
            }
            off += 4 + l;
        }
    }

    if (!hwSendCommand(HOSTCMD_FUNC_INIT, 1, 0, NULL, 500, resp, &size, &result)) {
        MWLOG("radio: FUNC_INIT got no response");
        return false;
    }
    MWLOG("radio: func_init result=0x%04x", result);
    if (result) return false;

    fSoftc.bsdMacReady = fSoftc.registryMacReady = false;
    MwMacAddrCmd macCmd;
    macCmd.action = 1;
    memcpy(macCmd.mac, fSoftc.mac, 6);
    if (!hwSendCommand(HOSTCMD_MAC_ADDRESS, 1, sizeof(macCmd), &macCmd, 500,
                       resp, &size, &result)) {
        MWLOG("radio: MAC_ADDRESS got no response");
        return false;
    }
    if (result || !mwPublishMac()) return false;

    MwTxBufCfg txb;
    txb.action    = 1;
    txb.buff_size = 4096;
    if (!hwSendCommand(HOSTCMD_RECONF_TX_BUFF, 1, sizeof(txb), &txb, 500,
                       resp, &size, &result)) {
        MWLOG("radio: RECONF_TX_BUFF got no response");
        return false;
    }
    const UInt16 txCap = !result && resp.data() && size >= 4 ? mwBaLE16(resp.data() + 2) : 0;
    if (!mwStaInit(txCap)) {
        MWLOG("radio: STA capability negotiation transport failed");
        return false;
    }
    MWLOG("radio: reconf_tx result=0x%04x size=%u", result, (unsigned)txCap);

    if (fSoftc.htCfg) {
        Mw11nCfg ht;
        ht.action      = 1;          /* HostCmd_ACT_GEN_SET (fw.h:456) */
        ht.ht_tx_cap   = 0x0072;     /* MWIFIEX_FW_DEF_HTTXCFG */
        ht.ht_tx_info  = 0;
        ht.misc_config = 0;          /* 11ac only; 0 = no VHT misc config */
        if (!hwSendCommand(HOSTCMD_11N_CFG, 1, sizeof(ht), &ht, 500,
                           resp, &size, &result)) {
            MWLOG("radio: 11N_CFG got no response (HT TX stays at fw default)");
        } else {
            MWLOG("radio: 11n_cfg cap=0x%04x info=0x%04x result=0x%04x",
                  ht.ht_tx_cap, ht.ht_tx_info, result);
        }
    } else {
        MWLOG("radio: 11N_CFG skipped (mw8897.ht_cfg=0)");
    }

    /*
     * Windows-RE batch. Both are advisory: a chip that refuses the power hint
     * or the region query must still reach the scan, so neither aborts here.
     */
    if (fSoftc.rePsMode && !mwReDisablePs())
        MWLOG("radio: PS_MODE_ENH not accepted; continuing with firmware default");
    if (fSoftc.reChanRegion)
        mwReQueryChanRegion();

    /* Only now is the chip fully initialised (fw + rings + HW spec + init
     * commands). Setting this earlier left radioUp=1 when FUNC_INIT or
     * MAC_ADDRESS failed, which let the service loop touch a half-dead chip. */
    fSoftc.radioUp = true;
    return true;
}

bool
Marvell8897::hwEnableDataPath()
{
    /* Same shadow form as hwPublishPtrs(): never take the TX half from the
     * register (see the note there). */
    hwWrite(MW8897_TX_RX_PTR, fSoftc.txWr | (fSoftc.rxRd & 0x7FF));
    IOSleep(2);

    UInt32 action = 0x1 | 0x2 | 0x10 | 0x80;   /* RX|TX|ETHERII|PROMISCUOUS */
    MwCmdReply resp;
    UInt16 size = 0, result = 0;
    if (!hwSendCommand(HOSTCMD_MAC_CONTROL, 1, sizeof(action), &action, 1000,
                       resp, &size, &result)) {
        MWLOG("radio: MAC_CONTROL got no response");
        return false;
    }
    MWLOG("radio: mac_ctrl action=0x%x result=0x%04x", action, result);
    return result == 0;
}
