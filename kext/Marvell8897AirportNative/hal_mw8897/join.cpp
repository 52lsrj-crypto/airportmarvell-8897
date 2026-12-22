// SPDX-License-Identifier: GPL-2.0-only
// Linux mwifiex (join.c, 11ac.c): Copyright 2011-2020 NXP
// macOS port and integration copyright (c) 2026 Xiufeng-dev

#include "Internal.hpp"

/*
 * Monotonic milliseconds. Declared here because hwScan() (below) timestamps the
 * last scan for the fast-join path; the definition is further down with the
 * other time helpers.
 */

bool
Marvell8897::mwDeauthCurrent()
{
    if (fSoftc.assocAid == 0)
        return true;

    MwDeauthCmd da;
    memset(&da, 0, sizeof(da));
    // The OS BSS can already describe a new selection.
    memcpy(da.mac_addr, fSoftc.sta.peer, sizeof(da.mac_addr));
    da.reason_code = 3;             /* IEEE80211_REASON_AUTH_LEAVE */

    MwCmdReply dresp;
    UInt16 dsize = 0, dres = 0;
    bool dok = hwSendCommand(HOSTCMD_802_11_DEAUTHENTICATE, 1,
                             (UInt16)sizeof(da), &da, 2000,
                             dresp, &dsize, &dres);
    MWLOG("deauth: %s (result=0x%04x aid=0x%04x)",
          dok ? "ok" : "timeout", dres, fSoftc.assocAid);
    if (!dok || dres) {
        fSoftc.swDeauthFail++;
        mwTrace("deauth FAIL");
        return false;
    }

    fSoftc.swDeauthOk++;
    mwTrace("deauth ok");
    /* The previous network's keys belong to an association that no longer
     * exists; dropping them here is what makes switching to an open network
     * safe. */
    mwWpaClearKeys();

    ieee80211_set_link_state(&fSoftc.ic, LINK_STATE_DOWN);
    mwTrace("link down");

    mwStaSession(NULL);
    fSoftc.assocAid = 0;
    return true;
}

const UInt8 *
mwFindIe(const UInt8 *ies, UInt32 len, UInt8 id, UInt32 *outLen)
{
    UInt32 off = 0;

    if (ies == NULL) {
        if (outLen)
            *outLen = 0;
        return NULL;
    }
    while (off + 2 <= len) {
        const UInt8 tid = ies[off];
        const UInt8 l   = ies[off + 1];
        if (off + 2u + l > len)
            break;
        if (tid == id) {
            if (outLen)
                *outLen = l;
            return ies + off;
        }
        off += 2u + l;
    }
    if (outLen)
        *outLen = 0;
    return NULL;
}

/*
 * Per-NSS VHT MCS map intersection, the same rule as
 * mwifiex_fill_vht_cap_tlv() (11ac.c:110-155): a spatial stream is usable only
 * if both sides support it, and the result takes the smaller of the two 2-bit
 * caps (0 = MCS 0-7, 1 = 0-8, 2 = 0-9, 3 = not supported).
 */
static UInt16
mwVhtMcsIntersect(UInt16 own, UInt16 peer)
{
    UInt16 out = 0;
    for (int n = 0; n < 8; n++) {
        const UInt16 a = (UInt16)((own >> (2 * n)) & 3u);
        const UInt16 b = (UInt16)((peer >> (2 * n)) & 3u);
        UInt16 r;
        if (a == 3u || b == 3u)
            r = 3u;
        else
            r = (a < b) ? a : b;
        out |= (UInt16)(r << (2 * n));
    }
    return out;
}

bool
Marvell8897::mwAssociate()
{
    struct ieee80211com *ic = &fSoftc.ic;
    struct ieee80211_node *ni = ic->ic_bss;

    if (ni == NULL) {
        MWLOG("assoc: no ic_bss yet");
        return false;
    }
    if (ni->ni_esslen == 0 || ni->ni_chan == NULL || ni->ni_chan == IEEE80211_CHAN_ANYC) {
        MWLOG("assoc: net80211 has not selected a BSS (esslen=%u chan=%p)",
              (unsigned)ni->ni_esslen, (void *)ni->ni_chan);
        return false;
    }
    if (IEEE80211_ADDR_EQ(ni->ni_bssid, etheranyaddr)) {
        MWLOG("assoc: selected node has no BSSID yet");
        return false;
    }

    /* WPA2-PSK: derive the PMK from the boot-arg PSK and this BSS's SSID. */
    if (fSoftc.assocAid || !mwWpaPrepare()) {
        mwTrace("assoc: security selection failed or old association live");
        return false;
    }

    const UInt8 chan = (UInt8)ieee80211_chan2ieee(ic, ni->ni_chan);
    if (chan == 0) {
        MWLOG("assoc: cannot map ni_chan to a channel number");
        return false;
    }

    UInt8 body[400];
    memset(body, 0, sizeof(body));
    UInt8 *p = body;

    memcpy(p, ni->ni_bssid, 6); p += 6;

    const UInt16 capMask = (UInt16)~((1u << 15) | (1u << 14) | (1u << 12) |
                                     (1u << 11) | (1u << 9)  | (1u << 8));
    const UInt16 capSent = (UInt16)(ni->ni_capinfo & capMask);
    *(UInt16 *)p = capSent; p += 2;
    *(UInt16 *)p = 10; p += 2;                              /* listen interval */
    *(UInt16 *)p = ni->ni_intval ? ni->ni_intval : 100; p += 2;
    *p++ = 1;                                               /* dtim period */

    /* SSID TLV (id 0) - the configured target, compared byte for byte. */
    *(UInt16 *)p = 0;
    *(UInt16 *)(p + 2) = (UInt16)ni->ni_esslen;
    p += 4;
    memcpy(p, ni->ni_essid, ni->ni_esslen); p += ni->ni_esslen;

    *(UInt16 *)p = 3;                                       /* DS params */
    *(UInt16 *)(p + 2) = 1;
    p += 4;
    *p++ = chan;

    *(UInt16 *)p = 2;                                       /* CF params */
    *(UInt16 *)(p + 2) = 2;
    p += 4;
    *(UInt16 *)p = 0; p += 2;

    UInt32 rn = ni->ni_rates.rs_nrates;
    if (rn > IEEE80211_RATE_MAXSIZE)
        rn = IEEE80211_RATE_MAXSIZE;
    if (rn == 0) {
        MWLOG("assoc: selected node has no rates");
        return false;
    }
    *(UInt16 *)p = 1;                                       /* supported rates */
    *(UInt16 *)(p + 2) = (UInt16)rn;
    p += 4;
    memcpy(p, ni->ni_rates.rs_rates, rn); p += rn;

    *(UInt16 *)p = 0x011F;                                  /* TLV_TYPE_AUTH_TYPE */
    *(UInt16 *)(p + 2) = 2;
    p += 4;
    *(UInt16 *)p = 0;                                       /* OPEN_SYSTEM */
    p += 2;

    // join.c: send the selected RSN body, not the AP suite list.
    {
        UInt8 rsn[40];
        UInt32 rsnLen = mwWpaRsnIe(rsn, sizeof(rsn));
        if (mwWpaActive() && (!rsnLen || (UInt32)(p - body) + 4 + rsnLen > sizeof(body)))
            return false;
        if (rsnLen) {
            *(UInt16 *)p = 0x0030;                         /* WLAN_EID_RSN */
            *(UInt16 *)(p + 2) = (UInt16)rsnLen;
            p += 4;
            memcpy(p, rsn, rsnLen);
            p += rsnLen;
            MWLOG("assoc: WPA2 RSN IE %u bytes, enterprise=%d", rsnLen, mwEnterpriseActive());
        }
    }

    const UInt8 *ies = NULL;
    UInt32 iesLen = 0;
    for (UInt32 i = 0; i < fSoftc.ieCount && i < MW8897_IE_CACHE_SLOTS; i++) {
        if (IEEE80211_ADDR_EQ(fSoftc.ieBssid[i], ni->ni_bssid)) {
            ies = fSoftc.ieBuf[i];
            iesLen = fSoftc.ieLen[i];
            break;
        }
    }
    /*
     * HT Operation body is {primary channel, HT parameter, MCS set[16],
     * extended HT capabilities[2], ...}; bit 2 of the HT parameter is the STA
     * channel width and bits 0-1 are the secondary channel offset
     * (0 = none, 1 = above, 3 = below).
     */
    UInt8 secOffset = 0;
    bool  apHt40    = false;
    if (ies != NULL) {
        UInt32 opLen = 0;
        const UInt8 *op = mwFindIe(ies, iesLen, 0x3D, &opLen);
        if (op != NULL && opLen >= 22) {
            const UInt8 htParam = op[3];
            if (htParam & 0x04) {
                secOffset = (UInt8)(htParam & 0x03);
                apHt40    = (secOffset != 0);
            }
        }
    }
    {

        static const UInt8 extraIds[] = { 0x32, 0x2D };
        UInt32 appended = 0;
        for (UInt32 k = 0; ies != NULL && k < sizeof(extraIds); k++) {
            UInt32 l2 = 0;
            const UInt8 *ie2 = mwFindIe(ies, iesLen, extraIds[k], &l2);
            if (ie2 != NULL && (UInt32)(p - body) + 4 + l2 < sizeof(body)) {
                *(UInt16 *)p = extraIds[k];
                *(UInt16 *)(p + 2) = (UInt16)l2;
                p += 4;
                memcpy(p, ie2 + 2, l2);

                if (fSoftc.htSelfIe && extraIds[k] == 0x2D && l2 >= 26) {
                    UInt16 htCap = 0x0001 |   /* LDPC coding             */
                                   0x0002 |   /* supported width 20/40   */
                                   0x000C |   /* SM power save disabled  */
                                   0x0020 |   /* short GI, 20 MHz        */
                                   0x0040 |   /* short GI, 40 MHz        */
                                   0x0080 |   /* TX STBC                 */
                                   0x0100;    /* RX STBC, 3839 B A-MSDU */
                    if (!apHt40)
                        htCap &= (UInt16)~(0x0002 | 0x0040);
                    p[0] = (UInt8)(htCap & 0xFF);
                    p[1] = (UInt8)(htCap >> 8);
                }
                p += l2;
                appended++;
            }
        }
        /*
         * Our own VHT Capabilities IE (191), 12-byte body, little endian:
         * cap(4), rx_mcs_map(2), rx_highest(2), tx_mcs_map(2), tx_highest(2)
         * - same order as net80211's ieee80211_add_vhtcaps().
         *
         * Only for a 5 GHz VHT BSS. mwifiex keeps disable_11ac = true until the
         * BSS carries a VHT Capabilities element (scan.c:1421) and only appends
         * the VHT TLVs when that is cleared and config_bands includes BAND_AAC
         * (join.c:537-540); net80211 likewise gates VHT on 5 GHz and the node's
         * VHT Cap. This block used to key on F_VHTON alone, so a 2.4 GHz or
         * 11n-only AP received a VHT Capabilities element it never offered.
         */
        UInt32 apVhtLen = 0;
        const UInt8 *apVhtCap = (ies != NULL && chan > 14)
                              ? mwFindIe(ies, iesLen, 0xBF, &apVhtLen) : NULL;
        if ((fSoftc.ic.ic_flags & IEEE80211_F_VHTON) &&
            apVhtCap != NULL && apVhtLen >= 12) {
            if ((UInt32)(p - body) + 4 + 12 < sizeof(body)) {
                /*
                 * Body layout: cap(4), rx_mcs_map(2), rx_highest(2),
                 * tx_mcs_map(2), tx_highest(2); the AP's MCS maps sit at
                 * offsets 4 and 8. Intersect them with ours per NSS
                 * (mwifiex 11ac.c:110-155) instead of advertising the raw
                 * firmware 0xfffa.
                 */
                const UInt16 apRx = *(const UInt16 *)(apVhtCap + 6);
                const UInt16 apTx = *(const UInt16 *)(apVhtCap + 10);
                const UInt16 rxMap = mwVhtMcsIntersect(
                    fSoftc.ic.ic_vht_rx_mcs_map, apRx);
                const UInt16 txMap = mwVhtMcsIntersect(
                    fSoftc.ic.ic_vht_tx_mcs_map, apTx);
                *(UInt16 *)p = 0x00BF;
                *(UInt16 *)(p + 2) = 12;
                p += 4;
                const UInt32 caps = fSoftc.ic.ic_vhtcaps;
                *(UInt16 *)p = (UInt16)(caps & 0xFFFF);
                *(UInt16 *)(p + 2) = (UInt16)(caps >> 16);
                p += 4;
                *(UInt16 *)p = rxMap; p += 2;
                *(UInt16 *)p = fSoftc.ic.ic_vht_rx_highest; p += 2;
                *(UInt16 *)p = txMap; p += 2;
                *(UInt16 *)p = fSoftc.ic.ic_vht_tx_highest; p += 2;
                appended++;
            }
            /* VHT Operation describes the AP's BSS and does belong in a VHT
             * association request, so it is echoed verbatim - but only when we
             * advertise VHT at all (mw8897.vht=1). */
            {
                UInt32 l4 = 0;
                const UInt8 *op = mwFindIe(ies, iesLen, 0xC0, &l4);
                if (op != NULL && (UInt32)(p - body) + 4 + l4 < sizeof(body)) {
                    *(UInt16 *)p = 0x00C0;
                    *(UInt16 *)(p + 2) = (UInt16)l4;
                    p += 4;
                    memcpy(p, op + 2, l4);

                    if (l4 >= 1) {
                        const UInt8 apw = p[0];
                        const UInt8 ours = 1;              /* 80 MHz at most */
                        p[0] = (apw == 0) ? 0
                             : (UInt8)((apw < ours) ? apw : ours);
                        if (p[0] != apw)
                            MWLOG("assoc: vht operation width %u -> %u (our cap)",
                                  (unsigned)apw, (unsigned)p[0]);
                        /*
                         * Clamping a 160 MHz AP to 80 MHz must also move
                         * center_freq_seg0 to the 80 MHz half containing our
                         * primary channel (net80211 does this in
                         * ieee80211_vht_negotiate(), ieee80211_proto.c:880-893;
                         * mwifiex copies the AP's seg0 even after clamping).
                         * For 80+80 (width 3) seg0 already is the primary
                         * 80 MHz centre; only the secondary seg1 is cleared.
                         */
                        if (apw == 2 && l4 >= 3) {
                            const UInt8 c0 = p[1];
                            const UInt8 n0 = (chan < c0) ? (UInt8)(c0 - 8)
                                                         : (UInt8)(c0 + 8);
                            p[1] = n0;
                            p[2] = 0;
                            MWLOG("assoc: vht 160 centre %u -> %u for primary chan %u",
                                  (unsigned)c0, (unsigned)n0, (unsigned)chan);
                        } else if (apw == 3 && l4 >= 3) {
                            p[2] = 0;
                        }
                    }
                    p += l4;
                    appended++;
                }
            }
        }

        fSoftc.txHt = false;
        if (fSoftc.wmmIe && mwWmmSetup(fSoftc.txWmm, ies, iesLen)) {
            if ((UInt32)(p - body) + 4 + 7 < sizeof(body)) {
                UInt32 htLen = 0;
                fSoftc.txHt = mwFindIe(ies, iesLen, 0x2d, &htLen) && htLen >= 26;
                static const UInt8 wmmInfo[7] = { 0x00, 0x50, 0xF2, 0x02,
                                                  0x00, 0x01, 0x00 };
                *(UInt16 *)p = 0x00DD;
                *(UInt16 *)(p + 2) = 7;
                p += 4;
                memcpy(p, wmmInfo, 7);
                p += 7;
                appended++;
            }
        }
        MWLOG("assoc: extra IEs appended=%u (cache %s, vht=%d, ht40=%d sec=%u "
              "ht_self=%d wmm=%d)", appended, ies != NULL ? "hit" : "miss",
              ((fSoftc.ic.ic_flags & IEEE80211_F_VHTON) &&
               apVhtCap != NULL && apVhtLen >= 12) ? 1 : 0,
              apHt40 ? 1 : 0, (unsigned)secOffset, fSoftc.htSelfIe ? 1 : 0,
              fSoftc.wmmIe ? 1 : 0);

    }

    *(UInt16 *)p = MW8897_TLV_TYPE_CHANLIST;
    *(UInt16 *)(p + 2) = 7;
    p += 4;
    p[0] = (UInt8)(((chan > 14) ? 1 : 0) |      /* 0 = 2.4G, 1 = 5G */
                   (fSoftc.htSelfIe ? (UInt32)(secOffset << 4) : 0u));
    p[1] = chan;
    p[2] = 0;
    *(UInt16 *)(p + 3) = 0;
    *(UInt16 *)(p + 5) = 0;
    p += 7;

    const UInt32 bodyLen = (UInt32)(p - body);
    MwCmdReply resp;
    UInt16 size = 0, result = 0;

    mwStaSession(ni->ni_bssid);
    if (!hwSendCommand(0x0012, 1, (UInt16)bodyLen, body, 10000,
                       resp, &size, &result)) {
        MWLOG("assoc: no response (body=%u)", bodyLen);
        return false;
    }

    MWLOG("assoc: resp size=%u result=0x%04x", size, result);
    if (result || size < 4 || resp.data() == NULL)
        return false;

    const UInt16 cap    = *(const UInt16 *)resp.data();
    const UInt16 status = *(const UInt16 *)(resp.data() + 2);
    const UInt16 aid    = (size >= 6) ? *(const UInt16 *)(resp.data() + 4) : 0;
    fSoftc.assocStatus = (UInt8)(status & 0xFF);

    fSoftc.assocAid    = (status == 0) ? aid : 0;
    if (fSoftc.assocAid) {
        IOLockLock(fSoftc.chPtrLock);
        MwLink &link = fSoftc.link;
        link.beacon = ni->ni_intval;
        link.capability = ni->ni_capinfo;
        link.txPower = fSoftc.sta.power;
        link.powerValid = (fSoftc.sta.initMask & 2) != 0;
        // Keep the associated AP country separate from the firmware region.
        for (UInt32 i = 0; ies && i + 2 <= iesLen; ) {
            const UInt32 n = ies[i+1];
            if (n > iesLen - i - 2) break;
            if (ies[i] == 7 && n >= 3 && ies[i+2] >= 'A' && ies[i+2] <= 'Z' &&
                ies[i+3] >= 'A' && ies[i+3] <= 'Z') {
                memcpy(link.country, ies + i + 2, 2);
                break;
            }
            i += 2 + n;
        }
        fSoftc.sta.closing = 0;
        IOLockUnlock(fSoftc.chPtrLock);
    }

    if (fSoftc.assocAid != 0) {
        fSoftc.assocDoneMs = mwAbsMs();
        fSoftc.wpaStall = 0;
        /*
         * Both RX watchdogs measure from the moment the data path came up. The
         * MAC_CONTROL budget is per association, and the data-path loss watchdog
         * must not fire on an association that has not had a chance to receive
         * anything yet (its window is absolute, so a stale start would make it
         * fire on the first tick).
         */
        fSoftc.escThisAssoc = 0;
        // One new association may retry. Two safety trips lock out TX BA
        // for the rest of this boot, even across repeated link resets.
        fSoftc.txBaDead = fSoftc.txBaKills >= 2;
        fSoftc.rxProgressAbsMs = mwAbsMs();
        fSoftc.txAtRxProgress = fSoftc.txSent;
        fSoftc.rxFramesAtProgress = fSoftc.rxFrames;
        fSoftc.rxFramesAtAssoc = fSoftc.rxFrames;
        fSoftc.dataLostProbeMs = 0;    /* a new association opens a fresh window */
        fSoftc.slowSampleMs = 0;       /* and a fresh 60 s traffic snapshot */
        fSoftc.rxStallTicks = 0;
        fSoftc.rxStallStreak = 0;
        fSoftc.rxTxAtStall = fSoftc.txSent;
    } else {
        fSoftc.assocDoneMs = 0;    /* no association, no handshake deadline */
    }
    MWLOG("assoc: cap=0x%04x status=%u aid=0x%04x", cap, status, aid);

    if (resp.data() != NULL && size > 6) {
        const UInt8 *ies = resp.data() + 6;
        const UInt32 iesLen = (UInt32)size - 6;
        UInt32 hl = 0;
        const UInt8 *hop = mwFindIe(ies, iesLen, 0x3D, &hl);
        if (hop != NULL && hl >= 2) {
            /* HT Operation body: [0] primary channel, [1] HT parameter where
             * bits 0-1 are the secondary-channel offset (0 none, 1 above,
             * 3 below) and bit 2 is STA channel width (0 = 20 MHz). */
            MWLOG("assoc: resp ht-op primary=%u htparam=0x%02x width=%s sec=%u",
                  hop[2], hop[3],
                  (hop[3] & 0x04) ? "20/40" : "20MHz", (unsigned)(hop[3] & 0x03));
        } else {
            MWLOG("assoc: resp carries no HT Operation (hl=%u)", (unsigned)hl);
        }

        {
            struct ieee80211_node *ni = ic->ic_bss;

            UInt32 hcl = 0, vcl = 0, vol = 0;
            const UInt8 *htc  = mwFindIe(ies, iesLen, 0x2D, &hcl);   /* HT Cap   */
            const UInt8 *vhtc = mwFindIe(ies, iesLen, 0xBF, &vcl);   /* VHT Cap  */
            const UInt8 *vhto = mwFindIe(ies, iesLen, 0xC0, &vol);   /* VHT Op   */

            if (ni != NULL && htc != NULL && hcl >= 2)
                ieee80211_setup_htcaps(ni, htc + 2, (uint8_t)hcl);
            if (ni != NULL && hop != NULL && hl >= 2)
                (void)ieee80211_setup_htop(ni, hop + 2, (uint8_t)hl, 0);
            if (ni != NULL && vhtc != NULL && vcl >= 12)
                ieee80211_setup_vhtcaps(ic, ni, vhtc);
            if (ni != NULL && vhto != NULL && vol >= 5)
                ieee80211_setup_vhtopmode(ni, vhto);
            if (ni != NULL) {
                ieee80211_ht_negotiate(ic, ni);
                ieee80211_vht_negotiate(ic, ni);
                /* Same order as ieee80211_input.c:2868-2876. */
                if (ni->ni_flags & IEEE80211_NODE_HE)
                    (void)ieee80211_setmode(ic, IEEE80211_MODE_11AX);
                else if (ni->ni_flags & IEEE80211_NODE_VHT)
                    (void)ieee80211_setmode(ic, IEEE80211_MODE_11AC);
                else if (ni->ni_flags & IEEE80211_NODE_HT)
                    (void)ieee80211_setmode(ic, IEEE80211_MODE_11N);
                else
                    (void)ieee80211_setmode(ic, ieee80211_chan2mode(ic, ni->ni_chan));
                ieee80211_reset_erp(ic);
                MWLOG("assoc: mode=%d chw=%d htcaps=0x%04x vhtcaps=0x%08x "
                      "(HT=%d VHT=%d, protocol now from the negotiated node)",
                      (int)ic->ic_curmode, (int)ni->ni_chw,
                      (unsigned)(ni->ni_htcaps & 0xffff),
                      (unsigned)ni->ni_vhtcaps,
                      (ni->ni_flags & IEEE80211_NODE_HT) ? 1 : 0,
                      (ni->ni_flags & IEEE80211_NODE_VHT) ? 1 : 0);
            }
            fSoftc.assocMode = (UInt32)ic->ic_curmode;
            fSoftc.assocChw = (UInt32)(ni != NULL ? ni->ni_chw : 0);
        }
    }

    if (result == 0 && status == 0 && fSoftc.pendingMacCtrl) {

        fSoftc.pendingMacCtrl = 0;
        if (hwEnableDataPath())
            mwTrace("mac-ctrl after link loss");
        else
            MWLOG("assoc: MAC_CONTROL after link loss failed");
    }

    if (result == 0 && status == 0 && fSoftc.rePsMode) {
        /*
         * P7: a new association starts from CAM again. If a feature is armed,
         * the tick below enables exactly that one after this DIS pair; the
         * counters are reset so Auto DS gets one fresh attempt per link.
         */
        if (fSoftc.autoDsOn || fSoftc.psModeOn) {
            fSoftc.autoDsEnables = 0;
            fSoftc.autoDsFails = 0;
            fSoftc.psModeApplied = 0;
        }
        if (mwReDisablePs())
            mwTrace("ps-off post-assoc");
        else
            MWLOG("assoc: PS disable after association failed");
    }

    return (result == 0 && status == 0);
}

void
Marvell8897::hwAssocThreadEntry(void *param, wait_result_t code)
{
    (void)code;
    Marvell8897 *self = (Marvell8897 *)param;
    if (self)
        self->hwAssocTask();
}

void
Marvell8897::hwAssocTask()
{
    struct ieee80211com *ic = &fSoftc.ic;

    /* Same preconditions as the join thread: never touch the chip before the
     * boot bring-up finished, and never overlap another user of the rings. */
    if (!fSoftc.radioUp || !fSoftc.scanDone || fSoftc.radioDegraded) {
        MWLOG("assoc-thread: refused (up=%d scanDone=%d degraded=%d)",
              (int)fSoftc.radioUp, (int)fSoftc.scanDone, (int)fSoftc.radioDegraded);
        fSoftc.assocPending = 0;
        return;
    }
    /*
     * Blocking wait, 15 s: an association outranks a scan, and a request that
     * arrived while a 4-6 s firmware scan was running used to be discarded
     * outright (`chip busy for 6 s`) with nothing left to retry it.
     */
    const UInt32 gate = mwChipTake(&fSoftc, MW_GATE_ASSOC,
                                   MW8897_ASSOC_GATE_WAIT_MS, "assoc");
    if (gate == 0) {
        MWLOG("assoc-thread: chip gate unavailable for %u ms, request dropped",
              (unsigned)MW8897_ASSOC_GATE_WAIT_MS);
        fSoftc.assocPending = 0;
        return;
    }

    const UInt32 request = fSoftc.assocGeneration;
    if (request != __atomic_load_n(&fSoftc.joinGeneration, __ATOMIC_ACQUIRE)) {
        fSoftc.assocPending = 0;
        mwChipPut(&fSoftc, gate);
        return;
    }
    const bool ok = mwAssociate();
    if (request != __atomic_load_n(&fSoftc.joinGeneration, __ATOMIC_ACQUIRE)) {
        if (ok && fSoftc.assocAid && !mwDeauthCurrent()) fSoftc.linkLostPending = 1;
        fSoftc.assocPending = 0;
        mwChipPut(&fSoftc, gate);
        return;
    }
    mwChipPut(&fSoftc, gate);

    fSoftc.assocResult = ok ? 0 : -1;
    fSoftc.assocPending = 0;
    if (ok) {
        /* Start the stalled-handshake clock (see MW8897_WPA_STALL_MS). */
        fSoftc.assocDoneMs = mwAbsMs();
        fSoftc.wpaStall = 0;
    }

    if (!ok) {
        fSoftc.assocFailCount++;
        MWLOG("assoc-thread: failed (status=%u, #%u), back to scan",
              fSoftc.assocStatus, (unsigned)fSoftc.assocFailCount);

        {
            const UInt16 st = fSoftc.assocStatus;
            UInt32 delayMs;
            if (st == 18) {
                delayMs = 10000;                 /* rejected temporarily */
            } else {
                const UInt32 n = fSoftc.assocFailCount > 4 ? 4
                                                          : fSoftc.assocFailCount;
                delayMs = 500u << (n > 0 ? n - 1 : 0);   /* .5,1,2,4,8 s */
            }
            MWLOG("assoc-thread: backing off %u ms", (unsigned)delayMs);
            IOSleep(delayMs);
        }
        if (request != __atomic_load_n(&fSoftc.joinGeneration, __ATOMIC_ACQUIRE)) return;
        if (fSoftc.assocFailCount >= 5) {
            ic->ic_des_esslen = 0;
            bzero(ic->ic_des_essid, sizeof(ic->ic_des_essid));
            fSoftc.assocFailCount = 0;
        }
        ieee80211_new_state(ic, IEEE80211_S_SCAN, -1);
        return;
    }
    fSoftc.assocFailCount = 0;

    // FullMAC bypasses node_join. Explicitly close the controlled port
    // even if net80211 kept RSNON and the preceding node was authorized.
    if (ic->ic_bss) {
        if (mwWpaActive()) {
            mwWpaSetPort(false);
            MWLOG("assoc-thread: WPA2 configured, port closed until 4-way completes");
        } else {
            ic->ic_bss->ni_port_valid = 1;
            ic->ic_bss->ni_rsncipher = IEEE80211_CIPHER_USEGROUP;
        }
    }

    ieee80211_new_state(ic, IEEE80211_S_RUN, -1);
    ieee80211_set_link_state(ic, LINK_STATE_UP);
    MWLOG("assoc-thread: associated, aid=0x%04x -> S_RUN, link up", fSoftc.assocAid);

    itlwm_post_ssid_changed(getController());
    itlwm_post_assoc_done(getController());
    /*
     * net80211 raises STA_ASSOC_DONE from the assoc-response RX path; this HAL
     * finishes the join over a firmware command, so nobody raises it. Without
     * it WCL never sets assocNotified, never reports ConnectComplete and
     * airportd leaves the network ~8 s after the handshake succeeded.
     */
    if (ic->ic_event_handler)
        (*ic->ic_event_handler)(ic, IEEE80211_EVT_STA_ASSOC_DONE, NULL);
    mwTrace("assoc-done posted");

}

void
Marvell8897::hwJoinThreadEntry(void *param, wait_result_t code)
{
    (void)code;
    Marvell8897 *self = (Marvell8897 *)param;
    if (self)
        self->hwJoinTask();
}

/*
 * Join through the net80211 end-of-scan path.
 *
 * ieee80211_end_scan() is the function that makes net80211 pick a BSS out of
 * ic_tree and drive S_AUTH (it is what iwn calls from iwn_scan_done,
 * ItlIwn.cpp:3115). We have to call it ourselves only because the scan is done
 * by the firmware in one command instead of net80211's channel walk.
 */
void
Marvell8897::hwJoinTask()
{
    struct ieee80211com *ic = &fSoftc.ic;

    const UInt32 joinGen = fSoftc.joinGen;
    UInt8  wantSsid[IEEE80211_NWID_LEN];
    UInt32 wantLen = ic->ic_des_esslen;
    if (wantLen > sizeof(wantSsid))
        wantLen = sizeof(wantSsid);
    if (wantLen)
        memcpy(wantSsid, ic->ic_des_essid, wantLen);

    if (!fSoftc.radioUp || !fSoftc.scanDone || fSoftc.radioDegraded) {
        MWLOG("join-thread: radio not usable (up=%d scanDone=%d degraded=%d)",
              (int)fSoftc.radioUp, (int)fSoftc.scanDone, (int)fSoftc.radioDegraded);
        fSoftc.joinPending = 0;
        return;
    }

    bool reuseScan = false;
    /*
     * ... and it is allowed while associated too: in that case the only extra
     * step is the deauthenticate of the current AP, done below the same way
     * hwScan() does it. Skipping the *sweep* is what matters - issuing SCAN
     * immediately after DEAUTHENTICATE is the combination that timed out.
     */
    if (fSoftc.fastJoin && fSoftc.lastScanMs != 0 && wantLen > 0) {
        const UInt64 now = mwAbsMs();
        if (now >= fSoftc.lastScanMs &&
            (now - fSoftc.lastScanMs) <= MW8897_JOIN_SCAN_MAX_AGE_MS) {
            for (UInt32 i = 0; i < fSoftc.scanSsidCount; i++) {
                if (fSoftc.scanSsidLen[i] == wantLen &&
                    memcmp(fSoftc.scanSsid[i], wantSsid, wantLen) == 0) {
                    reuseScan = true;
                    break;
                }
            }
        }
    }
    /*
     * Publish the decision to the ioreg trace as well: the unified log loses
     * whole boots on this machine, and this is the one number that explains the
     * connection time.
     */
    {
        char why[96];
        const UInt64 now2 = mwAbsMs();
        snprintf(why, sizeof(why), "join fast=%d age=%u ssids=%u hit=%d",
                 fSoftc.fastJoin ? 1 : 0,
                 (unsigned)((fSoftc.lastScanMs && now2 >= fSoftc.lastScanMs)
                                ? (now2 - fSoftc.lastScanMs) : 0),
                 (unsigned)fSoftc.scanSsidCount, reuseScan ? 1 : 0);
        mwTrace(why);
    }
    if (reuseScan) {
        fSoftc.joinsReused++;
        if (fSoftc.assocAid != 0) {

            const UInt32 dgate = mwChipTake(&fSoftc, MW_GATE_JOIN,
                                            MW8897_JOIN_GATE_WAIT_MS, "join-deauth");
            if (dgate == 0) {
                MWLOG("join-thread: gate unavailable for the switch deauth");
                fSoftc.joinPending = 0;
                return;
            }
            const bool dok = mwDeauthCurrent();
            mwChipPut(&fSoftc, dgate);
            if (!dok) {

                mwTrace("switch refused: old association live");
                fSoftc.joinPending = 0;
                return;
            }
        }
        fSoftc.joinPending = 0;
    } else {    const UInt32 gate = mwChipTake(&fSoftc, MW_GATE_JOIN,
                                   MW8897_JOIN_GATE_WAIT_MS, "join");
    if (gate == 0) {
        MWLOG("join-thread: chip gate unavailable for 15 s, request dropped");
        fSoftc.joinPending = 0;
        return;
    }
    if (!hwScan(false)) {
        MWLOG("join-thread: scan failed");
        mwChipPut(&fSoftc, gate);
        fSoftc.joinPending = 0;
        return;
    }
    MWLOG("join-thread: scan done (aps=%u)", fSoftc.scanAps);
    /*
     * Chip work is over: release before end_scan, because end_scan can drive
     * net80211 into S_AUTH and that spawns the association thread, which needs
     * the gate.
     */
    mwChipPut(&fSoftc, gate);
    fSoftc.joinPending = 0;
    }

    if (fSoftc.joinGen != joinGen) {
        MWLOG("join-thread: superseded by a newer request, rescanning");
        hwStartJoinThread();
        return;
    }

    /*
     * end_scan dereferences ic_bss / ic_media.ifm_cur and walks ic_tree, so it
     * must not run on a half-initialised interface.
     */
    if (ic->ic_bss == NULL || ic->ic_media.ifm_cur == NULL || RB_EMPTY(&ic->ic_tree)) {
        MWLOG("join-thread: end_scan skipped (bss=%p media=%p empty=%d)",
              (void *)ic->ic_bss, (void *)ic->ic_media.ifm_cur,
              RB_EMPTY(&ic->ic_tree) ? 1 : 0);
        return;
    }
    /*
     * The desired SSID can be cleared while the firmware scan runs (see the
     * snapshot at the top). Put it back so end_scan still picks the network the
     * user asked for instead of degenerating into a plain scan.
     */

    if (wantLen != 0 &&
        (ic->ic_des_esslen != wantLen ||
         memcmp(ic->ic_des_essid, wantSsid, wantLen) != 0)) {
        memcpy(ic->ic_des_essid, wantSsid, wantLen);
        ic->ic_des_esslen = (u_int)wantLen;
    }

    MWLOG("join-thread: calling ieee80211_end_scan()");
    ieee80211_end_scan(&ic->ic_ac.ac_if);

    ic->ic_flags |= IEEE80211_F_ASCAN;
    if (ic->ic_state != IEEE80211_S_SCAN) {
        fSoftc.swEndSelected++;
        mwTrace("endscan selected");
        MWLOG("join-thread: end_scan selected a BSS, state=%d", (int)ic->ic_state);
    } else {
        fSoftc.swEndDeclined++;
        fSoftc.joinDeclinedAt = mwAbsMs();
        mwTrace("endscan declined");
    }
    mwPublishStatus();
}

bool
Marvell8897::hwStartJoinThread()
{
    const UInt32 expired = __atomic_load_n(&fSoftc.expiredJoin, __ATOMIC_ACQUIRE);
    if (expired && expired == __atomic_load_n(&fSoftc.joinGeneration, __ATOMIC_ACQUIRE))
        return false; // only a new profile request may restart a silent supplicant
    /*
     * Hard precondition, added after the boot panic: the boot radio thread owns
     * the chip until it has finished bring-up + first scan and set scanDone. A
     * join that started earlier would re-enter hwScan() concurrently.
     */
    if (fSoftc.joinHoldUntil != 0) {
        const UInt64 nowh = mwAbsMs();
        if (nowh < fSoftc.joinHoldUntil) {
            MWLOG("join-thread: held for another %u ms (the AP stopped answering "
                  "our handshakes; see the loop breaker)",
                  (unsigned)(fSoftc.joinHoldUntil - nowh));
            return false;
        }
        fSoftc.joinHoldUntil = 0;
    }
    if (!fSoftc.radioUp || !fSoftc.scanDone || fSoftc.radioDegraded) {
        MWLOG("join-thread: refused (up=%d scanDone=%d degraded=%d)",
              (int)fSoftc.radioUp, (int)fSoftc.scanDone, (int)fSoftc.radioDegraded);
        return false;
    }

    fSoftc.joinGen++;
    if (fSoftc.joinPending)
        return true;

    fSoftc.joinPending = 1;
    thread_t th = NULL;
    const kern_return_t kr =
        kernel_thread_start(&Marvell8897::hwJoinThreadEntry, this, &th);
    if (kr != KERN_SUCCESS) {
        fSoftc.joinPending = 0;
        MWLOG("join-thread: start failed 0x%x", kr);
        return false;
    }
    thread_deallocate(th);
    return true;
}
