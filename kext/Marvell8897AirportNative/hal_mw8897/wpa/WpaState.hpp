// AirportMarvell for Marvell 88W8897
// Per-adapter WPA and Enterprise state copyright (c) 2026 Xiufeng-dev
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

struct MwWpaState {
    bool     enterprise;  // immutable between association and disconnect
    UInt8    gtkSlots;
    bool     enabled;
    bool     prepared;
    bool     installed;     /* firmware holds a PTK/GTK from hwInstallKey */
    bool     gtkValid;      /* a group key is installed at gtkIdx */
    UInt8    gtkIdx;        /* its key index from msg3 */
    UInt32   eapolSeen;     /* every 0x888e frame that reached the handler */
    UInt32   eapolFromAp;   /* ... of which the source was wpaState.ap */
    UInt32   lastKi;        /* key-info of the last EAPOL-Key frame */

    UInt32   assocSeq;

    bool     preferFileKey;
    /*
     * Whether THIS association installed a key at all. Reset by every
     * mwWpaPrepare() and set when msg3 verifies and the PTK goes in, so
     * "prepared but no key ever installed" is exactly "the PMK did not work".
     * wpaState.installed could not answer that: it survives across networks, so
     * switching away from a working AP left it true and hid the failure.
     */
    bool     keysThisAssoc;
    UInt32   msg2Ok;        /* msg2 transmissions the TX path accepted */
    UInt32   msg2Fail;
    UInt8    psk[64];
    UInt32   pskLen;

    UInt8    pskSsid[IEEE80211_NWID_LEN];
    UInt32   pskSsidLen;
    /*
     * Where the key for the current association came from:
     *   1 = PSK file (SSID:password or a bare line)
     *   2 = mw8897.wpa_psk boot-arg
     *   3 = the system (password typed in System Settings / the Keychain;
     *       airportd hands the derived PMK over in ic_psk)
     * Published as mw8897.wpa.src because the unified log loses whole boots on
     * this machine and "which key did it use" is the first question when a
     * WPA2 join stalls at msg3.
     */
    UInt32   keySrc;
    UInt8    pmk[32];
    UInt8    snonce[32];
    UInt8    anonce[32];
    UInt8    ptk[64];
    UInt8    sta[6];
    UInt8    ap[6];
    UInt8    replay[8];
    UInt8    lastMsg3Replay[8];
    bool     haveAnonce;
    UInt32   msg1Count;
    UInt32   msg3Count;
    UInt32   keyResultPtk;
    UInt32   keyResultGtk;
    /* GTK rekeys (group key handshake) answered and installed, and failures. */
    UInt32   groupReKeys;
    UInt32   groupReKeyFail;
    /* Full RSN IE: 0x30, length, then the 20-byte body (CCMP/PSK). */
    UInt8    rsn[32];
    UInt32   rsnLen;
};

// As with wpaState the 8897 HAL has one instance. chPtrLock protects the
// control FIFO and key slots, never held across a command or IO80211 call.
struct MwEapFrame {
    UInt32 length;
    UInt8 bytes[sizeof(MwTxPacket::eth)];
};

struct MwTrafficKey {
    UInt8 bytes[16], pn[8], index;
    bool valid;
};

struct MwEnterprise {
    MwEapFrame queue[MwRingDepth];
    UInt32 head, count, generation;
    MwTrafficKey pending[2], installed[5]; // PTK then GTK slots 0..3
    UInt32 received, sent, m4, errors;
    UInt64 started, progress;
    enum Phase { Idle, AwaitIdentity, AwaitSystemTx, Exchanging, AwaitKeys, Open, Failed };
    Phase phase() const {
        if (!live) return Idle;
        if (failed) return Failed;
        if (authorized) return Open;
        if (m4) return AwaitKeys;
        if (sent) return Exchanging;
        return received ? AwaitSystemTx : AwaitIdentity;
    }
    bool expired(UInt64 now) const {
        if (!live || authorized || failed || now < started || now < progress) return false;
        // Do not let repeated Identity requests extend a silent client forever.
        UInt64 limit = m4 ? 10000 : sent ? 60000 : received ? 20000 : 45000;
        return now - progress >= limit || now - started >= 120000;
    }
    bool pairwiseReady;
    bool live, clear, failed, authorized;
    bool busy() const { return clear || pending[0].valid || pending[1].valid; }
    void reset(bool enable, UInt64 now) {
        const UInt32 next = generation + 1;
        bzero(this, sizeof(*this));
        generation = next;
        live = enable;
        if (enable) started = progress = now;
    }
    bool stage(bool group, UInt32 index, const UInt8 *key, UInt32 len,
               const UInt8 *rsc, UInt32 rscLen) {
        if (!key || len != 16 || index > 3 || (!group && index) ||
            (rscLen && (!rsc || (rscLen != 6 && rscLen != 8)))) return false;
        MwTrafficKey &slot = pending[group];
        const MwTrafficKey &old = installed[group ? 1 + index : 0];
        // A replayed callback must not reset the firmware packet number.
        if (slot.valid) return slot.index == index && !memcmp(slot.bytes, key, len);
        if (old.valid && !memcmp(old.bytes, key, len)) return true;
        bzero(&slot, sizeof(slot));
        memcpy(slot.bytes, key, len);
        if (rscLen) memcpy(slot.pn, rsc, 6);
        slot.index = (UInt8)index;
        slot.valid = true;
        return true;
    }
    int nextKey(bool drained) const {
        if (!live || clear || failed || count || !drained || !m4) return -1;
        if (pending[0].valid) return pairwiseReady ? 0 : -1;
        return installed[0].valid && pending[1].valid ? 1 : -1;
    }
    bool complete(bool group, bool ok) {
        MwTrafficKey &slot = pending[group];
        if (!ok) {
            failed = true;
            authorized = false;
            ++errors;
            bzero(pending, sizeof(pending));
            return false;
        }
        if (!group) pairwiseReady = false;
        installed[group ? 1 + slot.index : 0] = slot;
        bzero(&slot, sizeof(slot));
        if (group && installed[0].valid && !authorized) {
            authorized = true;
            return true;
        }
        return false;
    }
};
