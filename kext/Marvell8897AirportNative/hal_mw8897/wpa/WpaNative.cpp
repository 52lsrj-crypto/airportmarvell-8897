/*
 * WPA2-CCMP. Personal uses the HAL four-way handshake. Enterprise
 * hands EAP and EAPOL-Key to IO80211 and receives only CCMP traffic keys.
 * Firmware KEY_MATERIAL v2 and the controlled port are shared.
 *
 * This file is included at the end of Marvell8897.cpp; that is deliberate (the
 * Xcode target lists only Marvell8897.cpp) and gives the member functions access
 * to hwSendCommand()/hwTxSend().
 */

#include <pexpert/pexpert.h>
#include <sys/vnode.h>      /* vnode_open/vn_rdwr: read the PSK file below */
#include <sys/fcntl.h>

#define WPA_KEYINFO_MCAST    (1u << 0)
#define WPA_KEYINFO_UNICAST  (1u << 1)
#define WPA_KEYINFO_ENABLED  (1u << 2)
#define WPA_KEYTYPE_AES      2u

struct MwWpaState {
    bool     enterprise;  // immutable between association and disconnect
    UInt8    gtkSlots;
    bool     enabled;
    bool     prepared;
    bool     installed;     /* firmware holds a PTK/GTK from hwInstallKey */
    bool     gtkValid;      /* a group key is installed at gtkIdx */
    UInt8    gtkIdx;        /* its key index from msg3 */
    UInt32   eapolSeen;     /* every 0x888e frame that reached the handler */
    UInt32   eapolFromAp;   /* ... of which the source was gWpa.ap */
    UInt32   lastKi;        /* key-info of the last EAPOL-Key frame */
    /*
     * Per-association sequence number, and it is load-bearing (2026-11-06).
     *
     * mwWpaSnonce() is deterministic in (PMK, ANonce, counter, scratch), so the
     * counter is what makes each association's SNonce - and therefore each
     * msg2 - different. It used to be msg1Count, which grew monotonically
     * across associations; resetting msg1Count per association (below) removed
     * that variation and every retry re-sent a byte-identical msg2 with the
     * same ANonce and the same replay counter. Measured 2026-11-06 19:30 on the
     * test hotspot: wpa.msg2ok=65, wpa.msg3=0, and 65 msg1 retransmissions from
     * the AP - it was dropping our duplicate msg2. The two counters are now
     * separate on purpose: assocSeq varies the nonce, msg1Count budgets the
     * retransmissions of one handshake.
     */
    UInt32   assocSeq;
    /*
     * Set when the system PMK produced a handshake that never got msg3.
     *
     * airportd hands the same ic_psk to every join, and measured 2026-11-06 it
     * kept handing over a key that this AP rejects (wpa.pmkfp=[redacted] while the
     * PMK that actually completed the handshake was [redacted]). The user's
     * symptom was "switching to another WPA2 AP fails": association succeeded,
     * msg2 went out, msg3 never came. The next association for that SSID now
     * tries the PSK file first, once, before giving up.
     */
    bool     preferFileKey;
    /*
     * Whether THIS association installed a key at all. Reset by every
     * mwWpaPrepare() and set when msg3 verifies and the PTK goes in, so
     * "prepared but no key ever installed" is exactly "the PMK did not work".
     * gWpa.installed could not answer that: it survives across networks, so
     * switching away from a working AP left it true and hid the failure.
     */
    bool     keysThisAssoc;
    UInt32   msg2Ok;        /* msg2 transmissions the TX path accepted */
    UInt32   msg2Fail;
    UInt8    psk[64];
    UInt32   pskLen;
    /*
     * Which network that PSK belongs to (2026-11-02).
     *
     * The file used to hold a single password for the whole kext, so exactly
     * one WPA2 network could ever be opened - on the target that was the test
     * hotspot, and every other WPA2 AP failed the 4-way handshake while looking
     * like "this driver cannot connect to anything else". The file now takes one
     * entry per line (`SSID:password`, or a bare password as the default), and
     * the cached PSK is re-read whenever the target SSID changes.
     */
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

static MwWpaState gWpa;

// As with gWpa the 8897 HAL has one instance. chPtrLock protects the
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
    void reset(bool enable) {
        const UInt32 next = generation + 1;
        bzero(this, sizeof(*this));
        generation = next;
        live = enable;
        if (enable) started = progress = mwAbsMs();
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

static MwEnterprise gEnt;
// Publish a snapshot to hot paths that can already hold chPtrLock.
enum { MwEapWork = 1, MwEapOpen = 2 };
static UInt32 gEapStatus;
static void mwEapPublishLocked()
{
    const UInt32 value = (gEnt.count || gEnt.busy() ? MwEapWork : 0) |
        (gEnt.live && !gEnt.failed && gEnt.authorized ? MwEapOpen : 0);
    __atomic_store_n(&gEapStatus, value, __ATOMIC_RELEASE);
}
static UInt32 mwEapStatus()
{
    return __atomic_load_n(&gEapStatus, __ATOMIC_ACQUIRE);
}

static bool mwEapValid(const UInt8 *p, UInt32 n, const UInt8 *peer, bool tx)
{
    static const UInt8 pae[] = {1, 0x80, 0xc2, 0, 0, 3};
    if (!p || n < 18 || p[12] != 0x88 || p[13] != 0x8e ||
        !p[14] || p[14] > 3 ||
        (memcmp(p + (tx ? 0 : 6), peer, 6) && (!tx || memcmp(p, pae, 6))))
        return false;
    const UInt32 len = ((UInt32)p[16] << 8) | p[17];
    if (len > n - 18) return false;
    switch (p[15]) {
        case 0: // EAP packet
            return len >= 4 && (((UInt32)p[20] << 8) | p[21]) == len;
        case 1: case 2: return len == 0; // Start, Logoff
        case 3: // RSN EAPOL-Key, including its key data length
            return len >= 95 && p[18] == 2 &&
                (((UInt32)p[111] << 8) | p[112]) == len - 95;
        default: return false;
    }
}

// Called only for a validated outgoing RSN frame. Apple verifies the MIC.
// Pairwise + MIC + Secure, no ACK/Install/Request/Error, no key data.
static bool mwIsM4(const UInt8 *p)
{
    if (p[15] != 3 || p[16] || p[17] != 95) return false;
    const UInt16 ki = ((UInt16)p[19] << 8) | p[20];
    return (ki & 0x1fc8) == 0x0308;
}

// net80211 may clear the selected BSS as soon as the ioctl returns.
// Disconnect the actual firmware peer on the worker, never the next AP.
void Marvell8897::mwCancelAssociation()
{
    const UInt32 epoch = fSoftc.sta.session();
    mwRequestEnterprise(false);
    if (fSoftc.assocAid && fSoftc.sta.active(epoch)) {
        __atomic_store_n(&fSoftc.retireEpoch, epoch, __ATOMIC_RELEASE);
        mwSignalWork();
    }
}

void Marvell8897::mwRequestEnterprise(bool enabled)
{
    __atomic_add_fetch(&fSoftc.joinGeneration, 1u, __ATOMIC_ACQ_REL);
    if (fSoftc.chPtrLock) {
        IOLockLock(fSoftc.chPtrLock);
        if (gEnt.live) {
            ++fSoftc.eapCancelled;
            gEnt.reset(false);
            mwEapPublishLocked();
        }
        IOLockUnlock(fSoftc.chPtrLock);
    }
    __atomic_store_n(&fSoftc.enterpriseWanted, (UInt32)enabled, __ATOMIC_RELEASE);
}

bool Marvell8897::mwEnterpriseRequested() const
{
    return __atomic_load_n(&fSoftc.enterpriseWanted, __ATOMIC_ACQUIRE) != 0;
}

bool Marvell8897::mwEnterpriseActive() const
{
    return gWpa.enterprise;
}

bool Marvell8897::mwEnterpriseBlocked() const
{
    return gWpa.enterprise && (!mwEnterpriseRequested() || mwEapStatus() != MwEapOpen);
}

void Marvell8897::mwEnterpriseResetLocked(bool starting)
{
    if (gEnt.live || (starting && gWpa.enterprise))
        gEnt.reset(starting && gWpa.enterprise);
    mwEapPublishLocked();
}

bool Marvell8897::mwEnterpriseRx(const UInt8 *frame, UInt32 len)
{
    if (!fSoftc.chPtrLock) return false;
    IOLockLock(fSoftc.chPtrLock);
    if (!gEnt.live || gEnt.failed || !mwEnterpriseRequested() || !fSoftc.assocAid ||
        fSoftc.sta.closing || !mwEapValid(frame, len, fSoftc.sta.peer, false)) {
        ++gEnt.errors;
        IOLockUnlock(fSoftc.chPtrLock);
        return false;
    }
    if (!gEnt.received || gEnt.sent) gEnt.progress = mwAbsMs();
    ++gEnt.received;
    IOLockUnlock(fSoftc.chPtrLock);
    ++gWpa.eapolSeen;
    ++gWpa.eapolFromAp;
    return true;
}

// main.c:775 and wmm.c:788. Bypass ordinary WMM and A-MSDU even after
// the controlled port opens. The caller always retains its own mbuf.
int Marvell8897::mwEnterpriseOutput(mbuf_t packet)
{
    if (!gWpa.enterprise) return 0;
    UInt8 type[2];
    const size_t n = mbuf_pkthdr_len(packet);
    if (n < 14 || mbuf_copydata(packet, 12, 2, type)) return -1;
    if (type[0] != 0x88 || type[1] != 0x8e) return (mwEapStatus() & MwEapOpen) ? 0 : -1;
    if (!fSoftc.chPtrLock) return -1;
    int result = -1;
    IOLockLock(fSoftc.chPtrLock);
    if (gEnt.live && !gEnt.failed && mwEnterpriseRequested() && fSoftc.assocAid &&
        !fSoftc.sta.closing && gEnt.count < MwRingDepth && n <= sizeof(MwEapFrame::bytes)) {
        MwEapFrame &p = gEnt.queue[(gEnt.head + gEnt.count) % MwRingDepth];
        if (!mbuf_copydata(packet, 0, n, p.bytes) &&
            mwEapValid(p.bytes, (UInt32)n, fSoftc.sta.peer, true)) {
            memcpy(p.bytes + 6, fSoftc.mac, 6);
            p.length = (UInt32)n;
            ++gEnt.count;
            ++fSoftc.eapQueued;
            result = 1;
        } else bzero(&p, sizeof(p));
    }
    if (result < 0) ++gEnt.errors;
    mwEapPublishLocked();
    IOLockUnlock(fSoftc.chPtrLock);
    if (result > 0) mwSignalWork();
    return result;
}

IOReturn Marvell8897::mwEnterpriseKey(bool clear, bool group, UInt32 index,
                                  const UInt8 *key, UInt32 len, const UInt8 *rsc,
                                  UInt32 rscLen, const UInt8 *peer)
{
    static const UInt8 zero[6] = {};
    static const UInt8 broadcast[6] = {255,255,255,255,255,255};
    if (!fSoftc.chPtrLock || !peer) return kIOReturnNotReady;
    IOReturn result = clear ? kIOReturnSuccess : kIOReturnNotReady;
    IOLockLock(fSoftc.chPtrLock);
    if (gEnt.live && mwEnterpriseRequested() && fSoftc.assocAid &&
        fSoftc.ic.ic_state == IEEE80211_S_RUN && !fSoftc.sta.closing &&
        (!memcmp(peer, zero, 6) || !memcmp(peer, fSoftc.sta.peer, 6) ||
         (group && !memcmp(peer, broadcast, 6)))) {
        if (clear) {
            gEnt.reset(true);
            gEnt.clear = true;
            if (fSoftc.ic.ic_bss) fSoftc.ic.ic_bss->ni_port_valid = 0;
        } else if (!gEnt.failed) {
            result = gEnt.stage(group, index, key, len, rsc, rscLen)
                ? kIOReturnSuccess : kIOReturnBadArgument;
        }
    }
    if (result != kIOReturnSuccess) ++gEnt.errors;
    mwEapPublishLocked();
    IOLockUnlock(fSoftc.chPtrLock);
    if (result == kIOReturnSuccess) mwSignalWork();
    return result;
}

// Called only by the PCIe worker. Never wait on IO80211 while holding a
// driver lock. If the ring is full the FIFO retains ownership for retry.
void Marvell8897::mwServiceEnterprise()
{
    if (!fSoftc.chPtrLock || !fSoftc.assocAid || !mwEnterpriseRequested() ||
        fSoftc.ic.ic_state != IEEE80211_S_RUN || fSoftc.sta.closing ||
        fSoftc.linkLostPending || fSoftc.chipGate || fSoftc.cmdInFlight) return;
    if (mwEapStatus() == MwEapOpen) return;
    const UInt32 token = mwChipTake(&fSoftc, MW_GATE_KEYS, 0, "enterprise");
    if (!token) return;
    static MwEapFrame frame; // single worker, no MTU-sized kernel stack copy
    MwTrafficKey key = {};
    IOLockLock(fSoftc.chPtrLock);
    const UInt32 epoch = fSoftc.sta.session(), generation = gEnt.generation;
    if (gEnt.expired(mwAbsMs())) {
        const UInt32 request = __atomic_load_n(&fSoftc.joinGeneration, __ATOMIC_ACQUIRE);
        __atomic_store_n(&fSoftc.expiredJoin, request, __ATOMIC_RELEASE);
        fSoftc.eapLastTimeout = gEnt.phase();
        ++fSoftc.eapTimeouts;
        gEnt.reset(false);
        mwEapPublishLocked();
        IOLockUnlock(fSoftc.chPtrLock);
        // Only retire the timed out association. Let the OS choose the next
        // profile, never run the personal PSK fallback for an enterprise AP.
        if (fSoftc.sta.active(epoch) &&
            request == __atomic_load_n(&fSoftc.joinGeneration, __ATOMIC_ACQUIRE)) {
            mwWpaSetPort(false);
            (void)mwDeauthCurrent();
            fSoftc.linkLostPending = 1;
        }
        mwChipPut(&fSoftc, token);
        return;
    }
    const bool clear = gEnt.clear;
    const bool send = !clear && gEnt.count && fSoftc.eapolBudget && mwTxBdNotFull();
    const int slot = gEnt.nextKey(mwTxBdEmpty(fSoftc.txRd));
    if (send) frame = gEnt.queue[gEnt.head];
    if (slot >= 0) key = gEnt.pending[slot];
    IOLockUnlock(fSoftc.chPtrLock);

    bool ok = false;
    if (clear) {
        ok = mwWpaClearKeys();
        gWpa.keysThisAssoc = false;
    } else if (send) {
        ok = hwTxSend(frame.bytes, frame.length, 0, 1, epoch, 0);
    } else if (slot >= 0) {
        ok = hwInstallKey(WPA_KEYINFO_ENABLED | (slot ? WPA_KEYINFO_MCAST : WPA_KEYINFO_UNICAST),
                          sizeof(key.bytes), key.bytes, key.index, key.pn);
    }
    bool open = false, fail = false;
    IOLockLock(fSoftc.chPtrLock);
    if (gEnt.live && gEnt.generation == generation && fSoftc.sta.active(epoch) &&
        !fSoftc.linkLostPending && mwEnterpriseRequested()) {
        if (clear) {
            gEnt.clear = false;
            if (!ok) {
                ++gEnt.errors;
                gEnt.failed = fail = true;
            }
        }
        else if (send && ok) {
            gEnt.progress = mwAbsMs();
            ++gEnt.sent;
            if (mwIsM4(frame.bytes)) {
                ++gEnt.m4;
                gEnt.pairwiseReady = true;
            }
            bzero(&gEnt.queue[gEnt.head], sizeof(frame));
            gEnt.head = (gEnt.head + 1) % MwRingDepth;
            --gEnt.count;
        } else if (slot >= 0) {
            if (slot) {
                gWpa.keyResultGtk = ok ? 0 : 0xffff;
                if (ok) {
                    if (gWpa.gtkValid) ++gWpa.groupReKeys;
                    gWpa.gtkValid = true;
                    gWpa.gtkIdx = key.index;
                    gWpa.gtkSlots |= 1u << key.index;
                }
            } else gWpa.keyResultPtk = ok ? 0 : 0xffff;
            gEnt.progress = mwAbsMs();
            open = gEnt.complete(slot != 0, ok);
            fail = !ok;
        }
    }
    mwEapPublishLocked();
    IOLockUnlock(fSoftc.chPtrLock);
    bzero(&key, sizeof(key));
    if (send) bzero(&frame, sizeof(frame));
    if (fail) {
        mwWpaSetPort(false);
        mwWpaClearKeys();
        if (mwDeauthCurrent()) fSoftc.linkLostPending = 1;
    } else if (open) {
        mwWpaSetPort(true);
    }
    mwChipPut(&fSoftc, token);
}


/*
 * SNonce without <libkern/OSRandomSource.h> (not present in the 12.7.6 kext
 * SDK). SHA-1 over PMK|ANonce|msg1 counter|chip scratch gives a fresh nonce
 * for every new ANonce; retransmitted msg1 keeps the same SNonce because the
 * caller only regenerates when ANonce changes.
 */
static void
mwWpaSnonce(UInt8 out[32], const UInt8 pmk[32], const UInt8 anonce[32],
            UInt32 counter, UInt32 scratch)
{
    UInt8 seed[32 + 32 + 4 + 4];
    UInt8 d1[20], d2[20];
    memcpy(seed, pmk, 32);
    memcpy(seed + 32, anonce, 32);
    memcpy(seed + 64, &counter, 4);
    memcpy(seed + 68, &scratch, 4);
    wpaSha1(seed, sizeof(seed), d1);
    wpaSha1(d1, sizeof(d1), d2);
    memcpy(out, d1, 20);
    memcpy(out + 20, d2, 12);
    bzero(seed, sizeof(seed));
}

/* Defined further down; declared here because mwWpaRetryWithFileKey() needs it. */
static bool mwWpaReadPskFor(const UInt8 *ssid, UInt32 ssidLen, char *out, UInt32 cap);

bool
Marvell8897::mwWpaActive()
{
    return gWpa.enabled;
}

// mwifiex join.c/sta_cmdresp.c: a WPA association blocks scans until
// KEY_MATERIAL confirms the group key. The local data port may open
// earlier after PTK installation, so do not treat it as proof of GTK.
bool
Marvell8897::mwWpaScanReady()
{
    return !gWpa.enabled || gWpa.gtkValid;
}

/*
 * Ask for one retry with the PSK-file key.
 *
 * Called by the stalled-handshake watchdog: the association succeeded, msg1 and
 * our msg2 happened, and msg3 never came, which on this hardware means the AP
 * rejected our MIC - i.e. the PMK is not this network's password. airportd's key
 * is the usual suspect (measured 2026-11-06: it kept handing over [redacted] for a
 * hotspot that only accepts [redacted]), and the file is the only other source
 * that can rescue the switch. One attempt per episode; if the file has no entry
 * for this SSID nothing changes.
 */
void
Marvell8897::mwWpaRetryWithFileKey()
{
    struct ieee80211com *ic = &fSoftc.ic;
    if (!gWpa.enabled || gWpa.enterprise || ic->ic_bss == NULL || gWpa.keySrc != 3)
        return;
    char probe[64];
    bzero(probe, sizeof(probe));
    const bool have = mwWpaReadPskFor(ic->ic_bss->ni_essid, ic->ic_bss->ni_esslen,
                                      probe, (UInt32)sizeof(probe) - 1);
    bzero(probe, sizeof(probe));
    if (!have)
        return;
    gWpa.preferFileKey = true;
    MWLOG("wpa: the next association for \"%.*s\" will use the PSK-file key "
          "(the system key never produced msg3)",
          (int)ic->ic_bss->ni_esslen, (const char *)ic->ic_bss->ni_essid);
}

/*
 * Parse the PSK boot-arg, derive PMK = PBKDF2(HMAC-SHA1, psk, ssid, 4096, 32)
 * and build the RSN IE body. Called on the association thread, never on the
 * kext-loading thread.
 */
#define MW8897_PSK_FILE "/Library/Preferences/com.dsh.mw8897.psk"

/*
 * The PSK normally comes from the boot-arg mw8897.wpa_psk. On this machine the
 * OpenCore config rewrites NVRAM boot-args on every boot, and EFI-SAFETY.md §0
 * forbids editing them, so the owner chose a root-only file instead:
 *   0600 root:wheel /Library/Preferences/com.dsh.mw8897.psk
 * Since 2026-11-02 that file may hold one entry per network ("SSID:password");
 * a bare password line is the default for every network, which is exactly the
 * old single-password behaviour. The boot-arg, when present, is global.
 * Safe here because mwWpaPrepare() runs on the association thread, never on the
 * kext-loading thread, so vnode I/O cannot block boot.
 */

/*
 * Look up the password for one network.
 *
 * File format (2026-11-02), one entry per line:
 *     SSID:password        ':' or a TAB separates the network from its key
 *     password             a bare line is the default for every network
 * '#' comments and blank lines are ignored. A single bare line therefore keeps
 * the old behaviour of a file that holds one password for everything.
 *
 * Before this, one password served the whole kext with no idea which network it
 * belonged to, so only the one configured WPA2 AP could ever complete the
 * 4-way handshake - every other WPA2 network failed with no data, which is what
 * "it can only connect to the test hotspot" was.
 */
static bool
mwWpaReadPskFor(const UInt8 *ssid, UInt32 ssidLen, char *out, UInt32 cap)
{
    if (out == NULL || cap == 0)
        return false;

    vfs_context_t ctx = vfs_context_current();
    vnode_t vp = NULL;
    if (vnode_open(MW8897_PSK_FILE, FREAD, 0, 0, &vp, ctx) != 0 || vp == NULL)
        return false;

    char buf[1024];
    bzero(buf, sizeof(buf));
    int total = 0;
    while (total < (int)sizeof(buf) - 1) {
        int resid = 0;
        const int want = (int)sizeof(buf) - 1 - total;
        const int err = vn_rdwr(UIO_READ, vp, buf + total, want, total,
                                UIO_SYSSPACE, IO_NODELOCKED,
                                vfs_context_ucred(ctx), &resid,
                                vfs_context_proc(ctx));
        if (err != 0)
            break;
        const int got = want - resid;
        if (got <= 0)
            break;
        total += got;
    }
    vnode_close(vp, FREAD, ctx);
    if (total <= 0) {
        bzero(buf, sizeof(buf));
        return false;
    }

    char def[64];
    bzero(def, sizeof(def));
    bool haveDef = false;
    bool found = false;

    int i = 0;
    while (i < total && !found) {
        /* One line. */
        int end = i;
        while (end < total && buf[end] != '\n' && buf[end] != '\r')
            end++;
        const int lineLen = end - i;
        char *line = buf + i;
        i = (end < total) ? end + 1 : total;
        if (lineLen <= 0)
            continue;

        /* Trim leading/trailing blanks. */
        int b = 0, e = lineLen;
        while (b < e && (line[b] == ' ' || line[b] == '\t'))
            b++;
        while (e > b && (line[e - 1] == ' ' || line[e - 1] == '\t'))
            e--;
        if (b >= e || line[b] == '#')
            continue;

        /* Separator: ':' or TAB. */
        int sep = -1;
        for (int k = b; k < e; k++) {
            if (line[k] == ':' || line[k] == '\t') {
                sep = k;
                break;
            }
        }
        if (sep < 0) {
            /* Bare password: the default entry. */
            const int n = e - b;
            if (n >= 8 && n <= 63) {
                memcpy(def, line + b, n);
                def[n] = '\0';
                haveDef = true;
            }
            continue;
        }

        const int keyLen = sep - b;
        int valB = sep + 1;
        while (valB < e && (line[valB] == ' ' || line[valB] == '\t'))
            valB++;
        const int valLen = e - valB;
        if ((UInt32)keyLen != ssidLen || valLen < 8 || valLen > 63)
            continue;
        if (memcmp(line + b, ssid, ssidLen) != 0)
            continue;

        if ((UInt32)valLen > cap)
            continue;
        memcpy(out, line + valB, valLen);
        out[valLen] = '\0';
        found = true;
    }

    if (!found && haveDef) {
        UInt32 n = 0;
        while (n < sizeof(def) && def[n] != '\0')
            n++;
        if (n <= cap) {
            memcpy(out, def, n);
            out[n] = '\0';
            found = true;
        }
    }
    bzero(def, sizeof(def));
    bzero(buf, sizeof(buf));
    return found;
}

// ieee80211_choose_rsnparams already narrowed the selected BSS. Do not
// copy an AP's entire list of suites or an unverified PMKID into ASSOCIATE.
static void mwBuildRsn(bool enterprise)
{
    static const UInt8 rsne[] = {
        0x30, 20, 1, 0,
        0x00, 0x0f, 0xac, 0x04,        // group CCMP
        1, 0, 0x00, 0x0f, 0xac, 0x04,  // pairwise CCMP
        1, 0, 0x00, 0x0f, 0xac, 0x02,  // default AKM PSK
        0, 0
    };
    memcpy(gWpa.rsn, rsne, sizeof(rsne));
    if (enterprise) gWpa.rsn[19] = 1;  // 00:0f:ac:1, 802.1X
    gWpa.rsnLen = sizeof(rsne);
    gWpa.enabled = gWpa.prepared = true;
    gWpa.enterprise = enterprise;
}

bool
Marvell8897::mwWpaPrepare()
{
    struct ieee80211com *ic = &fSoftc.ic;
    struct ieee80211_node *ni = ic->ic_bss;

    if (ni == NULL || ni->ni_esslen == 0 || ni->ni_esslen > 32)
        return false;

    /*
     * A stored PSK must not leak onto networks it cannot open: appending the
     * RSN IE to an open hotspot got the association rejected with status 46
     * (2026-10-30 19:17), and gWpa keeps the PSK for the kext's lifetime, so
     * without this guard switching back to the open hotspot needed a reboot.
     */
    /*
     * Decide from the firmware's own scan descriptor, not from net80211.
     *
     * The open test hotspot ends up with ni_rsnie_tlv != NULL even though its
     * descriptor has no RSN element (measured 2026-10-30 20:21: the HAL
     * appended an RSN IE and the AP answered status 46). ieRsn[] is filled from
     * the descriptor at scan time, keyed by BSSID; fall back to the net80211
     * pointer only when the AP is not in the cache.
     */
    bool rsnKnown = false, rsnOn = false;
    for (UInt32 i = 0; i < fSoftc.ieCount && i < MW8897_IE_CACHE_SLOTS; i++) {
        if (IEEE80211_ADDR_EQ(fSoftc.ieBssid[i], ni->ni_bssid)) {
            rsnKnown = true;
            rsnOn = fSoftc.ieRsn[i] != 0;
            break;
        }
    }
    const bool enterprise = mwEnterpriseRequested();
    if (enterprise || gWpa.enterprise) {
        const UInt32 serial = gWpa.assocSeq;
        bzero(&gWpa, sizeof(gWpa));
        gWpa.assocSeq = serial;
    }
    if (enterprise) {
        if ((rsnKnown && !rsnOn) || !(ni->ni_rsnprotos & IEEE80211_PROTO_RSN) ||
            !(ni->ni_rsnakms & IEEE80211_AKM_8021X) ||
            !(ni->ni_rsnciphers & IEEE80211_CIPHER_CCMP) ||
            ni->ni_rsngroupcipher != IEEE80211_CIPHER_CCMP ||
            (ni->ni_rsncaps & IEEE80211_RSNCAP_MFPR)) return false;
        IEEE80211_ADDR_COPY(gWpa.ap, ni->ni_bssid);
        IEEE80211_ADDR_COPY(gWpa.sta, ic->ic_myaddr);
        ++gWpa.assocSeq;
        mwBuildRsn(true);
        ni->ni_port_valid = 0;
        gWpa.keyResultPtk = gWpa.keyResultGtk = 0xffff;
#ifdef USE_APPLE_SUPPLICANT
        bzero(ic->ic_rsn_ie_override, sizeof(ic->ic_rsn_ie_override));
        memcpy(ic->ic_rsn_ie_override, gWpa.rsn, gWpa.rsnLen);
        return true;
#else
        return false;
#endif
    }
    if (rsnKnown ? !rsnOn : !(ni->ni_rsnprotos & IEEE80211_PROTO_RSN)) {
        mwWpaForget();
        return !(ic->ic_flags & IEEE80211_F_RSNON) &&
               !(ni->ni_capinfo & IEEE80211_CAPINFO_PRIVACY);
    }
    if (ni->ni_supported_rsnakms && !(ni->ni_supported_rsnakms & IEEE80211_AKM_PSK))
        return false;

    /*
     * The PMK from macOS, when there is one (2026-11-06).
     *
     * When the user types a password in System Settings (or the Keychain has
     * one), airportd derives the PMK itself and hands it over in
     * apple80211_assoc_data.ad_key; AirportMarvell::associateSSID() stores those
     * 32 bytes in ic->ic_psk and sets IEEE80211_F_PSK (AirportMarvell.cpp:190-191).
     * This HAL ignored all of that and only ever read the PSK file, so a
     * password typed in the UI could never connect the interface - which is
     * exactly what "typing the password in System Settings still fails" was.
     *
     * The system key wins over the file: it is the one the user just chose for
     * this network, and it needs no PBKDF2 because it is the PMK already.
     */
    bool systemPmk = false;
    /*
     * A previous handshake with this network's system key never reached msg3, so
     * let the PSK file have a turn first (see preferFileKey).
     */
    /*
     * Second trigger for the file-key fallback (2026-11-06 23:2x).
     *
     * The first one lived in the 6 s stalled-handshake watchdog, and it never
     * ran: airportd re-joins every ~3 s when the port stays closed, so each
     * association died before the watchdog could fire - measured, the switch
     * looped through assoc aid=0x…, msg1, msg2, no msg3, forever, with
     * wpa.src pinned at 3. The state that actually matters is visible right
     * here: this SSID, same BSSID, the previous attempt used the system key, and
     * not one key was ever installed - i.e. that key is wrong for this AP.
     */
    if (!gWpa.preferFileKey && gWpa.keySrc == 3 && !gWpa.keysThisAssoc &&
        IEEE80211_ADDR_EQ(gWpa.ap, ni->ni_bssid)) {
        gWpa.preferFileKey = true;
        MWLOG("wpa: the system key for \"%.*s\" produced no msg3 - trying the "
              "PSK-file key", (int)ni->ni_esslen, (const char *)ni->ni_essid);
    }
    bool skipSystemKey = false;
    if (gWpa.preferFileKey) {
        char probe[64];
        bzero(probe, sizeof(probe));
        gWpa.preferFileKey = false;          /* exactly one attempt */
        if (mwWpaReadPskFor(ni->ni_essid, ni->ni_esslen, probe,
                            (UInt32)sizeof(probe) - 1)) {
            skipSystemKey = true;
            MWLOG("wpa: retrying \"%.*s\" with the PSK-file key "
                  "(the system key never reached msg3)",
                  (int)ni->ni_esslen, (const char *)ni->ni_essid);
        } else {
            MWLOG("wpa: \"%.*s\" has no PSK-file entry either - the system key "
                  "is the only candidate left",
                  (int)ni->ni_esslen, (const char *)ni->ni_essid);
        }
        bzero(probe, sizeof(probe));
    }
    if ((ic->ic_flags & IEEE80211_F_PSK) != 0 && !skipSystemKey) {
        /*
         * A zero PMK is not a key. airportd hands an empty ad_key on a
         * preliminary association or when the keychain has nothing for this
         * SSID; fix20 also refuses to set F_PSK for a non-32-byte key, and
         * this guard keeps a 32-byte all-zero buffer from reaching the PRF.
         * Measured 2026-11-06: wpa.pmkfp=[redacted] is SHA-1 of 32 zero bytes,
         * and that PMK produced msg1/msg2 but never msg3 - exactly "password
         * entered, handshake never completes".
         */
        bool nonZero = false;
        for (UInt32 i = 0; i < (UInt32)sizeof(gWpa.pmk); i++) {
            if (ic->ic_psk[i] != 0) {
                nonZero = true;
                break;
            }
        }
        if (nonZero) {
            memcpy(gWpa.pmk, ic->ic_psk, sizeof(gWpa.pmk));
            systemPmk = true;
            gWpa.keySrc = 3;
            MWLOG("wpa: PMK taken from the system key for \"%.*s\" (password typed in "
                  "System Settings or the Keychain)",
                  (int)ni->ni_esslen, (const char *)ni->ni_essid);
        } else {
            MWLOG("wpa: the system key for \"%.*s\" is all zero (empty ad_key) - "
                  "ignoring it and using the PSK file/boot-arg",
                  (int)ni->ni_esslen, (const char *)ni->ni_essid);
        }
    }

    /*
     * Load the PSK for THIS network, every time an association is prepared.
     *
     * No cache: association happens rarely, the file is a few hundred bytes, and
     * this runs on the join thread. A cache keyed on the SSID (the first version
     * of this) still meant "I edited the password in the file and reconnected"
     * did nothing until the SSID changed or the kext was reloaded.
     *
     * A missing entry is not fatal to the association itself: no PSK means no
     * RSN IE is appended, which is exactly right for an open network and a
     * clear (status 46) refusal for a WPA2 one - the log says which.
     */
    if (!systemPmk) {
        char pass[64];
        bzero(pass, sizeof(pass));
        bool fromFile = false;
        bool have = PE_parse_boot_argn("mw8897.wpa_psk", pass,
                                       (int)sizeof(pass) - 1);
        if (!have) {
            /* No global boot-arg: look this network up in the file. */
            have = mwWpaReadPskFor(ni->ni_essid, ni->ni_esslen, pass,
                                   (UInt32)sizeof(pass) - 1);
            fromFile = have;
        }
        gWpa.pskLen = 0;
        gWpa.pskSsidLen = 0;
        if (!have) {
            /*
             * No key for this network: drop the previous network's supplicant
             * state as well. Leaving enabled/prepared set meant the EAPOL
             * handler kept answering msg1 with a PMK belonging to somebody
             * else, which looks like a handshake that starts and then stalls.
             */
            gWpa.enabled  = false;
            gWpa.prepared = false;
            gWpa.rsnLen   = 0;
            gWpa.haveAnonce = false;
            gWpa.msg1Count = 0;
            MWLOG("wpa: no PSK for \"%.*s\" and no default line - this network "
                  "cannot complete the handshake; add \"SSID:password\" to %s",
                  (int)ni->ni_esslen, (const char *)ni->ni_essid, MW8897_PSK_FILE);
            bzero(pass, sizeof(pass));
            return false;
        }
        UInt32 n = 0;
        while (n < sizeof(pass) && pass[n] != '\0')
            n++;
        if (n < 8 || n > 63) {
            MWLOG("wpa: PSK (%s) must be 8..63 characters (got %u)",
                  fromFile ? MW8897_PSK_FILE : "mw8897.wpa_psk", n);
            bzero(pass, sizeof(pass));
            return false;
        }
        memcpy(gWpa.psk, pass, n);
        gWpa.pskLen = n;
        gWpa.keySrc = fromFile ? 1 : 2;
        memcpy(gWpa.pskSsid, ni->ni_essid, ni->ni_esslen);
        gWpa.pskSsidLen = ni->ni_esslen;
        bzero(pass, sizeof(pass));
        MWLOG("wpa: PSK accepted for \"%.*s\" from %s (%u chars)",
              (int)ni->ni_esslen, (const char *)ni->ni_essid,
              fromFile ? "file" : "boot-arg", n);
    }

    if (gWpa.prepared &&
        IEEE80211_ADDR_EQ(gWpa.ap, ni->ni_bssid) &&
        (gWpa.pskLen != 0 || systemPmk)) {
        /*
         * Re-associating to the same BSS keeps the PMK and the RSN IE, but must
         * not keep the supplicant's per-association state.
         *
         * msg1Count is the msg1 retransmission budget (8, see
         * mwWpaHandleEapol) and it also seeds the SNonce, so a session that has
         * already burned it would silently stop answering msg1 on the second
         * association to the same AP - an association that completes and then
         * never opens its port. haveAnonce/msg3Count belong to the handshake
         * that just ended, not to this one.
         */
        gWpa.assocSeq++;
        gWpa.haveAnonce = false;
        gWpa.msg1Count  = 0;
        gWpa.msg3Count  = 0;
        return gWpa.enabled;
    }

    /* A system PMK is already the key: never re-derive over it. */
    if (!systemPmk)
        wpaDerivePmk(gWpa.psk, gWpa.pskLen, ni->ni_essid, ni->ni_esslen,
                     gWpa.pmk);
    IEEE80211_ADDR_COPY(gWpa.ap, ni->ni_bssid);
    IEEE80211_ADDR_COPY(gWpa.sta, ic->ic_myaddr);

    mwBuildRsn(false);
    gWpa.keysThisAssoc = false;   /* cleared for every new association */
    gWpa.assocSeq++;
    gWpa.haveAnonce = false;
    gWpa.msg1Count = 0;
    gWpa.msg3Count = 0;

    MWLOG("wpa: prepared \"%.*s\" psk=%u bytes, RSN IE %u bytes",
          (int)ni->ni_esslen, (const char *)ni->ni_essid,
          (unsigned)gWpa.pskLen, (unsigned)gWpa.rsnLen);
    return true;
}

UInt32
Marvell8897::mwWpaRsnIe(UInt8 *out, UInt32 cap)
{
    /* Association request carries the element body; msg2 carries the full IE. */
    const UInt32 bodyLen = (gWpa.rsnLen >= 2) ? gWpa.rsnLen - 2 : 0;
    if (!gWpa.enabled || out == NULL || cap < bodyLen || bodyLen == 0)
        return 0;
    memcpy(out, gWpa.rsn + 2, bodyLen);
    return bodyLen;
}

bool
Marvell8897::hwInstallKey(UInt16 keyInfo, UInt16 keyLen, const UInt8 *key,
                        UInt8 keyIdx, const UInt8 *pn)
{
    if (key == NULL || keyLen == 0 || keyLen > 32)
        return false;

    /*
     * KEY_PARAM_V2 layout, straight from mwifiex (sta_cmd.c:640-730):
     *
     *   TLV 0x019c (= PROPRIETARY_TLV_BASE_ID + 156, NOT the v1 0x0100)
     *   len 52 = KEY_PARAMS_FIXED_LEN(10) + aes{ pn[8], key_len, key[32] }
     *   mac_addr, key_idx, key_type = KEY_TYPE_ID_AES(2), key_info
     *
     * key_info is not just ENABLED|UNICAST:
     *   pairwise (mac = AP BSSID): ENABLED|UNICAST|TX_KEY|RX_KEY = 0x0036
     *   group    (mac = broadcast): ENABLED|MCAST|RX_KEY            = 0x0025
     *
     * The two earlier v2 attempts used the v1 TLV id and dropped the
     * TX/RX/group bits, which is why the firmware answered result=0x0000 and
     * then carried no data at all.
     */
    const bool group = (keyInfo & WPA_KEYINFO_MCAST) != 0;
    static const UInt8 kBcast[6] = { 0xff, 0xff, 0xff, 0xff, 0xff, 0xff };
    const UInt16 info = group
        ? (UInt16)(WPA_KEYINFO_ENABLED | WPA_KEYINFO_MCAST | 0x0020)
        : (UInt16)(WPA_KEYINFO_ENABLED | WPA_KEYINFO_UNICAST | 0x0010 | 0x0020);

    UInt8 body[64];
    bzero(body, sizeof(body));
    *(UInt16 *)(body + 0)  = 1;             /* action: SET */
    *(UInt16 *)(body + 2)  = 0x019C;        /* TLV_TYPE_KEY_PARAM_V2 */
    *(UInt16 *)(body + 4)  = 52;
    memcpy(body + 6, group ? kBcast : gWpa.ap, 6);
    /*
     * The GTK index comes from msg3's key_info bits 4..5; the AP encrypts
     * broadcast/multicast with exactly that index. Installing it at 0 made the
     * AP unable to decrypt our broadcast ARP - measured 22:34: the AP kept
     * ARPing for the client address although we answered every request, so it never
     * learned our MAC and could not deliver any unicast reply either.
     */
    body[12] = (UInt8)(keyIdx & 0x0f);      /* key_idx */
    body[13] = 2;                           /* KEY_TYPE_ID_AES */
    // sta_cmd.c:723-765, KEY_DEFAULT until the first group key.
    *(UInt16 *)(body + 14) = info | (gWpa.enterprise && !gWpa.gtkValid ? 0x0008 : 0);
    if (pn) memcpy(body + 16, pn, 6);  // CCMP receive packet number, little endian
    *(UInt16 *)(body + 24) = keyLen;
    memcpy(body + 26, key, keyLen);

    MwCmdReply resp;
    UInt16 size = 0, result = 0;
    const bool answered = hwSendCommand(HOSTCMD_KEY_MATERIAL, 1, 58,
                                        body, 2000, resp, &size, &result);
    bzero(body, sizeof(body));
    if (!answered) {
        MWLOG("wpa: KEY_MATERIAL info=0x%04x len=%u: no response",
              keyInfo, (unsigned)keyLen);
        return false;
    }
    MWLOG("wpa: KEY_MATERIAL info=0x%04x len=%u result=0x%04x",
          keyInfo, (unsigned)keyLen, result);
    if (result == 0) {
        gWpa.installed = true;
        /* This association's PMK worked: record it so the file-key fallback
         * cannot fire behind a handshake that already succeeded. */
        if ((keyInfo & WPA_KEYINFO_UNICAST) != 0)
            gWpa.keysThisAssoc = true;
    }
    return result == 0;
}

/*
 * Remove one key from the firmware.
 *
 * The firmware matches a key by (mac_addr, key_idx), not by keyIdx alone, so
 * the removal must repeat the install's addressing exactly: pairwise keys live
 * at (AP BSSID, idx 0), group keys at (broadcast, msg3 key_idx). Removing the
 * group key with the BSSID (as this used to) removed nothing - measured
 * 2026-10-30 23:1x: after a switch back to the same WPA2 AP the handshake
 * completed, the firmware reported the keys installed, and the AP still
 * ignored our encrypted frames, which is what a stale GTK plus a fresh one
 * looks like from the AP's side.
 */
bool
Marvell8897::hwRemoveKey(bool group, UInt8 keyIdx)
{
    /*
     * v2 REMOVE (mwifiex: action HostCmd_ACT_GEN_REMOVE = 4, TLV 0x019c,
     * len = KEY_PARAMS_FIXED_LEN, key_info = MCAST|UNICAST).
     */
    static const UInt8 kBcast[6] = { 0xff, 0xff, 0xff, 0xff, 0xff, 0xff };
    UInt8 body[16];
    bzero(body, sizeof(body));
    *(UInt16 *)(body + 0)  = 4;            /* action: REMOVE */
    *(UInt16 *)(body + 2)  = 0x019C;       /* TLV_TYPE_KEY_PARAM_V2 */
    *(UInt16 *)(body + 4)  = 10;           /* KEY_PARAMS_FIXED_LEN */
    memcpy(body + 6, group ? kBcast : gWpa.ap, 6);
    body[12] = (UInt8)(group ? (keyIdx & 0x0f) : 0);
    body[13] = 2;                          /* KEY_TYPE_ID_AES */
    *(UInt16 *)(body + 14) =
        (UInt16)(WPA_KEYINFO_MCAST | WPA_KEYINFO_UNICAST);

    MwCmdReply resp;
    UInt16 size = 0, result = 0;
    if (!hwSendCommand(HOSTCMD_KEY_MATERIAL, 1, 16, body, 1000,
                       resp, &size, &result)) {
        MWLOG("wpa: KEY_MATERIAL REMOVE %s idx=%u: no response",
              group ? "group" : "pairwise", (unsigned)(group ? keyIdx : 0));
        return false;
    }
    MWLOG("wpa: KEY_MATERIAL REMOVE %s idx=%u result=0x%04x",
          group ? "group" : "pairwise", (unsigned)(group ? keyIdx : 0), result);
    return result == 0;
}

/*
 * Drop the previous network's keys before a new association (after the deauth),
 * including when switching to an open network where no new keys will replace
 * them. The pair (mac, idx) matches the install path: pairwise at BSSID/0,
 * group at broadcast/gtkIdx (msg3 key_info bits 4..5).
 */
bool
Marvell8897::mwWpaClearKeys()
{
    if (!gWpa.installed)
        return true;
    const bool ptk = hwRemoveKey(false, 0);
    bool gtk = true;
    if (gWpa.enterprise) {
        for (UInt8 i = 0; i < 4; ++i)
            if (gWpa.gtkSlots & (1u << i)) gtk = hwRemoveKey(true, i) && gtk;
        gWpa.gtkSlots = 0;
    } else if (gWpa.gtkValid)
        gtk = hwRemoveKey(true, gWpa.gtkIdx);
    gWpa.installed = false;
    gWpa.gtkValid = false;
    mwWpaSetPort(false);
    fSoftc.swKeyRemove++;
    mwTrace((ptk && gtk) ? "keyremove ok" : "keyremove FAIL");
    return ptk && gtk;
}

/*
 * Drop every piece of local key state without talking to the chip.
 *
 * Used when the firmware reports the link is already gone (EVENT_LINK_LOST /
 * DEAUTHENTICATED / DISASSOCIATED): the AP has forgotten the association, so a
 * KEY_MATERIAL REMOVE would only queue a command behind a dead link, and the
 * next join re-derives the PMK/PTK anyway.
 */
void
Marvell8897::mwWpaForget()
{
    gWpa.enterprise = false;
    gWpa.gtkSlots = 0;
    gWpa.installed  = false;
    gWpa.gtkValid   = false;
    gWpa.enabled    = false;
    gWpa.prepared   = false;
    gWpa.haveAnonce = false;
    gWpa.msg1Count  = 0;
    gWpa.msg3Count  = 0;
    gWpa.rsnLen     = 0;
}

void
Marvell8897::mwWpaSetPort(bool up)
{
    struct ieee80211com *ic = &fSoftc.ic;
    if (ic->ic_bss == NULL)
        return;
    ic->ic_bss->ni_port_valid = up ? 1 : 0;
    ic->ic_bss->ni_rsncipher = gWpa.enterprise ? IEEE80211_CIPHER_CCMP : IEEE80211_CIPHER_USEGROUP;
    MWLOG("wpa: local port %s", up ? "OPEN (keys installed)" : "closed");
    /* Upstream itlwm posts this once the RSN handshake has completed
     * (AirportSTAIOCTL.cpp:294-298); airportd waits for it before the link is
     * considered usable. */
    if (up && gWpa.enterprise) {
        ic->ic_bss->ni_rsn_supp_state = RNSA_SUPP_PTKDONE;
        ic->ic_bss->ni_flags |= IEEE80211_NODE_TXRXPROT;
        ic->ic_bss->ni_assoc_fail = 0;
    }
    if (up) itlwm_post_rsn_done();
}

/*
 * RSN state for ioreg.
 *
 * The unified log loses whole boots on this machine, which left every WPA
 * experiment guessing whether msg1 even arrived. These counters answer that
 * from user space: msg1 == 0 means the AP never started a handshake for us
 * (a stale STA entry on its side looks exactly like that), msg3 == 0 with
 * msg1 > 0 means our msg2 went out but the AP rejected it, and installed == 0
 * with msg3 > 0 means the key never reached the firmware.
 */
void
Marvell8897::mwWpaPublishStatus()
{
    if (fSoftc.dev == NULL)
        return;
    fSoftc.dev->setProperty("mw8897.wpa.enabled",
                            (unsigned long long)(gWpa.enabled ? 1 : 0), 32);
    fSoftc.dev->setProperty("mw8897.wpa.installed",
                            (unsigned long long)(gWpa.installed ? 1 : 0), 32);
    fSoftc.dev->setProperty("mw8897.wpa.msg1",
                            (unsigned long long)gWpa.msg1Count, 32);
    fSoftc.dev->setProperty("mw8897.wpa.msg3",
                            (unsigned long long)gWpa.msg3Count, 32);
    fSoftc.dev->setProperty("mw8897.wpa.keyptk",
                            (unsigned long long)gWpa.keyResultPtk, 32);
    fSoftc.dev->setProperty("mw8897.wpa.keygtk",
                            (unsigned long long)gWpa.keyResultGtk, 32);
    fSoftc.dev->setProperty("mw8897.wpa.rsnlen",
                            (unsigned long long)gWpa.rsnLen, 32);
    /* 1 = PSK file, 2 = mw8897.wpa_psk boot-arg, 3 = the system key (password
     * typed in System Settings / Keychain). 0 = no key was needed or found. */
    fSoftc.dev->setProperty("mw8897.wpa.src",
                            (unsigned long long)gWpa.keySrc, 32);
    fSoftc.dev->setProperty("mw8897.wpa.eapol",
                            (unsigned long long)gWpa.eapolSeen, 32);
    fSoftc.dev->setProperty("mw8897.wpa.eapol.fromap",
                            (unsigned long long)gWpa.eapolFromAp, 32);
    fSoftc.dev->setProperty("mw8897.wpa.lastki",
                            (unsigned long long)gWpa.lastKi, 32);
    fSoftc.dev->setProperty("mw8897.wpa.msg2ok",
                            (unsigned long long)gWpa.msg2Ok, 32);
    fSoftc.dev->setProperty("mw8897.wpa.msg2fail",
                            (unsigned long long)gWpa.msg2Fail, 32);
    /* GTK rekeys answered (and installed) since boot, and how many of those did
     * not make it. A rising pair with a flat successful count is "the AP rekeys
     * and we cannot follow", which is exactly broadcast traffic dying. */
    fSoftc.dev->setProperty("mw8897.wpa.grouprekey",
                            (unsigned long long)gWpa.groupReKeys, 32);
    fSoftc.dev->setProperty("mw8897.wpa.grouprekeyfail",
                            (unsigned long long)gWpa.groupReKeyFail, 32);
    fSoftc.dev->setProperty("mw8897.wpa.enterprise", (UInt32)gWpa.enterprise, 32);
    fSoftc.dev->setProperty("mw8897.wpa.retireCount", fSoftc.retireCount, 32);
    fSoftc.dev->setProperty("mw8897.wpa.retireErrors", fSoftc.retireErrors, 32);
    fSoftc.dev->setProperty("mw8897.wpa.eapPhase", (UInt32)gEnt.phase(), 32);
    fSoftc.dev->setProperty("mw8897.wpa.eapQueued", fSoftc.eapQueued, 32);
    fSoftc.dev->setProperty("mw8897.wpa.eapCancelled", fSoftc.eapCancelled, 32);
    fSoftc.dev->setProperty("mw8897.wpa.eapTimeouts", fSoftc.eapTimeouts, 32);
    fSoftc.dev->setProperty("mw8897.wpa.eapLastTimeout", fSoftc.eapLastTimeout, 32);
    fSoftc.dev->setProperty("mw8897.wpa.eapRx", gEnt.received, 32);
    fSoftc.dev->setProperty("mw8897.wpa.eapTx", gEnt.sent, 32);
    fSoftc.dev->setProperty("mw8897.wpa.eapM4", gEnt.m4, 32);
    fSoftc.dev->setProperty("mw8897.wpa.eapErrors", gEnt.errors, 32);
    fSoftc.dev->setProperty("mw8897.rx.rd",
                            (unsigned long long)fSoftc.rxRd, 32);
    fSoftc.dev->setProperty("mw8897.rx.frames",
                            (unsigned long long)fSoftc.rxFrames, 32);
    /* RX Block Ack reorder counters (mwRxReorInsert/Service). in = frames
     * buffered, fwd = delivered from the tables, drop = old/duplicate/overlap,
     * ooo = arrived out of order, flush = timeout flushes. */
    fSoftc.dev->setProperty("mw8897.rxreor.in",
                            (unsigned long long)fSoftc.rxReorIn, 32);
    fSoftc.dev->setProperty("mw8897.rxreor.fwd",
                            (unsigned long long)fSoftc.rxReorFwd, 32);
    fSoftc.dev->setProperty("mw8897.rxreor.drop",
                            (unsigned long long)fSoftc.rxReorDrop, 32);
    fSoftc.dev->setProperty("mw8897.rxreor.ooo",
                            (unsigned long long)fSoftc.rxReorOoo, 32);
    fSoftc.dev->setProperty("mw8897.rxreor.flush",
                            (unsigned long long)fSoftc.rxReorFlush, 32);
    fSoftc.dev->setProperty("mw8897.hb",
                            (unsigned long long)(++fSoftc.statusSeq), 32);
    fSoftc.dev->setProperty("mw8897.rx.wr",
                            (unsigned long long)fSoftc.rxWr, 32);
    fSoftc.dev->setProperty("mw8897.cmd.inflight",
                            (unsigned long long)fSoftc.cmdInFlight, 32);
    fSoftc.dev->setProperty("mw8897.scan.count",
                            (unsigned long long)fSoftc.scanCount, 32);
    /* Duration of the last sweep and how many BSSes it returned. With the
     * upstream 40/110 ms dwell the duration should sit near 2.4 s instead of
     * the 7.6 s the old 120/300 defaults cost. */
    fSoftc.dev->setProperty("mw8897.scan.ms",
                            (unsigned long long)fSoftc.scanLastMs, 32);
    fSoftc.dev->setProperty("mw8897.scan.aps",
                            (unsigned long long)fSoftc.scanAps, 32);
    /* ic_tree size right after the last sweep. If this drops to 1 while
     * scan.aps stays at 5, something is freeing net80211's nodes - which is
     * what "only the connected AP is listed" looks like from ioreg. */
    fSoftc.dev->setProperty("mw8897.scan.nodes",
                            (unsigned long long)fSoftc.scanNodes, 32);
    fSoftc.dev->setProperty("mw8897.scan.keep",
                            (unsigned long long)(fSoftc.scanKeepLink ? 1 : 0), 32);
    /* Scans served for net80211's background-scan request, i.e. for the Wi-Fi
     * menu. Zero here means the menu's list is still only as fresh as the last
     * boot scan or join. */
    fSoftc.dev->setProperty("mw8897.scan.bg",
                            (unsigned long long)fSoftc.bgScans, 32);
    /*
     * Requests seen vs requests served, plus the two net80211 fields that make
     * ieee80211_begin_cache_bgscan() refuse to set IEEE80211_F_BGSCAN at all
     * (it requires ic_state == S_RUN and ic_mgt_timer == 0, ieee80211.c:136).
     * With the Wi-Fi GUI open, scan.bgreq staying 0 means the request never
     * reached the HAL; scan.bgreq rising with scan.bg stuck means the sweep
     * could not be started.
     */
    fSoftc.dev->setProperty("mw8897.scan.bgreq",
                            (unsigned long long)fSoftc.bgReqs, 32);
    /* Sweeps the driver started on its own clock to keep the menu's list fresh,
     * because airportd asks for FAST scans and answers those from the cache. */
    fSoftc.dev->setProperty("mw8897.scan.auto",
                            (unsigned long long)fSoftc.autoScans, 32);
    /* Connected 0x0107 sweeps (refresh while associated, 2026-12-17). */
    fSoftc.dev->setProperty("mw8897.scan.ext",
                            (unsigned long long)fSoftc.extScans, 32);
    fSoftc.dev->setProperty("mw8897.scan.extfail",
                            (unsigned long long)fSoftc.extScanFails, 32);
    fSoftc.dev->setProperty("mw8897.scan.extchunks",
                            (unsigned long long)fSoftc.extScanChunks, 32);
    fSoftc.dev->setProperty("mw8897.scan.ui",
                            (unsigned long long)fSoftc.uiScan.current(), 32);
    fSoftc.dev->setProperty("mw8897.scan.uiCached", fSoftc.uiScan.cached, 32);
    fSoftc.dev->setProperty("mw8897.scan.uiDone", fSoftc.uiScan.completed, 32);
    fSoftc.dev->setProperty("mw8897.scan.uiCancelled", fSoftc.uiScan.cancelled, 32);
    fSoftc.dev->setProperty("mw8897.ic.mgttimer",
                            (unsigned long long)fSoftc.ic.ic_mgt_timer, 32);
    fSoftc.dev->setProperty("mw8897.ic.flags",
                            (unsigned long long)fSoftc.ic.ic_flags, 32);
    fSoftc.dev->setProperty("mw8897.scan.seen",
                            (unsigned long long)fSoftc.scanSeenCount, 32);
    fSoftc.dev->setProperty("mw8897.dma.mapped",
                            (unsigned long long)fSoftc.dmaMapped, 32);
    fSoftc.dev->setProperty("mw8897.dma.fallback",
                            (unsigned long long)fSoftc.dmaFallback, 32);
    fSoftc.dev->setProperty("mw8897.rx.ticks",
                            (unsigned long long)fSoftc.rxTicks, 32);
    fSoftc.dev->setProperty("mw8897.reset.cpufails",
                            (unsigned long long)fSoftc.cpuResetFails, 32);
    fSoftc.dev->setProperty("mw8897.reset.fails",
                            (unsigned long long)fSoftc.resetFails, 32);
    /* Which reset the recovery path performs, and how many PMCSR power cycles
     * it attempted: resetmode=2 (bridge only) must be visible here or the probe
     * cannot be told apart from a build that ignored the tune key. */
    fSoftc.dev->setProperty("mw8897.reset.mode",
                            (unsigned long long)fSoftc.resetMode, 32);
    fSoftc.dev->setProperty("mw8897.reset.pmcycles",
                            (unsigned long long)fSoftc.pmCycles, 32);
    /* Orderly firmware stop before that reset (HostCmd 0x00AA): whether it is
     * enabled for this boot, and whether the firmware acknowledged it. A wedged
     * chip that still answers 0x00AA but not the RX ring is exactly the
     * "command CPU alive, data engine dead" split the probe is measuring. */
    fSoftc.dev->setProperty("mw8897.fwshutdown",
                            (unsigned long long)fSoftc.fwShutdownOn, 32);
    /*
     * Whether the 30 s RX watchdog is allowed to run the recovery ladder. It
     * has its own property because `restart` in the tune file was silently
     * ignored until 2026-11-11: the log said "radio restart disabled" while
     * restart=1 sat in the file, and nothing but ioreg could show the mix-up.
     */
    fSoftc.dev->setProperty("mw8897.restart.enabled",
                            (unsigned long long)(fSoftc.restartEnabled ? 1 : 0), 32);
    fSoftc.dev->setProperty("mw8897.shutdown.ok",
                            (unsigned long long)fSoftc.fwShutdowns, 32);
    fSoftc.dev->setProperty("mw8897.shutdown.fail",
                            (unsigned long long)fSoftc.fwShutdownFails, 32);
    fSoftc.dev->setProperty("mw8897.gate.force",
                            (unsigned long long)fSoftc.gateForceReleases, 32);
    fSoftc.dev->setProperty("mw8897.gate.held",
                            (unsigned long long)fSoftc.chipBusy, 32);
    fSoftc.dev->setProperty("mw8897.gate.owner",
                            (unsigned long long)fSoftc.gateOwner, 32);
    fSoftc.dev->setProperty("mw8897.gate.waits",
                            (unsigned long long)fSoftc.gateWaits, 32);
    fSoftc.dev->setProperty("mw8897.gate.timeouts",
                            (unsigned long long)fSoftc.gateTimeouts, 32);
    fSoftc.dev->setProperty("mw8897.restarts",
                            (unsigned long long)fSoftc.restarts, 32);
    /* Data-path losses escalated to a firmware restart because the previous
     * rebuild left rxWr unchanged (2026-11-11). If this moves and `restarts`
     * does not, the restart itself failed - see mw8897.reset.fails. */
    fSoftc.dev->setProperty("mw8897.datalost.escalations",
                            (unsigned long long)fSoftc.dataLostEscalations, 32);
    fSoftc.dev->setProperty("mw8897.rx.nudges",
                            (unsigned long long)fSoftc.rxNudges, 32);
    fSoftc.dev->setProperty("mw8897.rx.escalations",
                            (unsigned long long)fSoftc.rxEscalations, 32);
    fSoftc.dev->setProperty("mw8897.rx.resyncs",
                            (unsigned long long)fSoftc.rxResyncs, 32);
    fSoftc.dev->setProperty("mw8897.radio.degraded",
                            (unsigned long long)(fSoftc.radioDegraded ? 1 : 0), 32);
    fSoftc.dev->setProperty("mw8897.cmd.timeouts",
                            (unsigned long long)fSoftc.cmdTimeouts, 32);
    fSoftc.dev->setProperty("mw8897.if.enables",
                            (unsigned long long)fSoftc.ifEnables, 32);
    fSoftc.dev->setProperty("mw8897.if.disables",
                            (unsigned long long)fSoftc.ifDisables, 32);
    fSoftc.dev->setProperty("mw8897.if.up",
                            (unsigned long long)((fSoftc.ic.ic_ac.ac_if.if_flags & 0x1) ? 1 : 0), 32);
    fSoftc.dev->setProperty("mw8897.link.lost",
                            (unsigned long long)fSoftc.swLinkLost, 32);
    /*
     * Data-path loss watchdog (2026-11-07): how many times the RX ring was
     * declared gone and the link rebuilt, and how much of the per-association
     * MAC_CONTROL budget the RX watchdog has spent. Both together answer "did
     * the link freeze and did the recovery fire" from one ioreg dump.
     */
    fSoftc.dev->setProperty("mw8897.link.datalost",
                            (unsigned long long)fSoftc.dataLostCount, 32);
    fSoftc.dev->setProperty("mw8897.esc.assoc",
                            (unsigned long long)fSoftc.escThisAssoc, 32);
    fSoftc.dev->setProperty("mw8897.ps.spurious",
                            (unsigned long long)fSoftc.psSpurious, 32);
    fSoftc.dev->setProperty("mw8897.ps.lastcmd",
                            (unsigned long long)fSoftc.psLastCmd, 32);
    fSoftc.dev->setProperty("mw8897.ps.sleepcfm",
                            (unsigned long long)fSoftc.psSleepCfm, 32);
    fSoftc.dev->setProperty("mw8897.ps.cookie",
                            (unsigned long long)fSoftc.psLastCookie, 32);
    fSoftc.dev->setProperty("mw8897.assoc.aid",
                            (unsigned long long)fSoftc.assocAid, 32);
    fSoftc.dev->setProperty("mw8897.assoc.status",
                            (unsigned long long)fSoftc.assocStatus, 32);
    /* Power-path evidence: how often the interface was re-enabled, whether that
     * had to restart the radio, and how often SCRATCH_3 stopped reading READY. */
    fSoftc.dev->setProperty("mw8897.if.enables",
                            (unsigned long long)fSoftc.ifEnables, 32);
    fSoftc.dev->setProperty("mw8897.if.disables",
                            (unsigned long long)fSoftc.ifDisables, 32);
    fSoftc.dev->setProperty("mw8897.if.radiostarts",
                            (unsigned long long)fSoftc.ifRadioRestarts, 32);
    fSoftc.dev->setProperty("mw8897.fw.dead",
                            (unsigned long long)fSoftc.fwDeadCount, 32);
    struct ieee80211com *ic = &fSoftc.ic;
    const unsigned long long port =
        (ic->ic_bss != NULL) ? (unsigned long long)(ic->ic_bss->ni_port_valid ? 1 : 0) : 0;
    fSoftc.dev->setProperty("mw8897.port.open", port, 32);
    fSoftc.dev->setProperty("mw8897.rx.fed",
                            (unsigned long long)fSoftc.rxFed, 32);
    fSoftc.dev->setProperty("mw8897.rx.drop",
                            (unsigned long long)fSoftc.rxDrop.total, 32);
    static const char *const dropNames[] = {
        "mw8897.rx.drop.aggregate",
        "mw8897.rx.drop.dma",
        "mw8897.rx.drop.descriptor",
        "mw8897.rx.drop.payload",
        "mw8897.rx.drop.ethernet",
        "mw8897.rx.drop.interface",
        "mw8897.rx.drop.snap",
        "mw8897.rx.drop.eapol",
        "mw8897.rx.drop.port",
        "mw8897.rx.drop.memory",
        "mw8897.rx.drop.stale",
    };
    static_assert(sizeof(dropNames)/sizeof(*dropNames) == MwRxDrops::reasons, "RX counters");
    for (unsigned i = 0; i < MwRxDrops::reasons; ++i)
        fSoftc.dev->setProperty(dropNames[i], fSoftc.rxDrop.byReason[i], 32);
    /* Frames lost because no packet buffer could be had without blocking.
     * Climbing here under memory pressure is expected and healthy: the
     * alternative was parking the RX thread forever. */
    fSoftc.dev->setProperty("mw8897.rx.nobuf",
                            (unsigned long long)fSoftc.rxNoBuf, 32);
    fSoftc.dev->setProperty("mw8897.tx.sent",
                            (unsigned long long)fSoftc.txSent, 32);
    fSoftc.dev->setProperty("mw8897.tx.fail",
                            (unsigned long long)fSoftc.txFail, 32);
    fSoftc.dev->setProperty("mw8897.tx.dropped",
                            (unsigned long long)fSoftc.txDropped, 32);
    /* ieee80211_encap() refusals: the TX-side memory-pressure signal. */
    fSoftc.dev->setProperty("mw8897.tx.encapfail",
                            (unsigned long long)fSoftc.txEncapFail, 32);
    fSoftc.dev->setProperty("mw8897.tx.outcalls",
                            (unsigned long long)fSoftc.txOutCalls, 32);
    fSoftc.dev->setProperty("mw8897.tx.stalled",
                            (unsigned long long)(fSoftc.txStalled ? 1 : 0), 32);
    fSoftc.dev->setProperty("mw8897.tx.budget",
                            (unsigned long long)fSoftc.txBudget, 32);
    fSoftc.dev->setProperty("mw8897.ic.state",
                            (unsigned long long)fSoftc.ic.ic_state, 32);
}

bool
Marvell8897::mwWpaHandleEapol(const UInt8 *eth, UInt32 len)
{
    if (!gWpa.enabled || gWpa.enterprise || eth == NULL)
        return false;
    if (len < 14)
        return false;
    /*
     * Count every 802.1X frame before any filter. The msg1/msg3 counters only
     * move when a frame passes every check, so a missing msg3 could mean "the
     * AP never sent it" or "it arrived and we dropped it" - this counter tells
     * them apart, together with the key-info of the last frame seen.
     */
    if (eth[12] == 0x88 && eth[13] == 0x8e) {
        gWpa.eapolSeen++;
        if (IEEE80211_ADDR_EQ(eth + 6, gWpa.ap))
            gWpa.eapolFromAp++;
        if (len >= 14 + 7)
            gWpa.lastKi = (UInt32)((eth[14 + 5] << 8) | eth[14 + 6]);
    }
    if (len < 14 + 99 || eth[12] != 0x88 || eth[13] != 0x8e)
        return false;
    /* Only the AP's frames are ours. */
    if (!IEEE80211_ADDR_EQ(eth + 6, gWpa.ap))
        return false;

    const UInt8 *e = eth + 14;
    const UInt32 elen = len - 14;
    if (e[1] != 3 || e[4] != 2)               /* EAPOL-Key / RSN descriptor */
        return false;

    /* EAPOL-Key fields are big-endian (IEEE 802.11i / 802.1X). */
    wpaSetEapolEndian(1, 1);
    const UInt16 ki = (UInt16)((e[5] << 8) | e[6]);

    const UInt32 session = fSoftc.sta.session();
    auto sendEapol = [this, session](const UInt8 *payload, UInt32 n) -> bool {
        if (payload == NULL || n == 0 || n > 512)
            return false;
        UInt8 frame[14 + 512];
        IEEE80211_ADDR_COPY(frame + 0, gWpa.ap);
        IEEE80211_ADDR_COPY(frame + 6, gWpa.sta);
        frame[12] = 0x88;
        frame[13] = 0x8e;
        memcpy(frame + 14, payload, n);
        const bool ok = hwTxSend(frame, 14 + n, 0, 1, session, 0);
        /*
         * The handshake runs on the RX service thread, not inside mwStartTask's
         * submission burst, so nobody else is going to ring the doorbell: kick
         * it here or msg2/msg4 sits in the ring until the next data burst.
         */
        mwTxKick();
        return ok;
    };

    /* ---- group key handshake: ACK set, MIC clear, Key Type = 0 ---------- */
    /*
     * A GTK rekey has the same ACK/no-MIC shape as a pairwise msg1, so it used
     * to be answered as one: bogus ANonce (the nonce offet of a group frame is
     * key data), a PTK derived from it, and a msg2 the AP could not accept.
     * The AP retried, gave up, and we kept the old GTK while it used the new
     * one - after which every broadcast/multicast frame (ARP, DHCP, mDNS) was
     * dropped by the firmware while unicast still worked. That is
     * "connected, gateway ping OK, DHCP never answers".
     *
     * Tested BEFORE the pairwise branch for that reason, and it falls through
     * deliberately: if the frame does not decrypt into a GTK KDE (an AP that
     * leaves Key Type = 0 on a pairwise msg1), the old path still gets its
     * chance instead of the handshake breaking.
     */
    if ((ki & KEYINFO_ACK) && !(ki & KEYINFO_MIC) &&
        !(ki & KEYINFO_PAIRWISE) && gWpa.keysThisAssoc &&
        gWpa.keyResultPtk == 0) {
        UInt8 gtk[32];
        UInt32 gl = 0;
        UInt8 gidx = 0;
        if (wpaParseGroupMsg1(e, elen, gWpa.ptk, gtk, &gl, &gidx) == 0 && gl > 0) {
            UInt8 gout[160];
            const int n2 = wpaBuildGroupMsg2(e, elen, gWpa.ptk, gout,
                                             sizeof(gout));
            const bool sent = (n2 > 0) && sendEapol(gout, (UInt32)n2);
            const bool inst = hwInstallKey((UInt16)(WPA_KEYINFO_ENABLED |
                                                    WPA_KEYINFO_MCAST),
                                           (UInt16)gl, gtk, gidx);
            gWpa.groupReKeys++;
            if (!sent || !inst)
                gWpa.groupReKeyFail++;
            gWpa.gtkIdx = gidx;
            gWpa.gtkValid = inst;
            mwTrace("group rekey");
            MWLOG("wpa: group rekey #%u idx=%u len=%u msg2=%s install=%s",
                  (unsigned)gWpa.groupReKeys, (unsigned)gidx, (unsigned)gl,
                  sent ? "OK" : "FAILED", inst ? "ok" : "fail");
            mwPublishStatus();
            return true;
        }
    }

    /* ---- msg1: ACK set, MIC clear -------------------------------------- */
    if ((ki & KEYINFO_ACK) && !(ki & KEYINFO_MIC)) {
        gWpa.msg1Count++;
        if (gWpa.msg1Count > 8) {
            if (gWpa.msg1Count == 9)
                MWLOG("wpa: 8 msg1 retransmissions unanswered, stop answering");
            return true;
        }
        const UInt8 *anonce = e + 17;
        const bool same = gWpa.haveAnonce &&
                          memcmp(anonce, gWpa.anonce, 32) == 0;
        if (!same) {
            memcpy(gWpa.anonce, anonce, 32);
            /*
             * Salt with assocSeq, not msg1Count: see the field comment. This
             * keeps "same ANonce => same SNonce" within a handshake (a
             * retransmitted msg1 must be answered identically) while making
             * the next association's msg2 different from the last one.
             */
            mwWpaSnonce(gWpa.snonce, gWpa.pmk, gWpa.anonce,
                        gWpa.assocSeq, hwRead(MW8897_SCRATCH_15));
            gWpa.haveAnonce = true;
        }
        memcpy(gWpa.replay, e + 9, 8);

        UInt8 out[512];
        int n = wpaBuildMsg2(e, elen, gWpa.rsn, gWpa.rsnLen, gWpa.pmk,
                             gWpa.sta, gWpa.ap, gWpa.snonce, gWpa.ptk,
                             out, sizeof(out));
        MWLOG("wpa: msg1 #%u anonce=%s -> msg2=%d",
              (unsigned)gWpa.msg1Count, same ? "same" : "new", n);
        if (n > 0) {
            const bool txok = sendEapol(out, (UInt32)n);
            if (txok)
                gWpa.msg2Ok++;
            else
                gWpa.msg2Fail++;
            MWLOG("wpa: msg2 send=%s", txok ? "OK" : "FAILED");
        }
        mwPublishStatus();
        return true;
    }

    /* ---- msg3: MIC + SECURE -------------------------------------------- */
    if ((ki & 0x0100) && (ki & 0x0200)) {
        gWpa.msg3Count++;
        UInt8 gtk[32];
        UInt32 gtkLen = 0;
        const int r = wpaVerifyMsg3(e, elen, gWpa.ptk, gtk, &gtkLen);
        MWLOG("wpa: msg3 #%u verify=%d gtkLen=%u",
              (unsigned)gWpa.msg3Count, r, (unsigned)gtkLen);
        if (r != 0)
            return true;

        memcpy(gWpa.lastMsg3Replay, e + 9, 8);
        UInt8 out[300];
        const int n4 = wpaBuildMsg4(e, elen, gWpa.ptk, gWpa.snonce,
                                    out, sizeof(out));
        /*
         * 802.11i ordering: msg4 must leave in the clear, before the PTK is
         * armed. If the firmware has the TK first it encrypts msg4 with it,
         * the AP cannot decrypt it and never opens its controlled port.
         */
        if (n4 > 0)
            MWLOG("wpa: msg4 (clear) send=%s",
                  sendEapol(out, (UInt32)n4) ? "OK" : "FAILED");
        IOSleep(20);

        const bool ptkOk = hwInstallKey((UInt16)(WPA_KEYINFO_ENABLED |
                                                 WPA_KEYINFO_UNICAST),
                                        16, gWpa.ptk + 32, 0);
        gWpa.keyResultPtk = ptkOk ? 0 : 0xFFFF;
        IOSleep(10);
        bool gtkOk = true;
        const UInt8 gtkIdx = (UInt8)((ki >> 4) & 0x3);
        if (gtkLen > 0)
            gtkOk = hwInstallKey((UInt16)(WPA_KEYINFO_ENABLED |
                                          WPA_KEYINFO_MCAST),
                                 (UInt16)(gtkLen > 32 ? 32 : gtkLen), gtk,
                                 gtkIdx);
        gWpa.keyResultGtk = gtkOk ? 0 : 0xFFFF;
        gWpa.gtkValid = (gtkLen > 0 && gtkOk);
        gWpa.gtkIdx = gtkIdx;

        if (ptkOk)
            mwWpaSetPort(true);
        MWLOG("wpa: handshake %s (ptk=%s gtk=%s)",
              (ptkOk && gtkOk) ? "complete" : "incomplete",
              ptkOk ? "ok" : "fail", gtkLen ? (gtkOk ? "ok" : "fail") : "none");
        mwPublishStatus();
        return true;
    }

    /* Anything else is consumed - e.g. a group msg1 that did not decrypt into
     * a GTK KDE. The firmware owns data-plane encryption, and a frame we cannot
     * parse is better dropped than answered with a MIC the AP will reject. */
    mwPublishStatus();
    return true;
}
