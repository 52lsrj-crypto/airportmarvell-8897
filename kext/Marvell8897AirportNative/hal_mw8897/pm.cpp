// SPDX-License-Identifier: GPL-2.0-only
// Linux mwifiex (pcie.c, cmdevt.c): Copyright 2011-2020 NXP
// macOS port and integration copyright (c) 2026 Xiufeng-dev

#include "Internal.hpp"

/*
 * Sleep-cookie probe and wake, ported from mwifiex pcie.c:
 *   - pcie.c:268-292  mwifiex_pcie_ok_to_access_hw(): chip usable only when the
 *     cookie still reads FW_AWAKE_COOKIE;
 *   - pcie.c:650-692  mwifiex_pm_wakeup_card(): write FIRMWARE_READY_PCIE to
 *     fw_status (SCRATCH_3) and poll the host interrupt, 15 tries at 500 us and
 *     then 35 tries at 10 ms. That second, slower phase is the 88W8897 fix
 *     (upstream commit series "Work around firmware bugs on 88W8897 chip"):
 *     this firmware sometimes ignores a wakeup entirely, and the short loop
 *     alone gives up while the card is still waking.
 *
 * Called only when the cookie says the card is asleep. The earlier PROBE C
 * wrote fw_status unconditionally after a timeout and made things worse; the
 * missing precondition was exactly this check.
 */
bool
Marvell8897::mwFwAsleep()
{
    if (fSoftc.sleepCookie == NULL)
        return false;
    const UInt32 cookie =
        *(volatile UInt32 *)fSoftc.sleepCookie->getBytesNoCopy();
    return cookie != MW8897_FW_AWAKE_COOKIE;
}

bool
Marvell8897::mwWakeCard()
{
    if (!fSoftc.hwEnabled || fSoftc.radioDegraded)
        return false;

    for (int i = 0; i < 15; i++) {
        hwWrite(MW8897_SCRATCH_3, MW8897_FW_READY);
        if (hwRead(MW8897_HOST_INT_STATUS) != 0)
            return true;
        IODelay(500);
    }
    for (int i = 0; i < 35; i++) {
        hwWrite(MW8897_SCRATCH_3, MW8897_FW_READY);
        if (hwRead(MW8897_HOST_INT_STATUS) != 0)
            return true;
        IOSleep(10);
    }
    return false;
}

/*
 * DIS_AUTO_PS, twice: BITMAP_STA_PS (0x10) then BITMAP_AUTO_DS (0x01).
 * mwifiex sends them as two commands (sta_ioctl.c:824-828) and the firmware
 * expects one bitmap per request, so this mirrors that instead of OR-ing them.
 * A failure stops the second command and is not fatal: the radio must still
 * come up when only the power hint is unsupported.
 */
bool
Marvell8897::mwReDisablePs()
{    static const UInt16 bitmaps[2] = { 0x0010, 0x0001 };

    for (UInt32 i = 0; i < 2; i++) {
        MwPsModeCmd ps;
        ps.action    = 0x00FE;          /* DIS_AUTO_PS (fw.h:436) */
        ps.ps_bitmap = bitmaps[i];
        MwCmdReply resp;
        UInt16 size = 0, result = 0;
        if (!hwSendCommand(HOSTCMD_PS_MODE_ENH, 1, sizeof(ps), &ps, 300,
                           resp, &size, &result)) {
            MWLOG("ps: DIS_AUTO_PS bitmap=0x%04x got no response", bitmaps[i]);
            return false;
        }
        MWLOG("ps: DIS_AUTO_PS bitmap=0x%04x result=0x%04x",
              bitmaps[i], result);
        if (result != 0)
            return false;
    }
    return true;
}

/*                                                                    */
/* A deliberately small port of mwifiex's firmware power state: the    */
/* host-side cookie/wake primitives already exist (mwWakeCard,         */
/* mwFwAsleep, mwCompleteSleepConfirm); this layer adds the state, the   */
/* Host Sleep commands, Auto Deep Sleep and 802.11 PS, all behind tune */
/* keys that default to 0. With every key at 0 mwPsTick/mwPsEvent are  */
/* no-ops and the only PS traffic remains mwReDisablePs().             */

static const char *
mwPsName(UInt32 state)
{
    switch (state) {
    case MW_PS_AWAKE:             return "awake";
    case MW_PS_SLEEP_PENDING:     return "sleep-pending";
    case MW_PS_SLEEP_CONFIRM:     return "sleep-confirm";
    case MW_PS_SLEEP:             return "sleep";
    case MW_PS_WAKE_PENDING:      return "wake-pending";
    case MW_PS_RECOVERY_REQUIRED: return "recovery";
    default:                      return "?";
    }
}

void
Marvell8897::mwPsSetState(UInt32 state, const char *why)
{
    bool changed = false;
    if (fSoftc.psLock != NULL)
        IOLockLock(fSoftc.psLock);
    if (fSoftc.psState != state) {
        fSoftc.psState = state;
        fSoftc.psStateMs = mwAbsMs();
        fSoftc.psTransitions++;
        changed = true;
    }
    if (fSoftc.psLock != NULL)
        IOLockUnlock(fSoftc.psLock);
    if (changed && (fSoftc.psTransitions <= 8 ||
                    (fSoftc.psTransitions & 0x3f) == 0))
        MWLOG("psm: state=%s (%s)", mwPsName(state), why ? why : "?");
}

void
Marvell8897::mwPsReset(const char *why)
{
    if (fSoftc.psLock != NULL)
        IOLockLock(fSoftc.psLock);
    fSoftc.psState = MW_PS_AWAKE;
    fSoftc.psStateMs = mwAbsMs();
    fSoftc.hsConfigured = 0;
    fSoftc.hsActivated = 0;
    fSoftc.hsActPending = 0;
    fSoftc.psModeApplied = 0;
    fSoftc.autoDsEnables = 0;
    fSoftc.autoDsFails = 0;
    if (fSoftc.psLock != NULL)
        IOLockUnlock(fSoftc.psLock);
    if (fSoftc.hsOn || fSoftc.autoDsOn || fSoftc.psModeOn)
        MWLOG("psm: reset to awake (%s) hs=%u auto_ds=%u ps_mode=%u",
              why ? why : "?", (unsigned)fSoftc.hsOn,
              (unsigned)fSoftc.autoDsOn, (unsigned)fSoftc.psModeOn);
}

/*
 * Event bookkeeping. Called from hwPollEventsOwned() with no command in flight;
 * the actual command work (HS activate) is queued for mwPsTick() because the
 * event drain also runs inside hwSendCommand()'s wait loop.
 */
void
Marvell8897::mwPsEvent(UInt32 eid)
{
    switch (eid) {
    case 0x00a:                     /* EVENT_PS_AWAKE */
        fSoftc.psAwakeEvents++;
        if (!fSoftc.psModeOn && !fSoftc.autoDsOn)
            break;
        mwPsSetState(MW_PS_AWAKE, "PS_AWAKE");
        break;
    case 0x00b:                     /* EVENT_PS_SLEEP */
        fSoftc.psSleepEvents++;
        if (!fSoftc.psModeOn && !fSoftc.autoDsOn)
            break;
        if (fSoftc.psState == MW_PS_AWAKE)
            mwPsSetState(MW_PS_SLEEP_PENDING, "PS_SLEEP");
        break;
    case 0x010:                     /* EVENT_DEEP_SLEEP_AWAKE */
        fSoftc.psDeepAwake++;
        fSoftc.autoDsAwakes++;
        if (fSoftc.autoDsOn)
            mwPsSetState(MW_PS_AWAKE, "DEEP_SLEEP_AWAKE");
        break;
    case 0x047:                     /* EVENT_HS_ACT_REQ */
        fSoftc.hsActReqs++;
        if (fSoftc.hsOn && !fSoftc.hsActivated)
            fSoftc.hsActPending = 1;
        break;
    default:
        break;
    }
}

/*
 * Service-thread work. Runs with no HostCmd in flight (the caller checks),
 * so it is the only place that may turn a queued event into a command.
 */
void
Marvell8897::mwPsTick()
{
    if (!fSoftc.hsOn && !fSoftc.autoDsOn && !fSoftc.psModeOn)
        return;
    if (fSoftc.resumeReinit || fSoftc.cmdInFlight || fSoftc.radioDegraded)
        return;

    if (fSoftc.sta.scan || fSoftc.refreshPending || fSoftc.chipGate || mwCommandBusy()) return;
    if (fSoftc.hsActPending) {
        fSoftc.hsActPending = 0;
        (void)mwHsActivate();
    }

    /*
     * Auto Deep Sleep is enabled once per association, after the firmware link
     * exists. A failure is not retried every tick: one attempt, then the flag
     * stays cold until the next association resets it.
     */
    if (fSoftc.autoDsOn && fSoftc.assocAid != 0 &&
        fSoftc.autoDsEnables == 0 && fSoftc.autoDsFails == 0)
        (void)mwAutoDsSet(true);

    /*
     * 802.11 PS follows net80211's F_PMGTON. The HAL only translates the flag;
     * it never decides on its own when to sleep (design §5.2).
     */
    if (fSoftc.psModeOn && fSoftc.assocAid != 0) {
        const UInt32 want =
            (fSoftc.ic.ic_flags & IEEE80211_F_PMGTON) ? 1u : 0u;
        if (want != fSoftc.psModeApplied)
            (void)mwPsModeSet(want != 0);
    }

    // init.c:283-290 and cmdevt.c:298-362: submit a real SLEEP_CONFIRM.
    // Use the same wire owner as normal commands, including sequence checks.
    if (fSoftc.psState == MW_PS_SLEEP_PENDING && mwSleepAllowed()) {
        const UInt16 body[] = { MwSleepConfirm, MwResponseNeeded };
        MwCmdReply reply;
        UInt16 size, result;
        mwPsSetState(MW_PS_SLEEP_CONFIRM, "confirm pending");
        if (!hwSendCommand(HOSTCMD_PS_MODE_ENH, MwSleepConfirm, sizeof(body),
                           body, 2000, reply, &size, &result) || result)
            mwPsSetState(MW_PS_AWAKE, "confirm not completed");
    }

    if (fSoftc.psState == MW_PS_SLEEP_CONFIRM) {
        const UInt64 age = mwAbsMs() - fSoftc.psStateMs;
        if (age >= 2000u) {
            MWLOG("psm: sleep confirm timed out after %u ms, waking",
                  (unsigned)age);
            if (mwWakeCard()) {
                mwPsSetState(MW_PS_AWAKE, "confirm timeout, wake ok");
            } else {
                fSoftc.psRecoveries++;
                mwPsSetState(MW_PS_RECOVERY_REQUIRED,
                             "confirm timeout, wake failed");
                MWLOG("psm: firmware did not wake; PS stays off for this boot");
                fSoftc.psModeOn = 0;
                fSoftc.autoDsOn = 0;
            }
        }
    }
}

/*
 * Host Sleep, mwifiex sta_cmd.c:333-395 / fw.h:1339-1360.
 * Configure sends conditions 0 (HS_CFG_COND_DEF) and the PS-in-HS TLV; the
 * firmware answers with EVENT_HS_ACT_REQ, and mwHsActivate() completes it.
 */
bool
Marvell8897::mwHsEnable()
{
    if (!fSoftc.hsOn)
        return false;
    MwHsCfgFull hs;
    memset(&hs, 0, sizeof(hs));
    hs.cfg.action     = 0x0001;             /* HS_CONFIGURE                  */
    hs.cfg.conditions = 0;                  /* HS_CFG_COND_DEF               */
    hs.cfg.gpio       = 0xFF;               /* HS_CFG_GPIO_DEF               */
    hs.cfg.gap        = 0xFF;               /* HS_CFG_GAP_DEF                */
    hs.tlv.type       = 0x01B5;             /* TLV_TYPE_PS_PARAMS_IN_HS      */
    hs.tlv.len        = 8;
    hs.tlv.hsWakeInterval = 100;            /* HS_DEF_WAKE_INTERVAL          */
    hs.tlv.hsInactTimeout = 50;             /* HS_DEF_INACTIVITY_TIMEOUT     */

    MwCmdReply resp;
    UInt16 size = 0, result = 0;
    if (!hwSendCommand(HOSTCMD_HS_CFG_ENH, 1, sizeof(hs), &hs, 1000,
                       resp, &size, &result)) {
        MWLOG("hs: configure got no response");
        return false;
    }
    fSoftc.hsConfigured = 1;
    MWLOG("hs: configured result=0x%04x", result);
    return result == 0;
}

bool
Marvell8897::mwHsActivate()
{
    if (!fSoftc.hsOn)
        return false;
    MwHsActCmd act;
    act.action   = 0x0002;                  /* HS_ACTIVATE                   */
    act.respCtrl = 0x0001;                  /* RESP_NEEDED                   */
    MwCmdReply resp;
    UInt16 size = 0, result = 0;
    if (!hwSendCommand(HOSTCMD_HS_CFG_ENH, 1, sizeof(act), &act, 1000,
                       resp, &size, &result)) {
        MWLOG("hs: activate got no response");
        return false;
    }
    if (result == 0) {
        fSoftc.hsActivated = 1;
        MWLOG("hs: activated");
    } else {
        MWLOG("hs: activate result=0x%04x", result);
    }
    return result == 0;
}

bool
Marvell8897::mwHsCancel()
{
    if (!fSoftc.hsOn)
        return false;
    MwHsCfgCmd hs;
    memset(&hs, 0, sizeof(hs));
    hs.action     = 0x0001;                 /* HS_CONFIGURE                  */
    hs.conditions = 0xFFFFFFFFu;            /* HS_CFG_CANCEL                 */
    hs.gpio       = 0xFF;
    hs.gap        = 0xFF;
    MwCmdReply resp;
    UInt16 size = 0, result = 0;
    if (!hwSendCommand(HOSTCMD_HS_CFG_ENH, 1, sizeof(hs), &hs, 1000,
                       resp, &size, &result)) {
        MWLOG("hs: cancel got no response");
        return false;
    }
    fSoftc.hsConfigured = 0;
    fSoftc.hsActivated = 0;
    fSoftc.hsCancelled++;
    MWLOG("hs: cancelled result=0x%04x", result);
    return result == 0;
}

/*
 * Auto Deep Sleep (PS_MODE_ENH EN/DIS_AUTO_PS, BITMAP_AUTO_DS) with the
 * deep_sleep_timeout TLV; mwifiex sta_cmd.c:2497-2504, cmdevt.c:1353-1378.
 */
bool
Marvell8897::mwAutoDsSet(bool on)
{
    if (!fSoftc.autoDsOn)
        return false;
    MwPsEnhCmd ps;
    memset(&ps, 0, sizeof(ps));
    ps.action   = on ? 0x00FF : 0x00FE;     /* EN_AUTO_PS / DIS_AUTO_PS      */
    ps.psBitmap = 0x0001;                   /* BITMAP_AUTO_DS                */
    UInt16 len = 4;
    if (on) {
        ps.tlv.ds.type = 0x0173;             /* TLV_TYPE_AUTO_DS_PARAM        */
        ps.tlv.ds.len = 2;
        ps.tlv.ds.deepSleepTimeout = 100;    /* DEEP_SLEEP_IDLE_TIME          */
        len = (UInt16)(4 + sizeof(ps.tlv.ds));
    }
    MwCmdReply resp;
    UInt16 size = 0, result = 0;
    if (!hwSendCommand(HOSTCMD_PS_MODE_ENH, 1, len, &ps, 1000,
                       resp, &size, &result) || result != 0) {
        fSoftc.autoDsFails++;
        MWLOG("autods: %s failed (result=0x%04x)", on ? "enable" : "disable",
              result);
        return false;
    }
    if (on) {
        fSoftc.autoDsEnables++;
        MWLOG("autods: enabled (idle_timeout=100)");
    } else {
        MWLOG("autods: disabled");
    }
    return true;
}

/*
 * 802.11 Power Save (PS_MODE_ENH EN/DIS_AUTO_PS, BITMAP_STA_PS) plus the
 * mwifiex PS parameter TLV. UAPSD is not enabled: the capability of this
 * firmware/AP pair is still unverified (design §5.2).
 */
bool
Marvell8897::mwPsModeSet(bool on)
{
    if (!fSoftc.psModeOn)
        return false;
    MwPsEnhCmd ps;
    memset(&ps, 0, sizeof(ps));
    ps.action   = on ? 0x00FF : 0x00FE;
    ps.psBitmap = 0x0010;                   /* BITMAP_STA_PS                 */
    UInt16 len = 4;
    if (on) {
        ps.tlv.ps.type = 0x0172;             /* TLV_TYPE_PS_PARAM             */
        ps.tlv.ps.len = sizeof(MwPsParam);
        /*
         * The seven parameters are the adapter defaults mwifiex starts with
         * (main.c:318-442): no null-packet interval, one DTIM, three missed
         * beacons, listen interval 1, ad-hoc wake 0, mode 0, delay 0.
         */
        ps.tlv.ps.param.nullPktInterval = 0;
        ps.tlv.ps.param.multipleDtims = 1;
        ps.tlv.ps.param.bcnMissTimeout = 3;
        ps.tlv.ps.param.localListenInterval = 1;
        ps.tlv.ps.param.adhocWakePeriod = 0;
        ps.tlv.ps.param.mode = 0;
        ps.tlv.ps.param.delayToPs = 0;
        len = (UInt16)(4 + sizeof(ps.tlv.ps));
    }
    MwCmdReply resp;
    UInt16 size = 0, result = 0;
    if (!hwSendCommand(HOSTCMD_PS_MODE_ENH, 1, len, &ps, 1000,
                       resp, &size, &result) || result != 0) {
        MWLOG("psmode: %s failed (result=0x%04x)", on ? "enable" : "disable",
              result);
        return false;
    }
    fSoftc.psModeApplied = on ? 1u : 0u;
    if (on) {
        fSoftc.psModeEnables++;
        MWLOG("psmode: enabled (STA_PS)");
    } else {
        fSoftc.psModeDisables++;
        MWLOG("psmode: disabled");
    }
    return true;
}

/*
 * CHAN_REGION_CFG get (Windows fn-chanregion; fw.h:2329 + sta_cmdresp.c:1126).
 *
 * Request body is the 2-byte action only. The reply is {u16 action} followed by
 * TLVs; the one that matters is 0x1ed (PROPRIETARY_TLV_BASE_ID + 237, channel
 * attribute config). This iteration only records and logs the list: rebuilding
 * ic_channels from the regdomain TLV is a separate change (mwifiex needs
 * mwifiex_create_custom_regdomain for that), and guessing at the payload would
 * be worse than the static table we already have.
 */
void
Marvell8897::mwReQueryChanRegion()
{
    MwChanRegionCmd cmd;
    cmd.action = 0x0000;                /* HostCmd_ACT_GEN_GET */

    MwCmdReply resp;
    UInt16 size = 0, result = 0;
    if (!hwSendCommand(HOSTCMD_CHAN_REGION_CFG, 1, sizeof(cmd), &cmd, 500,
                       resp, &size, &result)) {
        MWLOG("chanregion: get got no response");
        return;
    }
    if (result || resp.data() == NULL || size < 2) {
        MWLOG("chanregion: reply too short (%u)", size);
        return;
    }

    const UInt16 action = *(const UInt16 *)resp.data();
    UInt32 off = 2, n = 0, first = 0;
    while (off + 4 <= size && n < 16) {
        const UInt16 type = *(const UInt16 *)(resp.data() + off);
        const UInt16 len  = *(const UInt16 *)(resp.data() + off + 2);
        if ((UInt32)off + 4 + len > size)
            break;
        if (n == 0)
            first = type;
        MWLOG("chanregion: tlv=0x%04x len=%u", type, len);
        off += 4 + len;
        n++;
    }
    fSoftc.chanRegionTlvs = n;
    fSoftc.chanRegionFirstTlv = first;
    MWLOG("chanregion: action=0x%04x result=0x%04x tlvs=%u first=0x%04x",
          action, result, n, first);
}
