// SPDX-License-Identifier: GPL-2.0-only
// Linux mwifiex (11n.c): Copyright 2011-2020 NXP
// macOS port and integration copyright (c) 2026 Xiufeng-dev

#include "Internal.hpp"

bool
Marvell8897::mwHandleAddba()
{
    UInt8 index = 0;
    for (; index < 16 && !(fSoftc.addbaPending & (1u << index)); ++index) {}
    if (index == 16) return false;
    UInt8 r[14];
    memcpy(r, fSoftc.addbaReq[index], sizeof(r));
    fSoftc.addbaPending &= ~(1u << index);
    if (!fSoftc.ic.ic_bss || memcmp(r + 1, fSoftc.ic.ic_bss->ni_bssid, 6))
        return false;
    MwAddbaRsp rsp;

    memset(&rsp, 0, sizeof(rsp));
    memcpy(rsp.peer_mac, r + 1, 6);        /* [0] is add_req_result */
    rsp.dialog_token = r[7];

    UInt16 param = (UInt16)(r[8] | (r[9] << 8));
    const UInt8 tid = (UInt8)((param >> 2) & 0xF);
    bool decline = tid >= MW8897_RX_REOR_TIDS || !(param & 2u) ||
                         !fSoftc.rxbaMode || (fSoftc.rxbaMode == 2 && tid != 0);
    rsp.status_code = decline ? MW8897_ADDBA_RSP_DECLINED : 0;
    const UInt16 requested = param;
    param = (UInt16)((param & 0x3fu) | (MW8897_RX_REOR_WIN << 6));
    if (!fSoftc.rxAmsduOn || tid >= MW8897_BA_FIRST_VOICE_TID) param &= (UInt16)~1u;
    rsp.block_ack_param_set = param;
    rsp.block_ack_tmo = (UInt16)(r[10] | (r[11] << 8));
    rsp.ssn           = (UInt16)(r[12] | (r[13] << 8));
    const UInt32 epoch = fSoftc.sta.session();
    if (!decline) {
        MwRxReor &previous = fSoftc.rxReor[tid];
        if (previous.active && memcmp(previous.peer, rsp.peer_mac, 6))
            mwRxReorDel(tid);
        mwRxReorCreate(tid, rsp.ssn & 0xfffu, MW8897_RX_REOR_WIN);
        if (!previous.active) {
            decline = true;
            rsp.status_code = MW8897_ADDBA_RSP_DECLINED;
        } else memcpy(previous.peer, rsp.peer_mac, 6);
    }

    MwCmdReply resp;
    UInt16 size = 0, result = 0;
    const bool sent = hwSendCommand(HOSTCMD_11N_ADDBA_RSP, 1, sizeof(rsp), &rsp,
                                    1000, resp, &size, &result);
    if (!sent || result != 0) {
        if (!decline) mwRxReorDel(tid);
        fSoftc.addbaRspFail++;
        MWLOG("addba: response %s (size=%u result=0x%04x)",
              sent ? "refused" : "no response", size, result);
        return false;
    }
    if (tid < MW8897_RX_REOR_TIDS)
        mwBaObserveReply(fSoftc.baDiag[tid], requested,
                         rsp.block_ack_param_set, resp.data(), size);
    if (decline) {
        fSoftc.addbaRefused++;
        if (fSoftc.addbaRefused <= 8) {
            MWLOG("addba: declined tid=%u dialog=%u (rxba=%u, status=37)",
                  (unsigned)tid, (unsigned)rsp.dialog_token,
                  (unsigned)fSoftc.rxbaMode);
        }
        mwRxReorDel(tid);
        mwTrace("addba declined");
        return true;
    }
    // Success of HostCmd does not imply the stream was accepted.
    if (!resp.data() || size < sizeof(MwAddbaRsp) ||
        size > MW8897_UPLD_SIZE - MW8897_INTF_HDR - sizeof(MwHostCmdHdr) ||
        resp.data()[0] || mwBaLE16(resp.data() + 8) || memcmp(resp.data() + 1, rsp.peer_mac, 6) ||
        (mwBaLE16(resp.data() + 10) & 0x3eu) != (param & 0x3eu) ||
        !fSoftc.sta.active(epoch) || resp.data()[7] != rsp.dialog_token ||
        (fSoftc.rxReorDelMask & (1u << tid))) {
        fSoftc.addbaRspFail++;
        mwRxReorDel(tid);
        return false;
    }
    const UInt16 accepted = mwBaLE16(resp.data() + 10);
    const UInt16 win = accepted >> 6;
    const UInt16 ssn = mwBaLE16(resp.data() + 14) & 0xfffu;
    MwRxReor &table = fSoftc.rxReor[tid];
    if (win && win <= MW8897_RX_REOR_WIN &&
        (win != table.winSize || ssn != (rsp.ssn & 0xfffu)))
        mwRxReorCreate(tid, ssn, win);
    if (!table.active || !win || win > MW8897_RX_REOR_WIN) {
        mwRxReorDel(tid);
        ++fSoftc.addbaRspFail;
        fSoftc.sta.ba.request(tid, false);
        return false;
    }
    fSoftc.sta.ba.release(tid, false);
    memcpy(table.peer, rsp.peer_mac, 6);
    table.nested = (accepted & param & 1u) != 0;
    if (++fSoftc.addbaRspOk <= 8)
        MWLOG("addba: accepted tid=%u win=%u ssn=%u nested=%u",
              (unsigned)tid, win, ssn, (unsigned)table.nested);
    return true;
}

/*
 * Originate a TX Block Ack (HostCmd 0x00CE), the uplink counterpart.
 *
 * The AP only asks for BA on its own downlink. For our uplink the host has to
 * open the session, which mwifiex does from the WMM queue as soon as a TID has
 * queued more than a few packets (wmm.c:1447-1457 -> mwifiex_send_addba,
 * 11n.c:576-632): param_set = (tid << 2) | (64 << 6) | IMMEDIATE_BLOCK_ACK(2),
 * timeout 0xffff, a non-zero dialog token. Without it the firmware can only
 * send single MPDUs on our side too - the uplink measured 1.0 frame per
 * doorbell and 0.35-0.47 MB/s.
 *
 * Runs on the service thread with no command in flight.
 */
bool
Marvell8897::mwSendTxAddba(UInt8 tid)
{
    struct ieee80211com *ic = &fSoftc.ic;
    if (tid >= MW8897_BA_FIRST_VOICE_TID || ic->ic_bss == NULL || !ic->ic_bss->ni_port_valid ||
        fSoftc.txBaDead || !fSoftc.txHt)
        return false;

    const UInt32 epoch = fSoftc.sta.session();
    MwAddbaReq req;
    memset(&req, 0, sizeof(req));
    memcpy(req.peer_mac, ic->ic_bss->ni_bssid, 6);
    /*
     * Dialog token: increment, skip 0 (mwifiex 11n.c:580,620-624).
     *
     * It used to be the constant 1. Reusing one token for every session and
     * every retry makes a new request indistinguishable from a duplicate of the
     * old one, on the AP side and inside the firmware alike - and a BA session
     * that the AP reads as a duplicate is exactly the state that leaves the
     * firmware's aggregation bookkeeping half-open.
     */
    if (++fSoftc.txBaDialog == 0)
        fSoftc.txBaDialog = 1;
    req.dialog_token = (UInt8)fSoftc.txBaDialog;
    req.block_ack_param_set = (UInt16)(((tid & 0x7u) << 2) |
                                       (64u << 6) |        /* TX window      */
                                       0x0002u);           /* immediate BA   */
    if (fSoftc.txAmsduOn && fSoftc.txAmsduLimit)
        req.block_ack_param_set |= 0x0001u;                /* A-MSDU inside  */
    req.block_ack_tmo = 0xFFFF;                            /* fw default     */
    req.ssn = 0;

    MwCmdReply resp;
    UInt16 size = 0, result = 0;
    if (fSoftc.sta.ba.retry & (1u << tid)) {
        fSoftc.txBaRetries++;
        fSoftc.sta.ba.retry &= ~(1u << tid);
    }
    const UInt32 bit = 1u << tid;
    if (memcmp(req.peer_mac, fSoftc.sta.peer, 6)) return false;
    fSoftc.sta.ba.admitted &= ~bit;
    fSoftc.sta.ba.negotiating |= bit;
    const bool sent = hwSendCommand(HOSTCMD_11N_ADDBA_REQ, 0, sizeof(req), &req,
                                    1000, resp, &size, &result);

    if (!fSoftc.sta.active(epoch) || !(fSoftc.sta.ba.negotiating & bit)) return false;
    fSoftc.sta.ba.negotiating &= ~bit;
    const bool valid = sent && !result && resp.data() && size >= sizeof(MwAddbaRsp) &&
        size <= MW8897_UPLD_SIZE - MW8897_INTF_HDR - sizeof(MwHostCmdHdr) &&
        !memcmp(resp.data() + 1, req.peer_mac, 6) && resp.data()[7] == req.dialog_token;
    const UInt16 param = valid ? mwBaLE16(resp.data() + 10) : 0;
    fSoftc.sta.ba.done |= bit; // A successful request must not repeat next tick.
    if (!valid || resp.data()[0] || mwBaLE16(resp.data() + 8) ||
        (param & 0x3eu) != (req.block_ack_param_set & 0x3eu)) {
        fSoftc.txBaFail++;
        if (!sent) fSoftc.txBaNoReply++;
        else fSoftc.txBaRejected++;
        MWLOG("addba: tx tid=%u sent=%u valid=%u outer=%u result=%u status=%u",
              (unsigned)tid, sent ? 1u : 0u, valid ? 1u : 0u, (unsigned)result,
              valid ? (unsigned)resp.data()[0] : 255u,
              valid ? (unsigned)mwBaLE16(resp.data() + 8) : 65535u);
        if (!(fSoftc.sta.ba.retried & bit) && mwBaRetryable(sent, valid, valid ? resp.data()[0] : 255,
                          (fSoftc.sta.ba.retried & bit) != 0)) {
            // Re-enter via WMM's packet threshold, not a retry timer.
            fSoftc.sta.ba.retry |= bit;
            fSoftc.sta.ba.retried |= bit;
            fSoftc.sta.ba.retryAfter[tid] = mwAbsMs() + 1000;
            fSoftc.sta.ba.done &= ~bit;
            fSoftc.sta.ba.seen &= ~bit;
            fSoftc.sta.ba.packets[tid] = 0;
        }
        return false;
    }
    fSoftc.txBaOk++;
    fSoftc.sta.ba.live |= bit;
    if (param & req.block_ack_param_set & 1u) fSoftc.sta.ba.nested |= bit;
    else fSoftc.sta.ba.nested &= ~bit;
    fSoftc.sta.baWatch.reset();
    MWLOG("addba: tx tid=%u negotiated=0x%04x", (unsigned)tid, (unsigned)param);
    return true;
}

/*
 * Tear a TX BA session down (HostCmd 0x00CF with DELBA semantics is 0x00CE's
 * counterpart: mwifiex uses HostCmd_CMD_11N_DELBA, 11n.c:640-660).
 *
 * Upstream always cleans up: on a refused request, on EVENT_DELBA, on
 * BA_STREAM_TIMEOUT. This HAL had no such path, so a session the AP dropped
 * stayed in the firmware's table for the rest of the association.
 */
bool
Marvell8897::mwSendDelba(UInt8 tid, UInt8 initiator, UInt16 reason)
{
    struct ieee80211com *ic = &fSoftc.ic;
    if (ic->ic_bss == NULL)
        return false;

    const UInt32 epoch = fSoftc.sta.session();
    MwDelbaReq req;
    memset(&req, 0, sizeof(req));
    if (tid >= 8 || !fSoftc.sta.active(epoch)) return false;
    memcpy(req.peer_mac, fSoftc.sta.peer, 6);
    req.reason_code = reason;
    req.del_ba_param_set = (UInt16)((UInt16)(tid & 0x7u) << 12);   /* DELBA_TID_POS */
    if (initiator)
        req.del_ba_param_set |= 0x0800u;   /* DELBA_INITIATOR */

    MwCmdReply resp;
    UInt16 size = 0, result = 0;
    const bool sent = hwSendCommand(HOSTCMD_11N_DELBA, 1, sizeof(req), &req,
                                    1000, resp, &size, &result);
    const bool ok = fSoftc.sta.active(epoch) && sent && !result && resp.data() && size >= sizeof(req) &&
        !resp.data()[0] && !memcmp(resp.data()+1, req.peer_mac, 6) &&
        (mwBaLE16(resp.data()+7) & 0xf800u) == req.del_ba_param_set;
    if (ok) {
        fSoftc.sta.ba.release(tid, initiator != 0);
        if (initiator) fSoftc.sta.baWatch.reset();
    }
    MWLOG("addba: tx delba tid=%u initiator=%u %s (result=0x%04x)",
          (unsigned)tid, (unsigned)initiator, sent ? "sent" : "no response",
          (unsigned)result);
    return ok;
}
