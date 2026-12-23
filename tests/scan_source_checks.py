from pathlib import Path
root = Path(__file__).resolve().parents[1] / 'kext/Marvell8897AirportNative'
scan = (root / 'hal_mw8897/scan.cpp').read_text()
hal = (root / 'hal_mw8897/Marvell8897.cpp').read_text()
wcl = (root / 'overlay/AirportMarvell/WCL/WCL.cpp').read_text()
v2 = (root / 'overlay/AirportMarvell/AirportMarvellV2.cpp').read_text()
checks = {
    'no heuristic completion skip': 'scanSkipCompletion' not in wcl,
    'completion validates ticket': 'mwAcceptWclScan(scanGeneration, *event)' in wcl,
    'finish retires ticket': 'mwFinishWclScan(scanGeneration)' in wcl,
    'disable cancels scan epoch': 'fSoftc.scanLife.disable();' in hal,
    'warm reopen restores availability': 'wasClosed && fSoftc.radioUp' in hal and 'IEEE80211_EVT_DRIVER_READY' in hal,
    'old results guarded': 'if (!mwScanLive()) return 0;' in scan,
    'failed sweep terminal': 'mwNotifyScan(false);' in scan,
    'empty sweep terminal': 'mwNotifyScan(fSoftc.scanLife.committed);' in scan,
    'retry preserved': 'mwDeferRefresh();' in scan,
    'PM-on actually enables': 'enableAdapter(bsdInterface);' in v2[v2.index('void AirportMarvell::setPowerStateOn()'):],
    'legacy sweep is two-stage': 'MwPlanNoDfs);' in scan and 'MwPlanDfsOnly);' in scan,
    'dfs pass only when needed': 'if (count == 0 || !mwScanHasDesiredSsid()) {' in scan,
    'dfs plan keeps passive dwell': 'dfs ? MW8897_PASSIVE_SCAN : 0' in scan,
    'ext and bg keep the full plan': scan.count('mwStaChannels(chans, fSoftc.scanDwellMs)') == 2,
    'sweep helper used once per plan': 'mwSweepChans(chans, total, start, &count)' in scan and 'mwSweepChans(chans, nd, start, &more)' in scan,
    'no airportd bitmap override': 'ic_wcl_scan_channels' not in scan,
    'prune still runs on every commit': 'if (count > 0) {' in scan,
}
for name, ok in checks.items():
    if not ok:
        raise SystemExit('FAIL integration: ' + name)
print('PASS scan integration source guards:', len(checks))
